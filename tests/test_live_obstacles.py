"""Live 3D display transport and physical navigation gates, without ROS/network."""
import collections
import io
import math
import sys
from http.client import HTTPResponse
from pathlib import Path
import struct
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from control import Rejected
from map_utils import filter_live_obstacles
from ros_bridge import Bridge
from server import App, handler
from turn_control import TurnCollisionMap

IDENTITY = ((1, 0, 0), (0, 1, 0), (0, 0, 1))


def fixture():
    app = App.__new__(App)
    app.lock = threading.RLock()
    app.workspace = None
    app.map_meta = dict(frame='map', width=80, height=80, resolution=.05,
                        origin=dict(x=-2, y=-2, yaw=0))
    app.cells = [0] * 6400
    app.event = Mock()
    bridge = Bridge.__new__(Bridge)
    bridge.app = app
    bridge.pose = dict(x=0, y=0, yaw=0, frame='map')
    bridge.turn_map = TurnCollisionMap()
    bridge.turn_map.replace(app.map_meta, app.cells, time.monotonic())
    app.bridge = bridge
    return app, bridge


class LiveFilterTests(unittest.TestCase):
    def test_rigid_transform_and_map_height(self):
        rotation = ((0, -1, 0), (1, 0, 0), (0, 0, 1))
        meta, raw = filter_live_obstacles([(1, 0, 0)], (rotation, (10, 20, -.5)))
        self.assertEqual(struct.unpack('<fff', raw), (10, 21, -.5))
        self.assertEqual(meta['frame'], 'map')
        # Rotation can mix sensor Z into map X: filter after full TF.
        rotation = ((0, 0, 1), (0, 1, 0), (-1, 0, 0))
        meta, raw = filter_live_obstacles([(.5, 0, 1)], (rotation, (0, 0, 0)))
        self.assertEqual(struct.unpack('<fff', raw), (1, 0, -.5))

    def test_ground_range_nonfinite_and_height_limits(self):
        points = [(1, 0, z) for z in (-1.25, -1.11, -1.10, -.5, .20, .21)]
        points += [(x, 0, -.5) for x in (.19, .20, 3.5, 3.51, math.nan, math.inf)]
        meta, raw = filter_live_obstacles(points, (IDENTITY, (0, 0, 0)), ground_z=-1.25)
        self.assertEqual(meta['count'], 5)
        self.assertEqual((meta['z_min'], meta['z_max']), (-1.1, .20))
        self.assertEqual(len(raw), 60)
        meta, _ = filter_live_obstacles([(1, 0, -1.09), (1, 0, -1.08)], (IDENTITY, (0, 0, 0)))
        self.assertEqual(meta['count'], 1)

    def test_deterministic_uniform_cap_and_empty(self):
        points = [(1, i / 10000, -.5) for i in range(10000)]
        first = filter_live_obstacles(points, (IDENTITY, (0, 0, 0)))
        self.assertEqual(first, filter_live_obstacles(iter(points), (IDENTITY, (0, 0, 0))))
        self.assertEqual(first[0]['count'], 3000)
        self.assertAlmostEqual(struct.unpack_from('<fff', first[1], 2999*12)[1], .9996, places=6)
        meta, raw = filter_live_obstacles([], (IDENTITY, (0, 0, 0)))
        self.assertEqual((meta['count'], raw), (0, b''))


class FootprintGateTests(unittest.TestCase):
    def test_live_block_unknown_outside_and_stale(self):
        for kind in ('occupied', 'unknown', 'outside', 'stale'):
            app, bridge = fixture()
            cells = list(app.cells)
            if kind in ('occupied', 'unknown'):cells[40*80+40] = 100 if kind=='occupied' else -1
            if kind=='outside':bridge.pose['x'] = -2
            bridge.turn_map.replace(app.map_meta, cells, time.monotonic() - (2 if kind=='stale' else 0))
            with self.subTest(kind=kind), self.assertRaises(Rejected):bridge.require_map_footprint()
            app.event.assert_not_called()

    def test_static_old_occupied_allowed_with_event_and_status(self):
        app, bridge = fixture()
        app.cells[40*80+40] = 100
        bridge.require_map_footprint()
        self.assertIn('实时三维避障地图确认周围净空', app.event.call_args.args[0])
        status = app.footprint_status(bridge.pose)
        self.assertFalse(status['clear'])  # diagnostic compatibility
        self.assertEqual(status['source'], 'static')
        self.assertTrue(status['live_clear'])
        self.assertFalse(status['blocking'])

    def test_static_unknown_outside_and_occupied_cannot_mask_boundary(self):
        for outside in (False, True):
            app, bridge = fixture()
            app.cells[34*80+38] = 100
            app.cells[40*80+40] = -1
            if outside:
                # Local map stays broad and clear while the saved map ends here.
                app.map_meta = dict(app.map_meta, width=40)
                app.cells = [0]*3200
                app.cells[34*40+38] = 100
            with self.subTest(outside=outside), self.assertRaises(Rejected):bridge.require_map_footprint()
            self.assertTrue(app.footprint_status(bridge.pose)['blocking'])

    def test_region_still_blocks(self):
        app, bridge = fixture()
        app.cells[40*80+40] = 100
        app.workspace = SimpleNamespace(rules=SimpleNamespace(allowed=lambda p, radius:False))
        with self.assertRaises(Rejected):bridge.require_map_footprint()
        app.event.assert_not_called()


class LiveHTTPTests(unittest.TestCase):
    def setUp(self):
        self.app, _ = fixture()
        self.app.args = SimpleNamespace(allowed_host=['localhost'])
        self.app.live_obstacle_meta, self.app.live_obstacle_data = filter_live_obstacles([(1, 0, -.5)], (IDENTITY, (0, 0, 0)))
        self.app.live_obstacle_meta['version'] = 7
        self.app.live_obstacle_at = time.monotonic()

    def get(self, path):
        class Socket:
            def __init__(self, wire):self.input=io.BytesIO(wire);self.output=bytearray()
            def makefile(self, *args):return self.input
            def sendall(self, data):self.output.extend(data)
        sock=Socket(('GET '+path+' HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n').encode())
        handler(self.app)(sock, ('127.0.0.1', 0), SimpleNamespace())
        response=HTTPResponse(Socket(bytes(sock.output)));response.begin()
        return response

    def test_state_metadata_only_and_expiry(self):
        from test_obstacles_projection import ObstacleTests
        app=ObstacleTests().app()
        app.live_obstacle_meta=self.app.live_obstacle_meta
        app.live_obstacle_data=self.app.live_obstacle_data
        app.live_obstacle_at=time.monotonic()
        state=app.state()
        meta=state['navigation']['live_obstacles_3d']
        self.assertEqual(meta['version'],7)
        self.assertEqual(meta['count'],1)
        self.assertGreaterEqual(meta['age'],0)
        self.assertNotIn('data',meta)
        app.live_obstacle_at-=2
        self.assertIsNone(app.state()['navigation']['live_obstacles_3d'])

    def test_binary_version_missing_expired_and_empty(self):
        response=self.get('/api/live_obstacles.bin?v=7')
        self.assertEqual(response.status, 200)
        self.assertEqual(response.headers['Content-Type'], 'application/octet-stream')
        self.assertEqual(struct.unpack('<fff', response.read()), (1, 0, -.5))
        self.assertEqual(self.get('/api/live_obstacles.bin?v=6').status, 409)
        latest=self.get('/api/live_obstacles.bin')
        self.assertEqual(latest.status,200)
        self.assertEqual(latest.headers['X-Live-Version'],'7')
        self.app.live_obstacle_at -= 2
        self.assertIsNone(self.app.live_obstacles())
        self.assertEqual(self.get('/api/live_obstacles.bin?v=7').status, 404)
        self.app.live_obstacle_at = time.monotonic()
        self.app.live_obstacle_data = b''
        self.app.live_obstacle_meta['count'] = 0
        self.assertEqual(self.get('/api/live_obstacles.bin?v=7').read(), b'')
        self.app.live_obstacle_meta = None
        self.assertEqual(self.get('/api/live_obstacles.bin').status, 404)


class LiveCallbackTests(unittest.TestCase):
    def test_background_tf_throttle_and_no_motion_locks(self):
        app, bridge = fixture()
        app.cloud_meta = dict(ground_z=-1.25)
        app.live_obstacle_version = 0
        bridge.live_processing = threading.Lock()
        bridge.live_received_at = 0
        # Any use of either motion lock would fail this callback test.
        bridge.gate = None
        app.control = SimpleNamespace(lock=None)
        bridge.ros = SimpleNamespace(Time=SimpleNamespace(now=lambda:10), Duration=lambda n:n)
        class Stamp:
            def __rsub__(self, now):return SimpleNamespace(to_sec=lambda:.1)
        tf = SimpleNamespace(rotation=SimpleNamespace(x=0,y=0,z=math.sin(math.pi/4),w=math.cos(math.pi/4)),
                             translation=SimpleNamespace(x=10,y=20,z=0))
        bridge.tf = SimpleNamespace(lookup_transform=Mock(return_value=SimpleNamespace(transform=tf)))
        msg = SimpleNamespace(header=SimpleNamespace(stamp=Stamp(),frame_id='base_link'))
        read = Mock(return_value=iter([(1,0,-.5),(1,0,-1.25)]))
        jobs=[]
        class Worker:
            def __init__(self, target, daemon):jobs.append(target)
            def start(self):pass
        with patch.dict(sys.modules, {'sensor_msgs.point_cloud2':SimpleNamespace(read_points=read)}), patch('ros_bridge.threading.Thread', Worker):
            bridge.on_live_cloud(msg)
            self.assertEqual(len(jobs),1)
            self.assertEqual(app.live_obstacle_version,0)
            bridge.on_live_cloud(msg)  # one worker at a time
            self.assertEqual(len(jobs),1)
            jobs.pop()()
            self.assertEqual(app.live_obstacle_version,1)
            self.assertEqual(app.live_obstacle_meta['count'],1)
            xyz=struct.unpack('<fff',app.live_obstacle_data)
            self.assertAlmostEqual(xyz[0],10);self.assertAlmostEqual(xyz[1],21)
            self.assertFalse(bridge.live_processing.locked())
            bridge.on_live_cloud(msg)  # receive interval throttle
            self.assertEqual(len(jobs),0)
            bridge.live_received_at-=1
            bridge.tf.lookup_transform.side_effect=RuntimeError('TF missing')
            bridge.on_live_cloud(msg);jobs.pop()()
            self.assertEqual(app.live_obstacle_version,1)
            self.assertFalse(bridge.live_processing.locked())


class VoxelConfigurationTests(unittest.TestCase):
    def test_layers_and_sources(self):
        # No PyYAML dependency in the production/test environment.
        text=Path('launch/navigation_overrides.yaml').read_text()
        global_, local=text.split('local_costmap:')
        self.assertIn("{name: static_layer, type: 'costmap_2d::StaticLayer'}", global_)
        self.assertIn('map_topic: /map_2d', global_)
        self.assertIn('footprint_padding: 0.02', global_)
        self.assertNotIn('static_layer', local)
        self.assertIn("{name: obstacle_layer, type: 'costmap_2d::ObstacleLayer'}", local)
        for setting in ('footprint_clearing_enabled: false', 'observation_sources: scan cloud3d',
                        'min_obstacle_height: -1.08', 'max_obstacle_height: 0.20'):
            self.assertIn(setting, local)
        scan, cloud=local.split('    scan:')[1].split('    cloud3d:')
        self.assertIn('topic: /base_link_cloud', cloud)
        self.assertIn('data_type: PointCloud2', cloud)
        self.assertIn('inf_is_valid: true', scan)
        self.assertIn('topic: /scan', scan)
