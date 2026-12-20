import math
import struct
import unittest
import zlib
import time
import json
from pathlib import Path
from types import SimpleNamespace
from control import Control, Rejected, pose_input
from ros_bridge import Bridge
from map_utils import grid_png, lzf_decode, world_cell, footprint_grid_issue
from safe_controller import MotionGate, send_velocity


class ControlTests(unittest.TestCase):
    def test_recorded_no_motion_pose_has_free_center_but_colliding_footprint(self):
        f=json.loads((Path(__file__).parent/'fixtures/map_footprint_conflict.json').read_text())
        p=f['pose'];m=f['meta'];cells=f['cells'];col,row=world_cell(m,p['x'],p['y'])
        self.assertEqual(cells[row*m['width']+col],0)
        self.assertEqual(footprint_grid_issue(m,cells,p['x'],p['y'])['kind'],'occupied')

    def test_footprint_checks_obstacle_away_from_free_center(self):
        meta=dict(width=40,height=40,resolution=.05,origin=dict(x=-1,y=-1,yaw=0))
        cells=[0]*1600;cells[20*40+25]=100
        issue=footprint_grid_issue(meta,cells,0,0)
        self.assertEqual(issue['kind'],'occupied')
        self.assertEqual(issue['cell'],[25,20])
        self.assertIsNone(footprint_grid_issue(meta,cells,-.3,0))

    def test_footprint_checks_cell_edge_rotated_grid_unknown_and_map_boundary(self):
        meta=dict(width=20,height=20,resolution=.1,origin=dict(x=2,y=3,yaw=math.pi/2))
        cells=[0]*400;cells[10*20+13]=-1
        # Robot at grid coordinates (1,1). Cell edge is .3m away,
        # while its center is farther than a .31m footprint.
        issue=footprint_grid_issue(meta,cells,1,4,radius=.31)
        self.assertEqual(issue['kind'],'unknown');self.assertEqual(issue['cell'],[13,10])
        self.assertEqual(footprint_grid_issue(meta,[0]*400,2,3)['kind'],'outside')

    def setUp(self):
        self.c = Control()

    def arm(self):
        self.c.arm('browser-one', True, True, now=10)

    def test_default_disabled(self):
        with self.assertRaises(Rejected): self.c.check('browser-one', now=10)

    def test_requires_confirmation_and_readiness(self):
        with self.assertRaises(Rejected): self.c.arm('browser-one', False, True)
        with self.assertRaises(Rejected): self.c.arm('browser-one', True, False)

    def test_exclusive_lease(self):
        self.arm()
        with self.assertRaises(Rejected): self.c.arm('browser-two', True, True, now=10)
        with self.assertRaises(Rejected): self.c.beat('browser-two', now=10)

    def test_heartbeat_expiry(self):
        self.arm()
        self.assertFalse(self.c.expire(now=11))
        self.assertTrue(self.c.expire(now=11.6))
        with self.assertRaises(Rejected): self.c.check('browser-one', now=11.6)

    def test_stop_requires_rearm(self):
        self.arm()
        self.c.active_goal = True
        self.c.stop()
        self.assertFalse(self.c.active_goal)
        with self.assertRaises(Rejected): self.c.check('browser-one', now=10)

    def test_late_heartbeat_cannot_revive_expired_lease(self):
        self.arm()
        with self.assertRaises(Rejected): self.c.beat('browser-one', now=11.6)

    def test_heartbeat_diagnostics_measure_accepted_gaps_and_reset_on_rearm(self):
        self.arm()
        self.c.beat('browser-one',now=10.4)
        self.c.beat('browser-one',now=11.1)
        self.assertEqual(self.c.heartbeat_count,2)
        self.assertAlmostEqual(self.c.heartbeat_max_gap,.7)
        with self.assertRaises(Rejected):self.c.beat('browser-one',now=12.7)
        self.assertEqual(self.c.heartbeat_count,2)
        self.assertTrue(self.c.expire(now=12.7))
        self.c.stop();self.c.arm('browser-one',True,True,now=13)
        self.assertEqual(self.c.heartbeat_count,0)
        self.assertEqual(self.c.heartbeat_max_gap,0)

    def test_relocalization_rejects_local_mapping_frame(self):
        bridge = Bridge.__new__(Bridge)
        bridge.app = SimpleNamespace(map_meta=dict(frame='local'),workspace=None)
        with self.assertRaises(Rejected): bridge.relocate((0,0,0))

    def test_invalid_coordinates(self):
        for v in (float('nan'), float('inf'), 1e20, None, 'invalid'):
            with self.assertRaises(Rejected): pose_input(dict(x=v,y=0,yaw=0))

    def test_heading_normalization(self):
        self.assertAlmostEqual(pose_input(dict(x=1,y=2,yaw=3*math.pi))[2], math.pi)


class MotionTests(unittest.TestCase):
    def setUp(self):
        self.time = 10
        self.gate = MotionGate(lambda: self.time)

    def test_disabled_ignores_velocity(self):
        self.gate.command((.1,0,0))
        self.assertEqual(self.gate.output(), (0,0,0))

    def test_enable_drops_old_velocity(self):
        self.gate.command((.1,0,0))
        self.gate.enable(True)
        self.assertEqual(self.gate.output(), (0,0,0))

    def test_speed_limits(self):
        self.gate.enable(True)
        self.gate.command((1,-1,2))
        self.assertEqual(self.gate.output(), (.30,0.,.50))

    def test_adapter_never_accepts_reverse_or_sideways_motion(self):
        self.gate.enable(True)
        self.gate.command((-.1,.1,-.5))
        self.assertEqual(self.gate.output(),(0.,0.,-.5))

    def test_zero_velocity_stops(self):
        self.gate.enable(True)
        self.gate.command((.1,0,0))
        self.assertEqual(self.gate.output(), (.1,0,0))
        self.gate.command((0,0,0))
        self.assertEqual(self.gate.output(), (0,0,0))

    def test_stale_command_stops(self):
        self.gate.enable(True)
        self.gate.command((.1,0,0))
        self.time += .5
        self.assertEqual(self.gate.output(), (0,0,0))

    def test_dead_gateway_disarms(self):
        self.gate.enable(True)
        self.time += 1.6
        self.gate.command((.1,0,0))
        self.assertEqual(self.gate.output(), (0,0,0))
        self.assertFalse(self.gate.enabled)

    def test_nonfinite_command_disarms(self):
        self.gate.enable(True)
        self.gate.command((math.nan,0,0))
        self.assertFalse(self.gate.enabled)

    def test_sdk_return_code_checked_and_duration_bounded(self):
        class Client:
            code = 0
            def SetVelocity(self, *values, **kwargs):
                self.values, self.duration = values, kwargs['duration']
                return self.code
        client = Client()
        send_velocity(client, (0,0,0))
        self.assertEqual(client.values, (0,0,0))
        self.assertEqual(client.duration, .25)
        client.code = 3102
        with self.assertRaises(RuntimeError): send_velocity(client, (.1,0,0))


class MapTests(unittest.TestCase):
    def test_rotated_origin(self):
        m = dict(origin=dict(x=10,y=20,yaw=math.pi/2), resolution=.5)
        self.assertEqual(world_cell(m, 9.25,21.25), (2,1))

    def test_negative_coordinate_not_truncated(self):
        m = dict(origin=dict(x=0,y=0,yaw=0), resolution=1)
        self.assertEqual(world_cell(m,-.1,0), (-1,0))

    def test_png_orientation_and_unknown(self):
        png = grid_png(2,2,[100,0,-1,0])
        self.assertTrue(png.startswith(b'\x89PNG'))
        p, raw = 8, b''
        while p < len(png):
            n = struct.unpack('!I',png[p:p+4])[0]
            if png[p+4:p+8] == b'IDAT': raw += png[p+8:p+8+n]
            p += n+12
        rows = zlib.decompress(raw)
        self.assertEqual(rows[1:4], bytes((210,221,229)))
        self.assertEqual(rows[8:11], bytes((36,55,67)))

    def test_lzf_literals_and_overlapping_reference(self):
        self.assertEqual(lzf_decode(b'\x02abc\x60\x02',8), b'abcabcab')


class QualityTests(unittest.TestCase):
    def setUp(self):
        self.b=Bridge.__new__(Bridge)
        self.b.fitness=.1;self.b.fitness_at=self.b.valid_at=time.monotonic();self.b.match_valid=True
        self.b.auto_watch=False;self.b.auto_attempts=0
    def test_quality_uses_native_error(self):
        q=self.b.quality_state();self.assertTrue(q['valid']);self.assertAlmostEqual(q['score'],.6)
    def test_invalid_attempt_does_not_expose_previous_good_error(self):
        self.b.match_valid=False;q=self.b.quality_state();self.assertIsNone(q['fitness']);self.assertEqual(q['score'],0)
    def test_nonfinite_error_cannot_count_as_valid_match(self):
        self.b.on_fitness(SimpleNamespace(data=float('nan')));self.assertFalse(self.b.quality_state()['valid'])
    def test_stale_quality_is_not_a_score(self):
        self.b.fitness_at=0;q=self.b.quality_state();self.assertTrue(q['stale']);self.assertIsNone(q['score'])


if __name__ == '__main__':
    unittest.main()
