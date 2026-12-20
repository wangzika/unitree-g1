"""Read-only obstacle diagnostics and immutable height projection regressions."""
import collections
import json
import math
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import threading
import unittest
from unittest.mock import patch

from control import Control,Rejected
from library import Library,write_pcd
from map_utils import estimate_ground_z,occupied_cells,world_cell
from server import App
from turn_control import TurnCollisionMap


def grid():
    return dict(meta=dict(frame='map',width=80,height=80,resolution=.05,origin=dict(x=-2,y=-2,yaw=0)),cells=[0]*6400)


def cloud():
    # G1-style floor mode, low outliers and higher obstacle/body returns.
    return [(x*.05,y*.05,-1.25+(x%3-1)*.002) for x in range(30) for y in range(30)]+[(0,0,-1.33),(0,0,.9)]


class ObstacleTests(unittest.TestCase):
    def app(self):
        app=App.__new__(App);g=grid();app.map_meta=g['meta'];app.cells=g['cells'];app.lock=threading.RLock()
        app.map_version=1;app.control=Control();app.workspace=None;app.args=SimpleNamespace(demo=False)
        app.view_meta=app.cloud_meta=app.target=None;app.events=collections.deque();app.display_live=lambda:True
        cm=TurnCollisionMap(clock=lambda:10);cm.replace(g['meta'],g['cells'],10)
        app.bridge=SimpleNamespace(pose=dict(x=0,y=0,yaw=0,frame='map'),pose_at=time.monotonic(),localized=True,
            master=True,ready=True,planner=True,adapter=True,adapter_error=None,lidar_at=time.monotonic(),legacy_controller=False,
            path=[],local_path=[],nav_status='idle',nav_text='ready',reloc_pending=False,error=None,turn_map=cm,
            navigation_ready=lambda:True,quality_state=lambda:{})
        return app

    def test_clear_static_local_both_and_coordinates(self):
        for static,local,source in ((False,False,None),(True,False,'static'),(False,True,'local'),(True,True,'both')):
            with self.subTest(source=source):
                app=self.app();g=grid()
                if static:app.cells[40*80+44]=65
                if local:g['cells'][40*80+37]=100
                app.bridge.turn_map.replace(g['meta'],g['cells'],10)
                state=app.state();status=state['navigation']['footprint_status']
                self.assertTrue(state['navigation_ready'])
                self.assertEqual(status['clear'],source is None);self.assertEqual(status['source'],source)
                for key,expected in (('static_issue',[44,40] if static else None),('local_issue',[37,40] if local else None)):
                    issue=status[key]
                    self.assertEqual(issue['cell'] if issue else None,expected)
                    if issue:
                        self.assertEqual(issue['radius'],.28);self.assertIn(str(expected),status['text'])
                if static:self.assertIn('静态保存地图',status['text'])
                if local:self.assertIn('实时',status['text'])

    def test_unknown_outside_stale_and_no_valid_pose(self):
        app=self.app();app.cells[40*80+40]=-1
        self.assertEqual(app.footprint_status(app.bridge.pose)['static_issue']['kind'],'unknown')
        app.bridge.pose['x']=-2
        self.assertEqual(app.footprint_status(app.bridge.pose)['static_issue']['kind'],'outside')
        app.bridge.pose['frame']='odom';self.assertIsNone(app.footprint_status(app.bridge.pose))
        self.assertIsNone(app.footprint_status(None))
        self.assertIsNone(app.footprint_status(dict(x=float('nan'),y=0,yaw=0,frame='map')))
        app=self.app();cm=app.bridge.turn_map;g=grid();g['cells'][40*80+40]=100
        cm.replace(g['meta'],g['cells'],9)
        self.assertTrue(app.footprint_status(app.bridge.pose)['clear']);self.assertIsNone(cm.obstacles())

    def test_local_lethal_cache_threshold_sampling_and_rotation(self):
        g=grid();cm=TurnCollisionMap(clock=lambda:10)
        g['meta']['origin']=dict(x=2,y=3,yaw=math.pi/2)
        g['cells'][0]=99;g['cells'][1]=100;cm.replace(g['meta'],g['cells'],10)
        with patch('turn_control.occupied_cells',wraps=occupied_cells) as extract:
            result=cm.obstacles();self.assertEqual(result['cells'],[[1.975,3.075]])
            result['cells'].clear();self.assertEqual(len(cm.obstacles()['cells']),1)
            self.assertEqual(extract.call_count,1)
            cm.replace(g['meta'],[100]*6400,10)
            self.assertEqual(len(cm.obstacles()['cells']),1200);self.assertEqual(extract.call_count,2)
        self.assertEqual(cm.obstacles(),cm.obstacles());cm.invalidate();self.assertIsNone(cm.obstacles())
        # Only bounded lethal centers enter the polled state, not the raw grid.
        app=self.app();g=grid();app.bridge.turn_map.replace(g['meta'],[100]*6400,10)
        state=app.state();self.assertEqual(len(state['navigation']['local_obstacles']['cells']),1200)
        self.assertLess(len(json.dumps(state)),50000)
        self.assertNotIn('cells',state['map'])

    def test_static_cache_version_and_sample_bound(self):
        app=self.app();app.cells=[100]*6400
        with patch('server.occupied_cells',wraps=occupied_cells) as extract:
            self.assertIs(app.obstacles('1'),app.obstacles('1'));self.assertEqual(extract.call_count,1)
            with self.assertRaises(Rejected):app.obstacles('0')
            app.map_version=2;app.obstacles('2');self.assertEqual(extract.call_count,2)
        g=grid();g['meta'].update(width=200,height=200)
        result=occupied_cells(g['meta'],[65]*40000)
        self.assertEqual(len(result['cells']),20000)
        self.assertEqual(result,occupied_cells(g['meta'],[65]*40000))


class ProjectionTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.root=Path(self.temp.name)
        self.lib=Library(self.root/'maps');self.source=self.root/'source.pcd'
    def tearDown(self):self.temp.cleanup()
    def create(self,points):
        write_pcd(self.source,points);m=self.lib.create('test',self.source,grid());return m['id']
    def edit(self,id,**kwargs):
        data=dict(vertices=[[10,10],[11,10],[11,11],[10,11]],mode='erase',min_z=-100,max_z=100)
        data.update(kwargs);return self.lib.edit(id,data)
    def value(self,id,x,y):
        g=self.lib.read(id)['grid'];col,row=world_cell(g['meta'],x,y);return g['cells'][row*g['meta']['width']+col]

    def test_ground_peak_sparse_flat_and_sloped_boundaries(self):
        self.assertAlmostEqual(estimate_ground_z(cloud()),-1.25,delta=.01)
        # Floor straddling a 5 cm bin boundary (~5% each side) must still resolve.
        straddle=[(i*.01,0,-1.26 if i%2 else -1.24) for i in range(100)]+[(i*.01,0,-1.0+(i%900)*.002) for i in range(900)]
        self.assertAlmostEqual(estimate_ground_z(straddle),-1.25,delta=.02)
        self.assertIsNone(estimate_ground_z([(0,0,-1),(0,0,1)]))
        self.assertIsNone(estimate_ground_z([(i,0,0) for i in range(1000)]))
        self.assertIsNone(estimate_ground_z([(i*.01,0,-1.3+i*.002) for i in range(1000)]))
        self.assertIsNone(estimate_ground_z([(0,0,(i%2)*.79) for i in range(1000)]))

    def test_relative_projection_metadata_override_and_restore(self):
        points=cloud()+[(.025,.025,z) for z in (-.8,-.7)]+[(.525,.525,z) for z in (.5,.6)]
        id=self.create(points);m=self.lib.manifest(id)
        self.assertAlmostEqual(m['ground_z'],-1.25,delta=.01)
        self.edit(id);m=self.lib.manifest(id);projection=m['obstacle_projection']
        self.assertEqual(projection['mode'],'ground_relative')
        self.assertAlmostEqual(projection['min_z'],-1.05,delta=.01);self.assertAlmostEqual(projection['max_z'],.15,delta=.01)
        self.assertEqual(self.value(id,.025,.025),100);self.assertEqual(self.value(id,.525,.525),0)
        self.assertEqual(self.value(id,1.025,1.025),0) # floor is excluded
        self.edit(id,obstacle_min_z=.4,obstacle_max_z=.7)
        self.assertEqual(self.value(id,.025,.025),0);self.assertEqual(self.value(id,.525,.525),100)
        self.assertEqual(self.lib.manifest(id)['obstacle_projection']['mode'],'manual')
        self.lib.restore(id,2)
        self.assertEqual(self.lib.manifest(id)['obstacle_projection'],projection)
        self.assertEqual(self.value(id,.025,.025),100)
        self.assertEqual(self.lib.path(id,1).joinpath('map.pcd').read_bytes(),self.source.read_bytes())

    def test_invalid_projection_and_minimum_are_atomic(self):
        id=self.create(cloud())
        for params in (dict(obstacle_min_z=1,obstacle_max_z=0),dict(obstacle_min_z=float('nan')),
                       dict(obstacle_max_z=float('inf')),dict(obstacle_min_points=0),dict(obstacle_min_points=21),
                       dict(obstacle_min_points=True),dict(obstacle_min_points=1.5)):
            with self.subTest(params=params),self.assertRaises(Rejected):self.edit(id,**params)
            self.assertEqual(self.lib.manifest(id)['version'],1)

    def test_isolated_point_filter_keeps_multiple_and_neighbor_support(self):
        points=cloud()+[(-1.5,-1.5,-.5),(-1.,-1.,-.5),(-1.,-1.,-.4),(-.5,-.5,-.5),(-.45,-.5,-.5)]
        id=self.create(points);self.edit(id)
        self.assertEqual(self.value(id,-1.5,-1.5),0)
        for x,y in ((-1.,-1.),(-.5,-.5),(-.45,-.5)):self.assertEqual(self.value(id,x,y),100)
        self.edit(id,obstacle_min_points=1);self.assertEqual(self.value(id,-1.5,-1.5),100)

    def test_sparse_legacy_cloud_preserves_single_point_and_old_manifest(self):
        id=self.create([(1+i*.001,1,.5) for i in range(40)]+[(0,0,0)])
        manifest=self.lib.root/id/'manifest.json';old=json.loads(manifest.read_text())
        old.pop('ground_z');old.pop('obstacle_projection');manifest.write_text(json.dumps(old))
        self.edit(id);self.assertEqual(self.value(id,0,0),100)
        self.assertEqual(self.lib.manifest(id)['obstacle_projection']['mode'],'legacy')
        self.assertEqual(self.lib.manifest(id)['obstacle_projection']['min_points'],1)
