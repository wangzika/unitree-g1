"""Navigation stability regressions; no ROS, robot, SDK or runtime data."""
import ast
import inspect
import math
from pathlib import Path
import re
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from control import Control, Rejected
from ros_bridge import Bridge
from staged_navigation import StagedNavigation
from turn_control import ContinuousTurn, TurnCollisionMap
from workspace import Workspace
from library import write_pcd
import test_staged_navigation as navigation_tests
from test_staged_navigation import pose


class StabilityTests(unittest.TestCase):
    def walk(self):return navigation_tests.NavigationTests().walk()

    def test_yaml_clearance_and_footprint(self):
        text=Path('launch/navigation_overrides.yaml').read_text()
        for value in ('min_obstacle_dist: 0.06','yaw_goal_tolerance: 3.15','min_turning_radius: 0.0',
                      'weight_kinematics_forward_drive: 1000.0','costmap_converter_plugin: ""','radius: 0.28'):
            self.assertIn(value,text)
        self.assertIn('local_costmap:\n  width: 4\n  height: 4',text)
        self.assertIn('footprint_padding: 0.02',text.split('local_costmap:')[0])
        self.assertIn('footprint_padding: 0.0',text.split('local_costmap:')[1])
        self.assertIn('inf_is_valid: true',text.split('local_costmap:')[0])
        self.assertIn('inf_is_valid: true',text.split('local_costmap:')[1])
        points=ast.literal_eval(re.search(r'&robot_footprint (\[.*\])',text)[1])
        self.assertEqual(len(points),16)
        # Vertices lie on the calibrated .28m circular envelope.
        for a,b in zip(points,points[1:]+points[:1]):
            clearance=abs(a[0]*b[1]-a[1]*b[0])/math.dist(a,b)
            self.assertAlmostEqual(clearance,.28*math.cos(math.pi/16),places=6)
            self.assertAlmostEqual(math.hypot(*a),.28,places=6)

    def test_reverse_residue_and_real_reverse_path(self):
        for vx,w in ((-.01,.05),(-.005,-.2)):
            nav=self.walk()
            self.assertEqual(nav.step(pose(),(vx,.2,w),True,1.2), (0.,0.,w))
            self.assertEqual(nav.decision['reason'],'reverse_residual_turn')
        for cmd,path in (((-.011,0,.2),None),((-.01,0,.2),[[0,0],[-1,0]]),((-.005,0,.04),None)):
            nav=self.walk();self.assertEqual(nav.step(pose(),cmd,True,1.2,local_path=path),(0.,0.,0.))

    def test_reverse_deadlock_rejects_or_realigns_global_tangent_with_cap(self):
        for yaw,count,realign in ((0,0,False),(.4,0,True),(.4,3,False)):
            nav=self.walk();nav.realign_count=count;p=pose(yaw=yaw)
            nav.step(p,(-.02,0,.1),True,1.2)
            for i in range(1,13):nav.step(p,(-.02,0,.1),True,1.2+i*.2)
            if realign:
                nav.step(p,(-.02,0,.1),True,3.71)
                self.assertEqual(nav.phase,'settle_align');self.assertEqual(nav.settle_rotation_yaw,0)
                self.assertTrue(nav.take_cancel())
            else:
                with self.assertRaisesRegex(Rejected,'持续要求倒退'):nav.step(p,(-.02,0,.1),True,3.71)
        nav=self.walk();nav.step(pose(),(-.02,0,.1),True,1.2)
        nav.step(pose(),(.1,0,0),True,2)
        nav.step(pose(),(-.02,0,.1),True,3.8)
        self.assertEqual(nav.reverse_since,3.8)

    def test_reverse_confirmation_resets_on_every_non_reverse_branch(self):
        for command,fresh,stale_route,reason in (
                ((0,0,0),True,False,'planner_zero'),
                ((-.005,0,.1),True,False,'reverse_residual_turn'),
                ((-.02,0,.1),False,False,'stale_command'),
                ((-.02,0,.1),True,True,'stale_route'),
                ((.1,0,0),True,False,'planner_forward'),
                ((0,0,.1),True,False,'planner_forward')):
            with self.subTest(reason=reason,command=command):
                nav=self.walk();nav.step(pose(),(-.02,0,.1),True,1.2)
                if stale_route:nav.route_at=-4
                nav.step(pose(),command,fresh,1.3)
                self.assertEqual(nav.decision['reason'],reason)
                self.assertIsNone(nav.reverse_since);self.assertIsNone(nav.reverse_checked_at)
                nav.route_at=1.3
                nav.step(pose(),(-.02,0,.1),True,1.4)
                self.assertEqual(nav.reverse_since,1.4)

    def test_sparse_or_out_of_order_reverse_samples_restart_confirmation(self):
        for next_time in (1.6,3.71,1.1):
            nav=self.walk();nav.step(pose(),(-.02,0,.1),True,1.2)
            nav.step(pose(),(-.02,0,.1),True,next_time)
            self.assertEqual(nav.phase,'walk');self.assertEqual(nav.reverse_since,next_time)
            self.assertEqual(nav.reverse_checked_at,next_time)
            self.assertEqual(nav.decision['reverse_blocked_elapsed'],0)

    def test_reverse_path_also_requires_continuous_confirmation(self):
        nav=self.walk();backward=[[0,0],[-.1,0]]
        for i in range(13):nav.step(pose(),(.1,0,.1),True,1.2+i*.2,local_path=backward)
        self.assertEqual(nav.phase,'walk')
        with self.assertRaisesRegex(Rejected,'持续要求倒退'):
            nav.step(pose(),(.1,0,.1),True,3.71,local_path=backward)

    def test_final_align_completes_within_feedback_allowance(self):
        for offset in (.21,.2+.02):
            nav=self.final()
            for t in (.1,.3,.51):nav.step(pose(offset,yaw=1),(0,0,0),True,t)
            self.assertEqual(nav.phase,'done');self.assertIsNone(nav.drift_since)

    def test_aligned_position_outside_allowance_waits_then_rejects_or_recovers(self):
        for recover in (False,True):
            nav=self.final()
            for t in (.1,.3,.51):nav.step(pose(.23,yaw=1),(0,0,0),True,t)
            self.assertEqual(nav.phase,'final_align')
            self.assertEqual(nav.decision['reason'],'arrival_outside_tolerance')
            if recover:
                nav.step(pose(.2+.02,yaw=1),(0,0,0),True,.55)
                self.assertEqual(nav.phase,'done');self.assertIsNone(nav.drift_since)
            else:
                with self.assertRaisesRegex(Rejected,'持续偏离'):
                    nav.step(pose(.23,yaw=1),(0,0,0),True,.61)

    def test_inner_stop_and_closest_approach(self):
        nav=self.walk();self.assertAlmostEqual(nav.walk_stop_radius,.11)
        nav.step(pose(1.81),(.1,0,0),True,1.2);self.assertEqual(nav.phase,'walk')
        nav.step(pose(1.84),(.1,0,0),True,1.3);self.assertEqual(nav.phase,'walk')
        nav.step(pose(1.82),(.1,0,0),True,1.4);self.assertEqual(nav.phase,'settle_final_align')
        outside=self.walk();outside.step(pose(1.81),(.1,0,0),True,1.2)
        outside.step(pose(1.79),(.1,0,0),True,1.3)
        self.assertEqual(outside.phase,'settle_final_align')
        nav=self.walk();nav.step(pose(1.9),(.1,0,0),True,1.2)
        self.assertEqual(nav.phase,'settle_final_align');self.assertEqual(nav.position_tolerance,.2)
        for radius,expected in ((.15,.08),(.2,.11),(.5,.275)):
            self.assertAlmostEqual(StagedNavigation(dict(pose(2),arrival_radius=radius),0).walk_stop_radius,expected)

    def final(self):
        nav=StagedNavigation(pose(yaw=1),0);nav.configure([[.1,0],[0,0]],pose(.1),0);return nav

    def test_drift_confirmation_reset_sampling_and_hard_limit(self):
        nav=self.final()
        for t,x in ((.1,.24),(.3,.24),(.4,.21),(.6,.24),(1.1,.24),(1.3,.24)):
            nav.step(pose(x), (0,0,.1),True,t)
        with self.assertRaisesRegex(Rejected,'持续偏离'):nav.step(pose(.24),(0,0,.1),True,1.61)
        with self.assertRaises(Rejected):self.final().step(pose(.321),(0,0,.1),True,.1)
        nav=self.final()
        for t in (.1,.3,.6):nav.step(pose(.21,yaw=1),(0,0,0),True,t)
        self.assertEqual(nav.phase,'done') # the existing +.02m feedback allowance applies here too
        self.assertEqual(nav.position_tolerance,.2)

    def test_turn_hysteresis(self):
        c=ContinuousTurn();c.reset(0)
        self.assertGreater(c.command(math.radians(10),.1),0)
        for t,degrees in ((.2,6),(.3,8),(.4,-9),(.5,7)):
            self.assertEqual(c.command(math.radians(degrees),t),0)
        self.assertLess(c.command(math.radians(-9.1),.6),0)

    def test_grid_types_bounds_and_validation_cost(self):
        cm=TurnCollisionMap();m=dict(frame='map',width=400,height=400,resolution=.05,origin=dict(x=0,y=0,yaw=0))
        cells=[0]*160000
        for bad in (-2,101,0.,'0',None,object()):
            cells[-1]=bad;cm.replace(m,cells,10);self.assertFalse(cm.fresh(10))
        cells[-1]=-1;cm.replace(m,cells,10);self.assertTrue(cm.fresh(10))
        cells[-1]=100;cm.replace(m,tuple(cells),10);self.assertTrue(cm.fresh(10))
        start=time.perf_counter()
        for _ in range(5):cm.replace(m,cells,10)
        fast=time.perf_counter()-start
        start=time.perf_counter()
        for _ in range(5):
            self.assertTrue(all(isinstance(v,int) and -1<=v<=100 for v in cells));tuple(cells)
        self.assertLess(fast,time.perf_counter()-start)

    def test_control_hot_path_and_diagnostics(self):
        c=Control();c.arm('browser-test',True,True)
        # Every bridge method serializes motion through gate; no slow operation
        # may acquire/retain the lease lock (including nested stop/cancel).
        for method in (Bridge.tick,Bridge.tick_control,Bridge.stop,Bridge.cancel,Bridge.arm,Bridge.goal,Bridge.prepare_staged_goal,Bridge.send_stage_goal):
            source=inspect.getsource(method)
            self.assertNotIn('with self.gate,',source)
        b=Bridge.__new__(Bridge);b.gate=threading.RLock();b.app=SimpleNamespace(control=c,event=lambda *a:None)
        b.goal_generation=b.phase_generation=0;b.ready=True;b.planner=False
        entered=threading.Event();release=threading.Event()
        def publish(value):
            entered.set();release.wait(2)
        b.enable_pub=SimpleNamespace(publish=publish);b.vel_pub=SimpleNamespace(publish=lambda _:None);b.Twist=lambda:None
        t=threading.Thread(target=b.stop);t.start();self.assertTrue(entered.wait(1))
        # stop has already disarmed; heartbeat must reject promptly, without
        # waiting for the blocked ROS publisher.
        try:
            start=time.monotonic()
            with self.assertRaises(Rejected):c.beat('browser-test')
            self.assertLess(time.monotonic()-start,.1)
        finally:release.set();t.join(1)
        c.arm('browser-test',True,True,now=10)
        c.beat('browser-test',now=10.3,diagnostics=dict(rtt=32,retries=1,bad='x',maxGap=float('nan')))
        self.assertEqual(c.heartbeat_client,dict(rtt=32,retries=1))
        self.assertAlmostEqual(c.heartbeat_last_gap,.3)
        self.assertGreaterEqual(c.heartbeat_max_lock_wait,c.heartbeat_lock_wait)

    def test_tick_ros_publish_does_not_block_accepted_heartbeat(self):
        c=Control();c.arm('browser-test',True,True)
        entered=threading.Event();release=threading.Event();errors=[]
        def publish(value):
            if c.lock._is_owned():errors.append('control lock held during ROS IPC')
            entered.set();release.wait(2)
        b=Bridge.__new__(Bridge);b.gate=threading.RLock();b.app=SimpleNamespace(control=c)
        b.navigation_ready=lambda:True;b.beat_pub=SimpleNamespace(publish=publish)
        b.vel_pub=SimpleNamespace(publish=lambda value:None);b.Twist=lambda:None
        t=threading.Thread(target=lambda:b.tick_control(time.monotonic()));t.start()
        try:
            self.assertTrue(entered.wait(1));start=time.monotonic()
            c.beat('browser-test')
            self.assertLess(time.monotonic()-start,.1);self.assertEqual(c.heartbeat_count,1)
        finally:release.set();t.join(1)
        self.assertFalse(errors)

    def test_workspace_cached_disk_reads_and_mutation_invalidation(self):
        with tempfile.TemporaryDirectory() as root:
            source=Path(root)/'source.pcd';write_pcd(source,[(0,0,0)])
            app=SimpleNamespace(pcd_path=str(source),children={},invalidate_preview=lambda:None,event=lambda *a:None)
            ws=Workspace(app,root);first=ws.snapshot();id=first['selected']['manifest']['id']
            with patch.object(ws.library,'read',side_effect=AssertionError('unexpected disk read')):
                self.assertEqual(first,ws.snapshot());self.assertTrue(ws.legacy_safe())
            ws.route('/api/annotations/points',dict(map_id=id,version=1,name='p',x=0,y=0,yaw=0))
            self.assertEqual(ws.snapshot()['selected']['version'],2)
            ws.route('/api/library/select',dict(map_id=id));self.assertIsNone(ws._snapshot_cache)
            ws.snapshot();ws.job_start('test',lambda:ws.library.restore(id,1))
            deadline=time.monotonic()+2
            while ws.job['status']=='running' and time.monotonic()<deadline:time.sleep(.005)
            self.assertEqual(ws.snapshot()['selected']['version'],3)
            self.assertEqual(ws.snapshot()['job']['status'],'done')
            release=threading.Event()
            def failing():
                release.wait(2)
                raise ValueError('expected failure')
            ws.job_start('failure',failing)
            with patch.object(ws.library,'read',side_effect=AssertionError('partial library read')):
                self.assertEqual(ws.snapshot()['selected']['version'],3)
                self.assertEqual(ws.snapshot()['job']['status'],'running')
            release.set()
            deadline=time.monotonic()+2
            while ws.job['status']=='running' and time.monotonic()<deadline:time.sleep(.005)
            self.assertEqual(ws.snapshot()['job']['status'],'failed')
            self.assertEqual(ws.snapshot()['selected']['version'],3)
