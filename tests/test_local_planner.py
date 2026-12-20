"""Physical planner regressions, using real grids and closed-loop integration."""
import math
import random
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch, Mock

from control import Control, Rejected
from geometry import ZoneRules
from local_planner import ClearanceField, ForwardArcPlanner, RADIUS, ESCAPE_EXIT
from map_utils import footprint_grid_issue
from ros_bridge import Bridge
from staged_navigation import StagedNavigation, angle
from turn_control import TurnCollisionMap


def grid(top=None,bottom=None):
    m=dict(frame='map',width=160,height=100,resolution=.025,origin=dict(x=-1,y=-1.25,yaw=0))
    cells=[100 if (top is not None and (y+.5)*.025-1.25>=top) or
           (bottom is not None and (y+.5)*.025-1.25<=bottom) else 0
           for y in range(100) for x in range(160)]
    return m,cells


def pose(x=0,y=0,yaw=0):return dict(x=x,y=y,yaw=yaw)


class DistanceTests(unittest.TestCase):
    def test_exact_edt_against_brute_force_rotated_unknown_and_outside(self):
        rng=random.Random(89)
        for yaw in (0,.73):
            m=dict(width=17,height=13,resolution=.1,origin=dict(x=2,y=-1,yaw=yaw))
            cells=[0]*221
            for index in (31,100,171):cells[index]=-1 if index==100 else 100
            f=ClearanceField(m,cells)
            obstacles=[(i%17,i//17) for i,v in enumerate(cells) if v]
            for row in range(13):
                for col in range(17):
                    exact=min((col-x)**2+(row-y)**2 for x,y in obstacles)
                    self.assertEqual(f.squared[row*17+col],exact)
                    gx,gy=(col+.5)*.1,(row+.5)*.1
                    x=2+math.cos(yaw)*gx-math.sin(yaw)*gy
                    y=-1+math.sin(yaw)*gx+math.cos(yaw)*gy
                    expected=min(gx,gy,1.7-gx,1.3-gy,*(math.hypot(max(ox*.1-gx,0,gx-(ox+1)*.1),max(oy*.1-gy,0,gy-(oy+1)*.1)) for ox,oy in obstacles))
                    self.assertAlmostEqual(f.clearance(x,y),expected)
            self.assertEqual(f.clearance(100,100),0)
            for _ in range(200):
                x,y=2+rng.uniform(-1,2),-1+rng.uniform(-1,2)
                c=f.clearance(x,y)
                if c>.01:
                    self.assertIsNone(footprint_grid_issue(m,cells,x,y,c-1e-8,occupied_threshold=100))

    def test_single_obstacle_empty_and_gradient(self):
        m,c=grid();c[50*160+80]=100;f=ClearanceField(m,c)
        self.assertEqual(f.squared[53*160+84],25)
        self.assertGreater(f.gradient(1.4,.025)[0],0)
        empty=ClearanceField(m,[0]*16000)
        self.assertAlmostEqual(empty.clearance(0,0),1.)

    def test_map_cache_invalidation_and_freshness(self):
        m,c=grid();cm=TurnCollisionMap(clock=lambda:10.1);cm.replace(m,c,10)
        self.assertIs(cm.clearance_field(),cm.clearance_field())
        first=cm.clearance_field();cm.replace(m,c,10.1)
        self.assertIsNot(first,cm.clearance_field())
        with self.assertRaises(Rejected):cm.clearance_field(10.701)
        cm.invalidate()
        with self.assertRaises(Rejected):cm.clearance(pose())


class ArcTests(unittest.TestCase):
    def simulate(self,f,p,target,route,rules=None,steps=260):
        planner=ForwardArcPlanner();previous=(0,0,0);records=[]
        for i in range(steps):
            command,path,d=planner.plan(p,route,target,f,rules,previous,i*.1)
            self.assertGreaterEqual(command[0],0);self.assertLessEqual(command[0],.30)
            self.assertEqual(command[1],0);self.assertLessEqual(abs(command[2]),.50)
            self.assertNotIn(d['mode'],('blocked','hard_blocked','boxed_in'))
            cs=[f.clearance(*q) for q in path]
            if d['mode']=='planner_forward':self.assertGreaterEqual(min(cs),RADIUS)
            if d['mode']=='escape_forward':
                self.assertGreaterEqual(min(cs),d['clearance']-.01)
                self.assertGreater(cs[-1],cs[0])
            if rules:self.assertTrue(all(rules.allowed(q,radius=RADIUS) for q in path))
            records.append((dict(p),command,d))
            pts,a=planner.trajectory(p,command[0],command[2],.1,.1)
            p=pose(*pts[-1],a);previous=command
            if math.hypot(p['x']-target['x'],p['y']-target['y'])<.20:return records,p
        self.fail('did not reach goal: '+str(p))

    def test_narrow_corridor_moves_right_and_reaches_goal(self):
        f=ClearanceField(*grid(.6,-.6))
        records,p=self.simulate(f,pose(y=.15),pose(1.7),[[0,0],[1.7,0]])
        self.assertLess(records[0][1][2],0)
        self.assertLess(abs(p['y']),.06)

    def test_recorded_doorway_escape_hysteresis_then_forward_arrival(self):
        f=ClearanceField(*grid(.26,-.70))
        records,p=self.simulate(f,pose(yaw=math.pi/2),pose(1.7,-.15),[[0,0],[1.7,-.15]])
        modes=[d['mode'] for _,_,d in records]
        self.assertIn('escape_turn',modes);self.assertIn('escape_forward',modes)
        normal=next(i for i,m in enumerate(modes) if m=='planner_forward')
        self.assertLess(normal*.1,6)
        self.assertGreaterEqual(records[normal][2]['clearance'],ESCAPE_EXIT)
        self.assertTrue(all(d['clearance']>=.22 for _,_,d in records))

    def test_hard_floor_boxed_unknown_boundary_and_keepout(self):
        for top,bottom,mode in ((.18,-.70,'hard_blocked'),(.27,-.27,'boxed_in')):
            f=ClearanceField(*grid(top,bottom))
            cmd,_,d=ForwardArcPlanner().plan(pose(),[],pose(1),f)
            self.assertEqual(cmd,(0,0,0));self.assertEqual(d['mode'],mode)
        m,c=grid(.26,-.70);c[50*160+40]=-1
        for f,p in ((ClearanceField(m,c),pose()),(ClearanceField(*grid()),pose(-.8))):
            self.assertEqual(ForwardArcPlanner().plan(p,[],pose(1),f)[2]['mode'],'hard_blocked')
        f=ClearanceField(*grid(.26,-.70))
        rules=ZoneRules([dict(name='right forbidden',type='keepout',vertices=[[-.8,-.32],[2,-.32],[2,-1],[-.8,-1]])])
        cmd,path,d=ForwardArcPlanner().plan(pose(),[],pose(1),f,rules)
        self.assertEqual(cmd,(0,0,0));self.assertEqual(d['mode'],'boxed_in')

    def test_timeout_and_recovery_hysteresis(self):
        f=ClearanceField(*grid(.26,-.70));p=ForwardArcPlanner()
        p.plan(pose(),[],pose(1),f,now=0)
        with self.assertRaisesRegex(Rejected,'6 秒'):p.plan(pose(),[],pose(1),f,now=6)
        p=ForwardArcPlanner();p.plan(pose(),[],pose(1),f,now=0)
        p.plan(pose(y=-.02),[],pose(1),f,now=1)
        self.assertIsNotNone(p.escape_since)
        p.plan(pose(y=-.10),[],pose(1),f,now=2)
        self.assertIsNone(p.escape_since)

    def test_large_escape_turn_progress_beyond_six_seconds_and_total_cap(self):
        f=ClearanceField(*grid(.26,-.70))
        seed=ForwardArcPlanner()
        seed.plan(pose(yaw=math.pi/2),[],pose(1),f,now=0)
        heading=seed.escape_heading
        p=ForwardArcPlanner()
        for i in range(81):
            body=pose(yaw=angle(heading+math.radians(150)-.03*i))
            cmd,_,diag=p.plan(body,[],pose(1),f,now=i*.1)
            if i==0:self.assertEqual(diag['mode'],'escape_turn')
        self.assertGreater(p.escape_progress_at,7)
        # No movement after the last measurement still hits the total limit,
        # even though the no-progress limit has not yet expired.
        with self.assertRaisesRegex(Rejected,'12 秒'):
            p.plan(body,[],pose(1),f,now=12)
        p=ForwardArcPlanner()
        for now in (0,1,3,5.9):p.plan(pose(yaw=heading+math.radians(150)),[],pose(1),f,now=now)
        with self.assertRaisesRegex(Rejected,'6 秒'):
            p.plan(pose(yaw=heading+math.radians(150)),[],pose(1),f,now=6)

    def test_clearance_progress_refreshes_timeout_and_oscillation_does_not(self):
        f=ClearanceField(*grid(.26,-.70));p=ForwardArcPlanner()
        p.plan(pose(),[],pose(1),f,now=0)
        p.plan(pose(y=-.02),[],pose(1),f,now=5)
        self.assertEqual(p.escape_progress_at,5)
        p.plan(pose(y=-.04),[],pose(1),f,now=10)
        self.assertEqual(p.escape_progress_at,10)
        p=ForwardArcPlanner()
        for i in range(60):
            p.plan(pose(yaw=math.pi/2+(.02 if i%2 else 0)),[],pose(1),f,now=i*.1)
        with self.assertRaisesRegex(Rejected,'6 秒'):
            p.plan(pose(yaw=math.pi/2),[],pose(1),f,now=6)

    def test_eighty_cm_doorway_slows_and_open_space_reaches_full_speed(self):
        corridor=ClearanceField(*grid(.40,-.40))
        records,_=self.simulate(corridor,pose(),pose(1.7),[[0,0],[1.7,0]])
        self.assertTrue(all(d['mode']=='planner_forward' for _,_,d in records))
        self.assertLess(records[0][1][0],.30)
        self.assertGreaterEqual(records[0][1][0],.15)
        open_field=ClearanceField(*grid())
        speed=ForwardArcPlanner().plan(pose(),[],pose(1.7),open_field)[0][0]
        self.assertAlmostEqual(speed,.30)
        near=ForwardArcPlanner().plan(pose(),[],pose(.35),open_field)[0][0]
        self.assertLess(near,speed)
        # Higher speed includes reaction latency and braking distance.
        cmd,path,_=ForwardArcPlanner().plan(pose(),[],pose(1.7),open_field)
        self.assertGreaterEqual(math.dist(path[0],path[-1]),.30*(1.2+.2+.30/.35))

    def test_new_front_obstacle_turns_toward_open_side(self):
        m,c=grid()
        for y in range(43,57):
            for x in range(65,70):c[y*160+x]=100
        f=ClearanceField(m,c)
        records,p=self.simulate(f,pose(),pose(1.7),[[0,0],[1.7,0]],steps=500)
        self.assertTrue(any(d['mode']=='turn_avoid' for _,_,d in records))
        self.assertTrue(any(abs(p['y'])>.4 for p,_,_ in records))


class BridgeTests(unittest.TestCase):
    def test_checked_avoidance_turn_survives_global_heading_gate(self):
        nav=StagedNavigation(pose(2),0);nav.configure([[0,0],[2,0]],pose(),0)
        nav._begin('walk',pose(),0)
        for mode in ('turn_avoid','escape_turn'):
            self.assertEqual(nav.step(pose(yaw=1.2),(0,0,.25),True,1,planner_mode=mode),(0,0,.25))
            self.assertEqual(nav.phase,'walk')
        self.assertEqual(nav.step(pose(yaw=1.2),(0,0,.25),False,1.1,planner_mode='turn_avoid'),(0,0,0))
        self.assertEqual(nav.step(pose(yaw=1.2),(0,0,.25),True,6,planner_mode='turn_avoid'),(0,0,0))

    def test_initial_align_can_escape_then_resume_without_teb_action(self):
        b=Bridge.__new__(Bridge);b.gate=threading.RLock();c=Control()
        m,cells=grid(.26,-.70);clock=[time.monotonic()]
        b.app=SimpleNamespace(control=c,workspace=None,lock=threading.RLock(),map_meta=m,cells=cells,map_version=1,event=lambda *a:None)
        b.pose=pose(yaw=math.pi/2);b.goal_generation=b.phase_generation=1;b.turn_key=None
        from turn_control import ContinuousTurn
        b.turn_controller=ContinuousTurn();b.turn_map=TurnCollisionMap(clock=lambda:clock[0])
        b.turn_map.replace(m,cells,clock[0]);b.local_path=[];b.local_path_at=None
        b.native_action_active=False;b.last_stage_phase=None
        b.navigation_ready=lambda:True
        b.Twist=lambda:SimpleNamespace(linear=SimpleNamespace(x=0,y=0),angular=SimpleNamespace(z=0))
        outputs=[];b.vel_pub=SimpleNamespace(publish=lambda msg:outputs.append((msg.linear.x,msg.linear.y,msg.angular.z)))
        b.beat_pub=SimpleNamespace(publish=lambda _:None)
        b.staged=StagedNavigation(pose(1.7,-.15),clock[0]);b.staged.configure([[0,0],[1.7,-.15]],b.pose,clock[0])
        c.arm('browser-test',True,True);c.active_goal=True
        phases=[];modes=[]
        for i in range(110):
            c.beat('browser-test');clock[0]+=.1;b.turn_map.replace(m,cells,clock[0])
            b.tick_control(clock[0])
            self.assertIsNotNone(b.staged)
            phases.append(b.staged.phase);modes.append(b.staged.decision.get('mode'))
            cmd=outputs[-1];points,a=ForwardArcPlanner.trajectory(b.pose,cmd[0],cmd[2],.1,.1)
            b.pose=pose(*points[-1],a)
            if modes[-1] is None and i>0:break
        self.assertIn('escape_turn',modes);self.assertIn('escape_forward',modes)
        self.assertGreaterEqual(b.turn_map.clearance(b.pose),ESCAPE_EXIT)
        self.assertEqual(phases[0],'align')
        self.assertTrue(all(v>=0 and y==0 and abs(w)<=.5 for v,y,w in outputs))

    def test_align_uses_one_frame_for_clearance_and_footprint_without_require_clear(self):
        from turn_control import ContinuousTurn
        for phase in ('align','final_align'):
            for conflict in (False,True):
                b=Bridge.__new__(Bridge)
                b.app=SimpleNamespace(workspace=None);b.pose=pose()
                b.staged=SimpleNamespace(phase=phase,phase_at=0,rotation_yaw=1)
                b.goal_generation=1;b.turn_key=None;b.turn_controller=ContinuousTurn()
                field=ClearanceField(*grid())
                b.turn_map=SimpleNamespace(clearance_field=Mock(return_value=field),
                    require_clear=Mock(side_effect=AssertionError('second map read')))
                b.forward_command=Mock(return_value=((.06,0,0),True))
                with patch('ros_bridge.footprint_grid_issue',return_value={'kind':'occupied'} if conflict else None) as check:
                    command,fresh=b.staged_command(1)
                b.turn_map.clearance_field.assert_called_once_with()
                b.turn_map.require_clear.assert_not_called()
                check.assert_called_once_with(field.meta,field.cells,0,0,RADIUS,occupied_threshold=100)
                if conflict:
                    b.forward_command.assert_called_once_with(1,field)
                    self.assertEqual(command,(.06,0,0))
                else:b.forward_command.assert_not_called()
                self.assertTrue(fresh)

    def test_walk_ignores_teb_and_replans_without_motion_locks(self):
        b=Bridge.__new__(Bridge);b.gate=threading.RLock();control=Control()
        m,cells=grid();b.app=SimpleNamespace(control=control,workspace=None,lock=threading.RLock(),map_meta=m,cells=cells,map_version=1)
        b.pose=pose();b.staged=StagedNavigation(pose(1.7),0)
        b.staged.configure([[0,0],[1.7,0]],b.pose,0);b.staged._begin('walk',b.pose,0)
        b.turn_map=TurnCollisionMap();b.turn_map.replace(m,cells,time.monotonic())
        b.goal_generation=1;b.cmd=(-.02,.1,0);b.cmd_at=time.monotonic();b.native_action_active=False
        command,fresh=b.staged_command(1)
        self.assertTrue(fresh);self.assertGreater(command[0],0);self.assertEqual(command[1],0)
        done=threading.Event();errors=[]
        def request(start,target):
            if b.gate._is_owned() or control.lock._is_owned():errors.append('lock held')
            acquired=b.gate.acquire(timeout=.2)
            if not acquired:errors.append('gate blocked')
            else:b.gate.release()
            return [[0,0],[.5,.2],[1.7,0]]
        b.request_global_plan=request
        b.schedule_replan(2)
        until=time.monotonic()+1
        while b.replan_pending and time.monotonic()<until:done.wait(.005)
        self.assertFalse(b.replan_pending);self.assertFalse(errors)
        self.assertEqual(b.staged.route,[[0,0],[.5,.2],[1.7,0]])
        self.assertEqual(b.path,b.staged.route)
        # A cancelled in-flight request cannot update a new task.
        entered=threading.Event();release=threading.Event()
        def slow(*args):entered.set();release.wait(1);return [[0,0],[1.7,0]]
        b.request_global_plan=slow;b.schedule_replan(4);self.assertTrue(entered.wait(1))
        b.goal_generation+=1;release.set()
        until=time.monotonic()+1
        while b.replan_pending and time.monotonic()<until:done.wait(.005)
        self.assertEqual(b.staged.route,[[0,0],[.5,.2],[1.7,0]])


if __name__=='__main__':unittest.main()

class FieldFixRegressions(unittest.TestCase):
    def test_subcell_exact_distance_and_no_artificial_penalty(self):
        m=dict(width=60,height=60,resolution=.05,origin=dict(x=0,y=0,yaw=0))
        cells=[0]*3600;cells[30*60+30]=100
        f=ClearanceField(m,cells)
        self.assertGreaterEqual(f.clearance(1.525-.38,1.525),.34)
        rng=random.Random(41)
        for _ in range(600):
            x,y=rng.uniform(0,3),rng.uniform(0,3)
            exact=min(x,y,3-x,3-y,math.hypot(max(1.5-x,0,x-1.55),max(1.5-y,0,y-1.55)))
            self.assertLessEqual(f.clearance(x,y),exact+1e-12)
            self.assertAlmostEqual(f.clearance(x,y),exact)

    def test_align_exit_resets_timer_refreshes_heading_and_hands_off(self):
        from turn_control import ContinuousTurn
        for phase in ('align','final_align'):
            b=Bridge.__new__(Bridge);b.app=SimpleNamespace(workspace=None);b.pose=pose()
            b.staged=StagedNavigation(pose(2,yaw=1.2),0)
            b.staged.route=[[0,0],[2,0]];b.staged.phase=phase;b.staged.rotation_yaw=1.2
            b.goal_generation=1;b.turn_key=None;b.turn_controller=ContinuousTurn()
            b.forward_planner=ForwardArcPlanner();b.forward_planner.escape_since=0
            b.forward_planner.escape_progress_at=0;b.forward_planner.escape_mode='escape_forward'
            b.turn_map=SimpleNamespace(clearance_field=lambda:ClearanceField(*grid()))
            b.staged_command(10)
            self.assertIsNone(b.forward_planner.escape_since)
            self.assertIsNone(b.forward_planner.escape_progress_at)
            self.assertEqual(b.staged.phase,'settle_walk' if phase=='align' else 'final_align')
            self.assertEqual(b.staged.rotation_yaw,0 if phase=='align' else 1.2)

    def test_displacement_counts_but_total_cap_still_applies(self):
        f=ClearanceField(*grid(.26,-.70));p=ForwardArcPlanner()
        p.plan(pose(),[],pose(2),f,now=0)
        p.escape_mode='escape_forward'
        p.plan(pose(x=.09),[],pose(2),f,now=5.9)
        self.assertEqual(p.escape_progress_at,5.9)
        p.escape_mode='escape_forward'
        p.plan(pose(x=.18),[],pose(2),f,now=11)
        self.assertEqual(p.escape_progress_at,11)
        with self.assertRaisesRegex(Rejected,'12 秒'):p.plan(pose(x=.27),[],pose(2),f,now=12)

    def test_static_unknown_margin_keeps_zone_radius(self):
        b=Bridge.__new__(Bridge);m,c=grid();rules=Mock();rules.allowed.return_value=True
        b.app=SimpleNamespace(lock=threading.RLock(),map_meta=m,cells=c,map_version=1,workspace=SimpleNamespace(rules=rules))
        b.boundary_key=(id(c),1);b.boundary_field=SimpleNamespace(clearance=lambda *p:.24)
        self.assertTrue(b.planner_rules().allowed((0,0),radius=.28))
        rules.allowed.assert_called_once_with((0,0),radius=.28)


class DynamicArcTests(unittest.TestCase):
    @staticmethod
    def actor(x=1.1,y=.05,vx=-.7,vy=0,radius=.15):
        return dict(x=x,y=y,vx=vx,vy=vy,radius=radius,speed=math.hypot(vx,vy),moving=True,age=0)

    def test_oncoming_early_steering_and_spacetime_safety(self):
        f=ClearanceField(*grid());a=self.actor(x=1.6)
        cmd,path,d=ForwardArcPlanner().plan(pose(),[],pose(2),f,dynamic_actors=[a])
        self.assertEqual(d['mode'],'planner_forward');self.assertLess(cmd[2],0)
        for k,p in enumerate(path[:9]):
            t=k*.15
            self.assertGreaterEqual(math.hypot(p[0]-a['x']-a['vx']*t,p[1]-a['y']),a['radius']+RADIUS+.06+.08*t)

    def test_crossing_yield_resume_and_six_second_cap(self):
        f=ClearanceField(*grid());p=ForwardArcPlanner();a=self.actor(x=.65,y=-.8,vx=0,vy=1,radius=.2)
        for now in (0,1,5.99):
            cmd,_,d=p.plan(pose(),[],pose(2),f,now=now,dynamic_actors=[a])
            self.assertEqual(cmd,(0,0,0));self.assertEqual(d['mode'],'yield_wait')
        with self.assertRaisesRegex(Rejected,'6 秒'):p.plan(pose(),[],pose(2),f,now=6,dynamic_actors=[a])
        cmd,_,d=p.plan(pose(),[],pose(2),f,now=6.1)
        self.assertEqual(d['mode'],'planner_forward');self.assertGreater(cmd[0],0);self.assertIsNone(p.yield_since)
        for change in (dict(moving=False),dict(age=.56)):
            stale=dict(a,**change)
            self.assertEqual(ForwardArcPlanner().plan(pose(),[],pose(2),f,dynamic_actors=[stale])[2]['mode'],'planner_forward')

    def test_stationary_wait_then_turn_and_closed_corridor_cap(self):
        m,c=grid()
        for y in range(43,57):
            for x in range(52,58):c[y*160+x]=100
        f=ClearanceField(m,c);p=ForwardArcPlanner()
        self.assertGreaterEqual(f.clearance(0,0),RADIUS)
        self.assertEqual(p.plan(pose(),[],pose(2),f,now=0)[2]['mode'],'yield_wait')
        self.assertEqual(p.plan(pose(),[],pose(2),f,now=1.8)[2]['mode'],'turn_avoid')
        # Narrow chamber: current footprint safe but no reachable free radial ray.
        m,c=grid(.30,-.30)
        for row in range(100):
            for col in range(160):
                if abs((col+.5)*.025-1)>.30:c[row*160+col]=100
        f=ClearanceField(m,c);p=ForwardArcPlanner()
        self.assertEqual(p.plan(pose(),[],pose(2),f,now=0)[2]['mode'],'yield_wait')
        with self.assertRaisesRegex(Rejected,'6 秒'):p.plan(pose(),[],pose(2),f,now=6)

    def test_stage_yield_keeps_goal_and_resets_confirmations(self):
        n=StagedNavigation(pose(2),0);n.configure([[0,0],[2,0]],pose(),0);n._begin('walk',pose(),0)
        n.heading_since=n.reverse_since=0
        for now in (1,3,5):
            n.update_route([[0,0],[2,0]],now)
            self.assertEqual(n.step(pose(),(0,0,0),True,now,planner_mode='yield_wait'),(0,0,0))
            self.assertEqual(n.phase,'walk');self.assertEqual(n.decision['reason'],'yield_wait')
            self.assertEqual(n.progress_at,now);self.assertIsNone(n.reverse_since)
        with self.assertRaisesRegex(Rejected,'6 秒'):n.step(pose(),(0,0,0),True,7,planner_mode='yield_wait')

    def test_dynamic_planner_latency(self):
        f=ClearanceField(*grid());p=ForwardArcPlanner();samples=[]
        actors=[self.actor(x=1.6),self.actor(x=1.9,y=-.7)]
        for k in range(15):
            at=time.perf_counter();p.plan(pose(),[],pose(2),f,now=k*.05,dynamic_actors=actors)
            samples.append(time.perf_counter()-at)
        self.assertLess(sorted(samples)[len(samples)//2],.035)


class GlobalFallbackTests(unittest.TestCase):
    def bridge(self,answer,rules=None,field=None):
        m,c=grid();col=int(1/.025);row=int(1.25/.025);c[row*160+col]=100
        b=Bridge.__new__(Bridge);b.app=SimpleNamespace(lock=threading.RLock(),map_meta=m,cells=c,
            workspace=SimpleNamespace(rules=rules) if rules else None)
        b.turn_map=TurnCollisionMap();b.turn_map.replace(m,[0]*len(c),time.monotonic())
        if field:b.turn_map.clearance_field=lambda:field
        b.stamped_pose=lambda p:p;b.path_points=lambda p,**kw:p
        calls=[]
        def service(start,target,tolerance):
            calls.append((start,tolerance));return SimpleNamespace(plan=answer(start,tolerance,len(calls)))
        b.ros=SimpleNamespace(wait_for_service=lambda *a,**kw:None,ServiceProxy=lambda *a:service)
        return b,calls

    def test_recovers_stale_start_and_prepends_real_pose(self):
        def answer(start,tol,n):return [[start['x'],start['y']],[2,0]] if n>2 else []
        b,calls=self.bridge(answer)
        with patch.dict('sys.modules',{'nav_msgs.srv':SimpleNamespace(GetPlan=object)}):points=b.request_global_plan(pose(),pose(2))
        self.assertEqual(points[0],[0,0]);self.assertEqual(points[-1],[2,0])
        self.assertEqual([c[1] for c in calls],[.05,.15,.15])
        self.assertAlmostEqual(math.hypot(calls[2][0]['x'],calls[2][0]['y']),.15)

    def test_rejects_keepout_and_unsafe_bridges_and_stale_field(self):
        for kind in ('keepout','bridge','hard_floor','stale'):
            rules=SimpleNamespace(allowed=lambda p:math.hypot(*p)<.07) if kind=='keepout' else None
            field=SimpleNamespace(clearance=lambda x,y:.1 if (kind=='hard_floor' or math.hypot(x,y)>.04) else .4) if kind in ('bridge','hard_floor') else None
            b,calls=self.bridge(lambda *a:[],rules,field)
            if kind=='stale':b.turn_map.at-=1
            with patch.dict('sys.modules',{'nav_msgs.srv':SimpleNamespace(GetPlan=object)}):self.assertEqual(b.request_global_plan(pose(),pose(2)),[])
            self.assertEqual(len(calls),2)

    def test_retries_bounded_to_six_offsets(self):
        b,calls=self.bridge(lambda *a:[])
        with patch.dict('sys.modules',{'nav_msgs.srv':SimpleNamespace(GetPlan=object)}):self.assertEqual(b.request_global_plan(pose(),pose(2)),[])
        self.assertEqual(len(calls),8)

    def test_tolerance_retry_returns_without_offset(self):
        b,calls=self.bridge(lambda start,tol,n:[[0,0],[2,0]] if tol==.15 else [])
        with patch.dict('sys.modules',{'nav_msgs.srv':SimpleNamespace(GetPlan=object)}):self.assertEqual(b.request_global_plan(pose(),pose(2)),[[0,0],[2,0]])
        self.assertEqual(len(calls),2)
