import math
import unittest
import json
import threading
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from control import Rejected
from staged_navigation import StagedNavigation, path_heading, angle, arrival_radius
from ros_bridge import Bridge


def pose(x=0,y=0,yaw=0):
    return dict(x=x,y=y,yaw=yaw)


class NavigationTests(unittest.TestCase):
    def test_native_oscillation_failure_is_explained_without_changing_stop(self):
        nav=StagedNavigation(pose(2),0)
        detail='Robot is oscillating. Even after executing recovery behaviors.'
        with self.assertRaisesRegex(Rejected,'振荡失败（状态 4）.*Robot is oscillating'):
            nav.planner_finished(4,pose(),2,detail)
        with self.assertRaisesRegex(Rejected,'状态 4.*no valid plan'):
            nav.planner_finished(4,pose(),2,'no valid plan')

    def test_recorded_unsafe_preplanning_stops_before_native_action_or_motor_command(self):
        from geometry import ZoneRules,zone_input
        r=ZoneRules([zone_input(dict(name='现场禁行区',vertices=[[-.381713,.929933],[1.135335,.929933],[1.135335,2.638014],[-.381713,2.638014]]))])
        for x,y in ((.658194,.50),(.681094,.516625)):
            published=[];cancelled=[];events=[]
            bridge=Bridge.__new__(Bridge);bridge.gate=threading.RLock()
            c=SimpleNamespace(lock=threading.RLock(),active_goal=True,enabled=True)
            def stop(reason):c.enabled=False;c.active_goal=False
            c.stop=stop
            bridge.app=SimpleNamespace(control=c,workspace=SimpleNamespace(rules=r),event=lambda *args:events.append(args))
            bridge.goal_generation=1;bridge.phase_generation=0
            bridge.pose=pose(x,y,-.2);target=pose(-.1,-.2)
            bridge.staged=StagedNavigation(target,0)
            bridge.ready=bridge.planner=True;bridge.Twist=lambda:(0,0,0)
            bridge.enable_pub=SimpleNamespace(publish=lambda value:published.append(('enable',value)))
            bridge.vel_pub=SimpleNamespace(publish=lambda value:published.append(('velocity',value)))
            bridge.action=SimpleNamespace(cancel_all_goals=lambda:cancelled.append(True))
            bridge.navigation_ready=lambda:True;bridge.stamped_pose=lambda value:value
            bridge.path_points=lambda *args,**kw:[[x,y],[-.1,-.2]]
            bridge.ros=SimpleNamespace(wait_for_service=lambda *args,**kw:None,
                ServiceProxy=lambda *args:lambda *params:SimpleNamespace(plan=None))
            with patch.dict('sys.modules',{'nav_msgs.srv':SimpleNamespace(GetPlan=object)}):
                bridge.prepare_staged_goal(1)
            self.assertFalse(c.enabled);self.assertFalse(c.active_goal)
            self.assertIsNone(bridge.staged);self.assertTrue(cancelled)
            self.assertIn('原地转向空间不足',bridge.nav_text)
            self.assertEqual(published,[('enable',False),('velocity',(0,0,0))])

    def test_all_turn_phases_reject_recorded_unsafe_space_but_aligned_pose_can_settle(self):
        from geometry import ZoneRules,zone_input
        r=ZoneRules([zone_input(dict(name='现场禁行区',vertices=[[-.381713,.929933],[1.135335,.929933],[1.135335,2.638014],[-.381713,2.638014]]))])
        bridge=Bridge.__new__(Bridge)
        bridge.app=SimpleNamespace(workspace=SimpleNamespace(rules=r))
        for x,y in ((.658194,.50),(.681094,.516625)):
            bridge.pose=pose(x,y,-.2)
            for phase in ('align','final_align'):
                bridge.staged=SimpleNamespace(phase=phase,rotation_yaw=-2.2)
                with self.assertRaisesRegex(Rejected,'原地转向空间不足'):bridge.check_rotation_space()
            bridge.staged=SimpleNamespace(phase='align',rotation_yaw=-.2)
            bridge.check_rotation_space()
        bridge.pose=pose(.314,.309,-.2)
        bridge.staged=SimpleNamespace(phase='final_align',rotation_yaw=0)
        bridge.check_rotation_space()

    def test_recorded_leg_sway_does_not_trigger_single_sample_abort(self):
        fixture=json.loads((Path(__file__).parent/'fixtures/rotation_sway.json').read_text())
        initial=fixture['initial'];h=fixture['heading'];target=fixture['target']
        nav=StagedNavigation(target,0)
        nav.configure([[initial['x'],initial['y']],[initial['x']+.35*math.cos(h),initial['y']+.35*math.sin(h)],[target['x'],target['y']]],initial,0)
        nav.take_dispatch();peak=0;reanchors=0
        for sample in fixture['samples']:
            p=sample['pose'];peak=max(peak,math.hypot(p['x']-initial['x'],p['y']-initial['y']))
            command=nav.step(p,sample['command'],sample['fresh'],sample['t'])
            self.assertEqual(command[:2],(0.,0.))
            if nav.take_dispatch():reanchors+=1
        self.assertGreater(peak,.12)
        self.assertEqual(reanchors,0)
        self.assertEqual(nav.rotation_origin,initial)
        self.assertEqual(nav.phase,'align')

    def test_arrival_radius_default_and_validation(self):
        self.assertEqual(arrival_radius(),.2)
        self.assertEqual(arrival_radius('0.30'),.3)
        for bad in (0,-.2,.149,.501,True,'',float('nan'),float('inf')):
            with self.assertRaises(Rejected):arrival_radius(bad)

    def test_goal_inside_custom_radius_never_starts_translation(self):
        goal=dict(pose(.25,0,math.pi/2),arrival_radius=.3)
        nav=StagedNavigation(goal,0);nav.configure([[0,0],[.25,0]],pose(),0)
        self.assertEqual(nav.phase,'final_align')
        self.assertEqual(nav.step(pose(),(0,0,.2),True,.1),(0.,0.,.2))
        self.assertEqual(nav.snapshot()['position_tolerance'],.3)

    def test_custom_radius_stops_before_exact_point_and_survives_final_rotation(self):
        nav=self.walk();nav.position_tolerance=.3;nav.walk_stop_radius=.165
        p=pose(1.85,0)
        self.assertEqual(nav.step(p,(.15,0,0),True,1.2),(0.,0.,0.))
        self.assertEqual(nav.phase,'settle_final_align')
        nav.step(p,(0,0,0),False,1.7);nav.take_dispatch()
        nav.step(pose(1.85,0,math.pi/2),(0,0,0),True,1.8)
        nav.step(pose(1.85,0,math.pi/2),(0,0,0),True,2.3)
        self.assertEqual(nav.phase,'done')

    def test_final_rotation_must_stay_within_custom_arrival_range(self):
        nav=StagedNavigation(dict(pose(0,0,1),arrival_radius=.3),0)
        nav.configure([[.29,0],[0,0]],pose(.29,0),0)
        nav.step(pose(.34,0), (0,0,.2), True, .1)
        nav.step(pose(.34,0), (0,0,.2), True, .35)
        with self.assertRaises(Rejected):nav.step(pose(.34,0), (0,0,.2), True, .61)

    def test_radius_is_captured_for_each_goal(self):
        target=dict(pose(2),arrival_radius=.25)
        nav=StagedNavigation(target,0);target['arrival_radius']=.5
        self.assertEqual(nav.position_tolerance,.25)

    def test_waypoint_go_forwards_same_arrival_radius(self):
        from workspace import Workspace
        called=[];ws=Workspace.__new__(Workspace)
        ws.lock=threading.RLock();ws.job=None
        ws.library=SimpleNamespace(state=dict(selected='a'*32))
        ws.app=SimpleNamespace(bridge=SimpleNamespace(goal=lambda *args:called.append(args)))
        ws.matches=lambda:True
        ws.selected=lambda:dict(annotations=dict(points=[dict(id='p',x=1,y=2,yaw=.3)]))
        ws.route('/api/waypoint/go',dict(id='p',owner='browser-test',arrival_radius=.35))
        self.assertEqual(called,[('browser-test',(1.,2.,.3),.35)])

    def test_get_plan_accepts_per_pose_map_headers_but_rejects_mixed_frames(self):
        p=SimpleNamespace(header=SimpleNamespace(frame_id='map'),pose=SimpleNamespace(position=SimpleNamespace(x=1,y=2)))
        path=SimpleNamespace(header=SimpleNamespace(frame_id=''),poses=[p])
        bridge=Bridge.__new__(Bridge)
        self.assertEqual(bridge.path_points(path),[])
        self.assertEqual(bridge.path_points(path,allow_pose_headers=True),[[1,2]])
        p.header.frame_id='odom'
        self.assertEqual(bridge.path_points(path,allow_pose_headers=True),[])

    def test_long_route_sampling_preserves_exact_goal_endpoint(self):
        points=[SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=i*.05,y=0))) for i in range(5013)]
        path=SimpleNamespace(header=SimpleNamespace(frame_id='map'),poses=points)
        result=Bridge.__new__(Bridge).path_points(path)
        self.assertEqual(result[-1],[5012*.05,0])

    def make(self,start=None,target=None,route=None):
        nav=StagedNavigation(target or pose(2,0,math.pi/2),0)
        nav.configure(route or [[0,0],[1,0],[2,0]],start or pose(yaw=math.pi/2),0)
        nav.take_dispatch()
        return nav

    def walk(self):
        nav=self.make(start=pose())
        nav.step(pose(),(0,0,0),True,.1)
        nav.step(pose(),(0,0,0),True,.6)
        self.assertEqual(nav.phase,'settle_walk')
        self.assertTrue(nav.take_cancel())
        nav.step(pose(),(0,0,0),False,1.1)
        self.assertEqual(nav.phase,'walk')
        nav.take_dispatch()
        return nav

    def test_start_turn_blocks_linear_and_keeps_native_direction(self):
        nav=self.make()
        self.assertEqual(nav.step(pose(yaw=math.pi/2),(.005,0,-.2),True,.1),(0.,0.,-.2))
        self.assertEqual(nav.phase,'align')

    def test_rotation_rejects_native_arc_requiring_translation(self):
        nav=self.make()
        self.assertEqual(nav.step(pose(yaw=math.pi/2),(.15,.1,-.2),True,.1),(0.,0.,0.))

    def test_turn_never_synthesizes_motion_from_zero_stale_or_opposite_command(self):
        nav=self.make()
        for cmd,fresh in [((.1,0,0),True),((.1,0,-.2),False),((.1,0,.2),True)]:
            self.assertEqual(nav.step(pose(yaw=math.pi/2),cmd,fresh,.2),(0.,0.,0.))

    def test_alignment_requires_stability_and_a_stop_between_actions(self):
        nav=self.walk()
        self.assertEqual(nav.step(pose(),(.1,.1,.05),True,1.2),(.1,0.,.05))

    def test_initial_direction_follows_route_around_obstacle_not_target_bearing(self):
        nav=self.make(route=[[0,0],[0,1],[2,1],[2,0]])
        self.assertAlmostEqual(nav.rotation_yaw,math.pi/2)
        self.assertAlmostEqual(nav.approach_yaw,-math.pi/2)

    def test_forward_phase_does_not_use_final_heading(self):
        nav=self.walk()
        self.assertAlmostEqual(nav.approach_yaw,0)
        self.assertAlmostEqual(nav.target['yaw'],math.pi/2)

    def test_reverse_and_sideways_are_filtered(self):
        nav=self.walk()
        self.assertEqual(nav.step(pose(),(-.1,.1,.1),True,1.2),(0.,0.,0.))
        self.assertEqual(nav.step(pose(),(1,1,2),True,1.3),(.30,0.,.50))

    def test_reverse_command_never_becomes_a_turn_to_the_rear(self):
        nav=self.walk();backward=[[0,0],[-.1,0],[-.15,.02],[2,0]]
        for t in (1.3,1.5,1.7,1.9,2.2):
            self.assertEqual(nav.step(pose(),(-.02,0,-.14),True,t,local_path=backward),(0.,0.,0.))
            self.assertEqual(nav.phase,'walk');self.assertFalse(nav.take_cancel())
            self.assertEqual(nav.decision['reason'],'reverse_command_blocked')
        self.assertEqual(nav.realign_count,0)

    def test_recorded_dec15_reverse_path_is_not_a_104_degree_forward_turn(self):
        p=pose(.640379,.583585,.652782)
        local=[[.641,.586],[.617,.565],[.597,.549],[.583,.539],
               [.587,.537],[.614,.544],[.661,.556],[1.04,.66]]
        nav=self.make(start=p,target=pose(1.04,.66),route=[[p['x'],p['y']],[1.04,.66]])
        nav._begin('walk',p,0);nav.take_dispatch()
        self.assertGreater(abs(angle(path_heading(local,p,.15,tangent=True)-p['yaw'])),math.radians(60))
        self.assertLess(abs(angle(path_heading(nav.route,p)-p['yaw'])),math.radians(30))
        self.assertEqual(nav.step(p,(-.02,0,-.1428),True,.1,local_path=local),(0.,0.,0.))
        self.assertEqual(nav.phase,'walk');self.assertFalse(nav.take_cancel())
        self.assertEqual(nav.realign_count,0)

    def test_reverse_path_with_previous_forward_command_waits_without_turning(self):
        nav=self.walk();backward=[[0,0],[-.04,0],[-.08,-.02],[2,0]]
        self.assertEqual(nav.step(pose(),(.1,0,.1),True,1.3,local_path=backward),(0.,0.,0.))
        self.assertEqual(nav.phase,'walk');self.assertFalse(nav.take_cancel())
        self.assertEqual(nav.decision['reason'],'reverse_path_blocked')
        self.assertEqual(nav.step(pose(),(.1,0,.1),True,1.5,local_path=[[0,0],[1,0],[2,0]]),(.1,0.,.1))
        self.assertEqual(nav.realign_count,0)

    def test_blocked_native_zero_does_not_trigger_turn_from_an_old_path(self):
        nav=self.walk()
        self.assertEqual(nav.step(pose(),(0,0,0),True,1.3,local_path=[[0,0],[0,1]]),(0.,0.,0.))
        self.assertEqual(nav.phase,'walk');self.assertFalse(nav.take_cancel())
        self.assertEqual(nav.decision['reason'],'planner_zero')

    def test_sustained_deviation_allows_native_correction_then_stops_before_turn(self):
        nav=self.walk()
        p=pose(.3,0,math.radians(35));command=(.1,0,-.2)
        for t in (1.3,1.5,1.7,1.9):
            self.assertEqual(nav.step(p,command,True,t),command)
            self.assertEqual(nav.phase,'walk');self.assertFalse(nav.take_cancel())
        self.assertEqual(nav.step(p,command,True,2.11),(0.,0.,0.))
        self.assertEqual(nav.phase,'settle_align')
        self.assertEqual(nav.decision['reason'],'heading_sustained')
        self.assertTrue(nav.take_cancel())
        nav.step(p,command,False,2.6)
        self.assertEqual(nav.phase,'align')
        self.assertIsNone(nav.take_dispatch());self.assertEqual(nav.rotation_origin,dict(p))

    def test_arrival_stops_before_final_rotation_and_preserves_requested_heading(self):
        nav=self.walk();p=pose(1.9,0)
        self.assertEqual(nav.step(p,(.1,0,.1),True,1.3),(0.,0.,0.))
        self.assertEqual(nav.phase,'settle_final_align')
        nav.step(p,(.1,0,.1),False,1.8)
        goal=nav.take_dispatch()
        self.assertEqual(nav.phase,'final_align')
        self.assertIsNone(goal);self.assertAlmostEqual(nav.rotation_yaw,math.pi/2)
        self.assertEqual(nav.step(p,(.001,0,.2),True,1.9),(0.,0.,.2))
        nav.step(pose(1.9,0,math.pi/2),(0,0,0),True,2)
        nav.step(pose(1.9,0,math.pi/2),(0,0,0),True,2.5)
        self.assertEqual(nav.phase,'done')
        self.assertTrue(nav.take_cancel())

    def test_close_target_only_rotates_without_translation(self):
        nav=self.make(target=pose(.03,0,math.pi/2),start=pose(),route=[[0,0],[.03,0]])
        self.assertEqual(nav.phase,'final_align')
        self.assertEqual(nav.step(pose(),(0,0,.2),True,.2),(0.,0.,.2))

    def test_same_location_degenerate_plan_can_set_final_heading(self):
        nav=self.make(target=pose(0,0,math.pi),start=pose(),route=[[0,0],[0,0]])
        self.assertEqual(nav.phase,'final_align')

    def test_sustained_displacement_no_longer_aborts_initial_rotation(self):
        nav=self.make()
        self.assertEqual(nav.step(pose(.2,0,math.pi/2),(0,0,-.2),True,1),(0.,0.,-.2))
        nav.take_dispatch()
        self.assertEqual(nav.step(pose(.2,0,math.pi/2),(0,0,-.2),True,1.51),(0.,0.,-.2))
        self.assertEqual(nav.phase,'align')

    def test_sensor_displacement_does_not_reanchor_or_interrupt_rotation(self):
        nav=self.make();origin=dict(nav.rotation_origin)
        self.assertEqual(nav.step(pose(.13,0,math.pi/2),(0,0,-.2),True,1),(0.,0.,-.2))
        self.assertIsNone(nav.take_dispatch())
        self.assertEqual(nav.step(pose(.13,0,math.pi/2),(0,0,-.2),True,1.2),(0.,0.,-.2))
        self.assertEqual(nav.rotation_origin,origin)
        self.assertEqual(nav.phase_at,0)

    def test_previous_hard_displacement_limit_is_removed(self):
        nav=self.make()
        self.assertEqual(nav.step(pose(.26,0,math.pi/2),(0,0,-.2),True,.1),(0.,0.,-.2))
        self.assertIsNone(nav.snapshot()['rotation_displacement_limit'])

    def test_body_displacement_does_not_extend_rotation_timeout(self):
        nav=self.make()
        nav.step(pose(.06,0,math.pi/2),(0,0,-.2),True,1);nav.take_dispatch()
        nav.step(pose(.11,0,math.pi/2),(0,0,-.2),True,2);nav.take_dispatch()
        nav.step(pose(.26,0,math.pi/2),(0,0,-.2),True,3);nav.take_dispatch()
        with self.assertRaises(Rejected):nav.step(pose(.1,0,math.pi/2),(0,0,-.2),True,31)

    def test_single_heading_spike_keeps_native_correction_without_preempting_walk(self):
        nav=self.walk()
        self.assertEqual(nav.step(pose(yaw=math.radians(35)),(.1,0,-.2),True,1.3),(.1,0.,-.2))
        self.assertEqual(nav.step(pose(),(.1,0,0),True,1.5),(.1,0.,0.))
        self.assertEqual(nav.phase,'walk');self.assertFalse(nav.take_cancel())
        self.assertIsNone(nav.heading_since)

    def test_hysteresis_confirms_persistent_deviation_despite_threshold_jitter(self):
        nav=self.walk()
        for t,yaw in ((1.3,31),(1.5,29),(1.7,32),(1.9,28)):
            self.assertEqual(nav.step(pose(yaw=math.radians(yaw)),(.1,0,-.1),True,t),(.1,0.,-.1))
        self.assertEqual(nav.step(pose(yaw=math.radians(29)),(.1,0,-.1),True,2.11),(0.,0.,0.))
        self.assertEqual(nav.phase,'settle_align')

    def test_recovery_below_release_angle_cancels_confirmation(self):
        nav=self.walk()
        for t,yaw in ((1.3,35),(1.5,25),(1.7,19),(1.9,35),(2.11,35)):
            self.assertEqual(nav.step(pose(yaw=math.radians(yaw)),(.1,0,-.1),True,t),(.1,0.,-.1))
        self.assertEqual(nav.phase,'walk');self.assertAlmostEqual(nav.heading_since,1.9)

    def test_error_sign_change_restarts_confirmation(self):
        nav=self.walk()
        for t,yaw in ((1.3,35),(1.5,35),(1.7,-35),(1.9,-35),(2.11,-35)):
            nav.step(pose(yaw=math.radians(yaw)),(.1,0,0),True,t)
            self.assertEqual(nav.phase,'walk')
        self.assertAlmostEqual(nav.heading_since,1.7)

    def test_native_correction_recovers_without_a_stop_or_action_restart(self):
        nav=self.walk()
        for t,yaw in ((1.3,35),(1.5,32),(1.7,28),(1.9,24),(2.0,18)):
            self.assertEqual(nav.step(pose(yaw=math.radians(yaw)),(.1,0,-.2),True,t),(.1,0.,-.2))
            self.assertEqual(nav.phase,'walk');self.assertFalse(nav.take_cancel())
            self.assertIsNone(nav.take_dispatch())
        self.assertIsNone(nav.heading_since);self.assertEqual(nav.realign_count,0)

    def test_missing_ticks_and_stale_commands_do_not_count_as_confirmation(self):
        for stale in (False,True):
            nav=self.walk();p=pose(yaw=math.radians(35))
            nav.step(p,(.1,0,-.1),True,1.3)
            if stale:
                self.assertEqual(nav.step(p,(.1,0,-.1),False,1.5),(0.,0.,0.))
                self.assertEqual(nav.decision['reason'],'stale_command')
            self.assertEqual(nav.step(p,(.1,0,-.1),True,2.2),(.1,0.,-.1))
            self.assertEqual(nav.phase,'walk');self.assertEqual(nav.heading_since,2.2)

    def test_local_trajectory_controls_walking_reference_and_realign_target(self):
        nav=self.walk();local=[[0,0],[1,1],[2,0]]
        for t in (1.3,1.5,1.7,1.9):
            nav.step(pose(),(.1,0,.2),True,t,local_path=local)
            self.assertEqual(nav.phase,'walk')
        nav.step(pose(),(.1,0,.2),True,2.11,local_path=local)
        self.assertEqual(nav.phase,'settle_align')
        self.assertAlmostEqual(nav.decision['heading_error'],math.pi/4)
        nav.step(pose(),(0,0,0),False,2.6)
        self.assertEqual(nav.phase,'align')
        self.assertAlmostEqual(nav.rotation_yaw,math.pi/4)
        self.assertEqual(nav.realign_count,1)

    def test_walking_reference_does_not_turn_cross_track_sway_into_heading_error(self):
        p=pose(.2,.13,0);route=[[0,0],[2,0]]
        self.assertGreater(abs(path_heading(route,p,.15)),math.radians(30))
        self.assertAlmostEqual(path_heading(route,p,.15,tangent=True),0)
        nav=self.walk()
        for t in (1.3,1.5,1.7,1.9,2.11):
            self.assertEqual(nav.step(p,(.1,0,-.1),True,t,local_path=route),(.1,0.,-.1))
            self.assertEqual(nav.phase,'walk');self.assertIsNone(nav.heading_since)

    def test_upcoming_local_bend_is_not_current_heading_deviation(self):
        nav=self.walk();local=[[0,0],[.2,0],[.2,.8]]
        self.assertGreater(path_heading(local,pose()),math.radians(30))
        self.assertEqual(nav.step(pose(),(.1,0,.1),True,1.3,local_path=local),(.1,0.,.1))
        self.assertAlmostEqual(nav.decision['local_error'],0)

    def test_invalid_or_absent_local_path_uses_global_direction(self):
        for local in (None,[],[[0,0]],[[0,0],[0,0]],[[0,0],[float('nan'),0]]):
            nav=self.walk()
            self.assertEqual(nav.step(pose(),(.1,0,0),True,1.3,local_path=local),(.1,0.,0.))
            self.assertEqual(nav.decision['reference_source'],'global_plan')

    def test_large_local_turn_stops_immediately_even_when_global_route_is_straight(self):
        nav=self.walk()
        self.assertEqual(nav.step(pose(),(.1,0,.2),True,1.3,local_path=[[0,0],[0,1]]),(0.,0.,0.))
        self.assertEqual(nav.phase,'settle_align');self.assertTrue(nav.take_cancel())
        self.assertEqual(nav.decision['reason'],'heading_large')
        nav.step(pose(),(0,0,0),False,1.8)
        self.assertEqual(nav.phase,'align');self.assertAlmostEqual(nav.rotation_yaw,math.pi/2)

    def test_recorded_walking_segments_keep_forward_planner_corrections(self):
        from tools.replay_walk_gate import replay_fixture
        fixture=json.loads((Path(__file__).parent/'fixtures/walking_realign.json').read_text())
        report=replay_fixture(fixture)
        self.assertEqual(report['observed_realignments'],3)
        self.assertEqual(report['replayed_realignments'],0)
        self.assertGreater(report['observed_zero_with_forward_command'],0)
        self.assertEqual(report['replayed_zero_with_forward_command'],0)
        self.assertGreater(report['reasons'].get('reverse_command_blocked',0),0)

    def test_local_trajectory_requires_active_action_and_fresh_receive_time(self):
        bridge=Bridge.__new__(Bridge);bridge.gate=threading.RLock()
        bridge.local_path=[[0,0],[1,0]];bridge.local_path_at=10.
        bridge.staged=SimpleNamespace(phase='walk');bridge.native_action_active=True
        self.assertEqual(bridge.walking_local_path(10.1)[0],bridge.local_path)
        for t in (9.9,10.36):self.assertIsNone(bridge.walking_local_path(t)[0])
        bridge.native_action_active=False
        self.assertIsNone(bridge.walking_local_path(10.1)[0])
        bridge.native_action_active=True;bridge.staged.phase='align'
        self.assertIsNone(bridge.walking_local_path(10.1)[0])

    def test_old_local_message_cannot_refresh_walking_reference(self):
        bridge=Bridge.__new__(Bridge);bridge.gate=threading.RLock()
        bridge.staged=SimpleNamespace(phase='walk');bridge.native_action_active=True
        bridge.local_path_not_before=9.
        bridge.path_points=lambda msg:[[0,0],[1,0]]
        for age,stamp,accepted in ((.1,10.,True),(.4,10.,False),(-.1,10.,False),(.1,8.,False)):
            bridge.local_path_at=None;bridge.local_path=[]
            class Stamp:
                def __sub__(self,other):return SimpleNamespace(to_sec=lambda:age)
            bridge.ros=SimpleNamespace(Time=SimpleNamespace(now=lambda:Stamp()))
            msg=SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(to_sec=lambda:stamp)))
            with patch('ros_bridge.time.monotonic',return_value=20.):bridge.on_local_path(msg)
            self.assertEqual(bridge.local_path_at is not None,accepted)
            if accepted:self.assertAlmostEqual(bridge.local_path_at,19.9)

    def test_delayed_local_path_expires_by_message_time_not_receive_time(self):
        bridge=Bridge.__new__(Bridge);bridge.gate=threading.RLock()
        bridge.staged=SimpleNamespace(phase='walk');bridge.native_action_active=True
        bridge.local_path_at=19.7;bridge.local_path=[[0,0],[1,0]]
        self.assertIsNotNone(bridge.walking_local_path(20.01)[0])
        self.assertIsNone(bridge.walking_local_path(20.06)[0])

    def test_zero_reverse_and_stale_commands_remain_distinct_in_diagnostics(self):
        for command,fresh,reason in (((0,0,0),True,'planner_zero'),
                                     ((-.02,0,.2),True,'reverse_command_blocked'),
                                     ((.1,0,.2),False,'stale_command')):
            nav=self.walk()
            self.assertEqual(nav.step(pose(),command,fresh,1.3),(0.,0.,0.))
            self.assertEqual(nav.snapshot()['decision']['reason'],reason)
            self.assertEqual(nav.snapshot()['decision']['stage_output'],[0.,0.,0.])

    def test_turn_timeout_never_falls_back_to_forward(self):
        nav=self.make()
        with self.assertRaises(Rejected):nav.step(pose(yaw=math.pi/2),(.1,0,-.2),True,31)

    def test_stale_walk_command_outputs_zero(self):
        nav=self.walk()
        self.assertEqual(nav.step(pose(),(.1,0,.2),False,1.2),(0.,0.,0.))

    def test_stale_route_cannot_drive(self):
        nav=self.walk()
        self.assertEqual(nav.step(pose(),(.1,0,.2),True,6),(0.,0.,0.))
        with self.assertRaises(Rejected):nav.step(pose(),(.1,0,.2),True,11)

    def test_rotation_plan_does_not_replace_walk_route(self):
        nav=self.make()
        self.assertFalse(nav.update_route([[0,0],[0,0]],1))
        self.assertEqual(nav.route,[[0,0],[1,0],[2,0]])
        nav=self.walk()
        self.assertFalse(nav.update_route([[0,0],[.01,0]],2))

    def test_planner_failure_and_premature_success_do_not_complete_goal(self):
        nav=self.walk()
        with self.assertRaises(Rejected):nav.planner_finished(4,pose(),2)
        with self.assertRaises(Rejected):nav.planner_finished(3,pose(),2)
        nav.planner_finished(3,pose(1.9),2)
        self.assertEqual(nav.phase,'settle_final_align')

    def test_plan_failure_and_timeout_do_not_enable_motion(self):
        nav=StagedNavigation(pose(2),0)
        with self.assertRaises(Rejected):nav.configure([],pose(),0)
        with self.assertRaises(Rejected):nav.configure([[0,0],[1,0]],pose(),0)
        with self.assertRaises(Rejected):nav.step(pose(),(0,0,0),False,9)

    def test_replan_changes_direction_without_backward_projection(self):
        nav=self.walk()
        self.assertTrue(nav.update_route([[0,0],[0,1],[2,0]],2))
        self.assertEqual(nav.step(pose(),(.1,0,.1),True,2.1),(0.,0.,0.))
        self.assertEqual(nav.phase,'settle_align')
        self.assertTrue(nav.take_cancel())
        self.assertEqual(nav.decision['reason'],'heading_large')
        self.assertEqual(nav.step(pose(),(.1,0,.1),False,2.6),(0.,0.,0.))
        self.assertEqual(nav.phase,'align');self.assertAlmostEqual(nav.rotation_yaw,math.pi/2)

    def test_wraparound_uses_short_rotation_and_nearest_segment(self):
        self.assertAlmostEqual(angle(math.radians(-358)),math.radians(2))
        self.assertAlmostEqual(path_heading([[0,0],[1,0],[2,0]],pose(1.5,.02)),math.atan2(-.02,.35))


if __name__=='__main__':unittest.main()
