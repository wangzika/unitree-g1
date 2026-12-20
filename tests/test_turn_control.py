import math
import unittest
from types import SimpleNamespace

from control import Rejected
from ros_bridge import Bridge
from staged_navigation import StagedNavigation
from turn_control import TurnCollisionMap,ContinuousTurn


def grid():
    return dict(frame='map',width=40,height=40,resolution=.05,
                origin=dict(x=-1,y=-1,yaw=0)),[0]*1600


class TurnTests(unittest.TestCase):
    def test_native_lethal_cell_blocks_circle_but_inflation_is_not_double_counted(self):
        m,cells=grid();cm=TurnCollisionMap();cells[20*40+25]=99
        cm.replace(m,cells,10);cm.require_clear(dict(x=0,y=0),10.1)
        cells[20*40+25]=100;cm.replace(m,cells,10)
        with self.assertRaisesRegex(Rejected,'足迹触及'):cm.require_clear(dict(x=0,y=0),10.1)

    def test_missing_stale_unknown_outside_and_wrong_frame_fail_closed(self):
        cm=TurnCollisionMap()
        with self.assertRaises(Rejected):cm.require_clear(dict(x=0,y=0),10)
        m,cells=grid();cm.replace(m,cells,10)
        with self.assertRaises(Rejected):cm.require_clear(dict(x=0,y=0),10.61)
        with self.assertRaises(Rejected):cm.require_clear(dict(x=.9,y=0),10.1)
        cells[20*40+20]=-1;cm.replace(m,cells,10)
        with self.assertRaises(Rejected):cm.require_clear(dict(x=0,y=0),10.1)
        m['frame']='odom';cm.replace(m,cells,11)
        self.assertFalse(cm.fresh(11.1))

    def test_turn_slew_speed_reduction_and_stop_at_alignment(self):
        c=ContinuousTurn();c.reset(10);speeds=[c.command(1,10+i*.1) for i in range(16)]
        self.assertEqual(speeds[0],0)
        self.assertTrue(all(0<b<=.5 for b in speeds[1:]))
        self.assertTrue(all(abs(b-a)<=.055001 for a,b in zip(speeds,speeds[1:])))
        self.assertAlmostEqual(speeds[-1],.5)
        for i in range(16,23):speed=c.command(.15,10+i*.1)
        self.assertAlmostEqual(speed,.21)
        self.assertEqual(c.command(.09,12.3),0)
        self.assertLess(c.command(-1,12.4),0)

    def test_body_sway_and_pulsing_teb_commands_do_not_interrupt_turn(self):
        b=Bridge.__new__(Bridge);b.goal_generation=1;b.turn_key=None
        clock=[10.]
        b.turn_map=TurnCollisionMap(clock=lambda:clock[0]);b.turn_controller=ContinuousTurn()
        b.app=SimpleNamespace(workspace=None)
        b.pose=dict(x=0,y=0,yaw=1)
        b.staged=StagedNavigation(dict(x=1,y=0,yaw=0),10)
        b.staged.configure([[0,0],[1,0]],b.pose,10)
        m,cells=grid();outputs=[]
        for i in range(40):
            now=10+i*.1
            clock[0]=now
            # Native TEB alternates between an XY arc, zero and stale data.
            b.cmd=(.15,0,.2) if i%2 else (0,0,0);b.cmd_at=0
            b.pose=dict(x=.15*math.sin(i),y=.12*math.cos(i),yaw=1)
            b.turn_map.replace(m,cells,now)
            cmd,fresh=b.staged_command(now)
            outputs.append(b.staged.step(b.pose,cmd,fresh,now)[2])
            self.assertIsNone(b.staged.take_dispatch())
        self.assertTrue(all(w<0 for w in outputs[1:]))
        self.assertTrue(all(abs(w)<=.5 for w in outputs))
        # Collision has priority even when the controller would keep turning.
        clock[0]=14;cells[20*40+20]=100;b.turn_map.replace(m,cells,14)
        with self.assertRaises(Rejected):b.staged_command(14)
        b.turn_map.replace(m,[0]*1600,14)
        clock[0]=14.7
        with self.assertRaises(Rejected):b.staged_command(14.7)

    def test_map_received_after_tick_start_does_not_false_stop_rotation(self):
        clock=[10.010]
        b=Bridge.__new__(Bridge);b.goal_generation=1;b.turn_key=None
        b.turn_map=TurnCollisionMap(clock=lambda:clock[0]);b.turn_controller=ContinuousTurn()
        b.app=SimpleNamespace(workspace=None);b.pose=dict(x=0,y=0,yaw=1)
        b.staged=StagedNavigation(dict(x=1,y=0,yaw=0),10)
        b.staged.configure([[0,0],[1,0]],b.pose,10)
        m,cells=grid();b.turn_map.replace(m,cells,10.005)
        # The control tick's timestamp predates the subscriber callback by 5ms.
        command,fresh=b.staged_command(10.000)
        self.assertTrue(fresh)
        self.assertTrue(b.turn_map.fresh())
        self.assertAlmostEqual(b.turn_map.snapshot()['age'],.005)
        # A truly old map must still stop, even if a caller has an old tick time.
        clock[0]=10.606
        with self.assertRaises(Rejected):b.staged_command(10.000)

    def test_diagnostics_sample_clock_after_acquiring_map_lock(self):
        import threading
        called=[];started=threading.Event();result=[]
        cm=TurnCollisionMap(clock=lambda:(called.append(True) or 10.010))
        m,cells=grid();cm.replace(m,cells,10)
        def snapshot():
            started.set();result.append(cm.snapshot())
        with cm.lock:
            thread=threading.Thread(target=snapshot);thread.start();started.wait(timeout=1)
            self.assertFalse(called)
            cm.replace(m,cells,10.005)
        thread.join(timeout=1);self.assertFalse(thread.is_alive())
        self.assertTrue(result[0]['fresh']);self.assertAlmostEqual(result[0]['age'],.005)


if __name__=='__main__':unittest.main()
