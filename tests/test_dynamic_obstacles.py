"""Dynamic perception regressions; full frames, no ROS dependencies."""
import math
import time
import unittest
from dynamic_obstacles import DynamicObstacleTracker, GHOST_TTL
from map_utils import filter_live_obstacles


def grid():
    return dict(frame='map',width=100,height=100,resolution=.05,origin=dict(x=-2.5,y=-2.5,yaw=0)),[0]*10000


def actor(x,y=0):
    return [(x+i*.05,y+j*.05,.1) for i in range(4) for j in range(4)]


class TrackerTests(unittest.TestCase):
    def test_capture_all_before_display_sampling(self):
        points=actor(1)*300;full=[]
        meta,data=filter_live_obstacles(points,(((1,0,0),(0,1,0),(0,0,1)),(0,0,0)),full_points=full)
        self.assertEqual(len(full),4800);self.assertEqual(meta['count'],3000)
        self.assertEqual(len(data),36000)
        self.assertEqual(len(filter_live_obstacles([],(((1,0,0),(0,1,0),(0,0,1)),(0,0,0)))),2)

    def test_velocity_expiry_jitter_and_static_exclusion(self):
        m,c=grid();tracker=DynamicObstacleTracker()
        for k in range(9):tracker.update(actor(.5+k*.05),dict(x=0,y=0),k*.12,m,c)
        a=tracker.snapshot(.96)[0]
        self.assertTrue(a['moving']);self.assertAlmostEqual(a['vx'],.05/.12,delta=.04)
        self.assertAlmostEqual(a['vy'],0,delta=.02);self.assertLessEqual(a['speed'],2.2)
        self.assertEqual(tracker.snapshot(1.6),[])
        tracker=DynamicObstacleTracker()
        for k in range(10):tracker.update(actor(.5+(k%2)*.002),dict(x=0,y=0),k*.12,m,c)
        self.assertFalse(any(a['moving'] for a in tracker.snapshot(1.08)))
        for row in range(49,56):
            for col in range(59,66):c[row*100+col]=100
        tracker=DynamicObstacleTracker();tracker.update(actor(.5),dict(x=0,y=0),0,m,c)
        self.assertEqual(tracker.snapshot(0),[])

    def test_pruning_static_unknown_recent_sparse_stale_and_rotated(self):
        m,static=grid();cells=[0]*10000;tracker=DynamicObstacleTracker();robot=dict(x=0,y=0)
        indices=[50*100+60,50*100+70,50*100+80,60*100+60]
        for i in indices:cells[i]=100
        static[indices[1]+1]=65;static[indices[3]]=-1
        tracker.update([(1.525,.025,0)]*150,robot,1,m,static)
        out=tracker.prune_costmap(m,cells,m,static,robot,1.01)
        self.assertEqual([out[i] for i in indices],[0,100,100,100])
        self.assertEqual(cells[indices[0]],100)
        # Refresh a dense frame elsewhere after old hits have aged out.
        tracker.update([(-1.,0.,0.)]*150,robot,1.6,m,static)
        self.assertEqual(tracker.prune_costmap(m,cells,m,static,robot,1.61)[indices[2]],0)
        for now in (2.1,.9):self.assertEqual(tracker.prune_costmap(m,cells,m,static,robot,now),cells)
        tracker.update([(1,0,0)]*3,robot,2,m,static)
        self.assertEqual(tracker.prune_costmap(m,cells,m,static,robot,2.01),cells)
        tracker.prune_ghost_cells(3);self.assertEqual(tracker.hits,{})
        rotated=dict(m,origin=dict(x=2.5,y=-2.5,yaw=math.pi/2))
        tracker.update([(1.525,.025,0)]*150,robot,4,m,static)
        # Rotation of local cells must still protect the same map-frame hit.
        rc=[0]*10000;rc[19*100+50]=100
        self.assertEqual(tracker.prune_costmap(rotated,rc,m,static,robot,4.01)[19*100+50],100)

    def test_typical_update_latency(self):
        # CPU budget excludes time descheduled by concurrent HTTP test workers.
        m,c=grid();points=[(.5+i*.05,-.5+j*.05,.1) for i in range(20) for j in range(25)]*3;tracker=DynamicObstacleTracker();samples=[]
        for k in range(30):
            before=time.thread_time();tracker.update(points,dict(x=0,y=0),k*.12,m,c)
            samples.append(time.thread_time()-before)
        self.assertLess(sorted(samples)[len(samples)//2],.005)


class BridgePerceptionTests(unittest.TestCase):
    def test_costmap_callback_prunes_dense_but_never_sparse_frames(self):
        import threading
        from types import SimpleNamespace as NS
        from ros_bridge import Bridge
        from turn_control import TurnCollisionMap
        m,static=grid();b=Bridge.__new__(Bridge)
        b.app=NS(lock=threading.RLock(),map_meta=m,cells=static)
        b.pose=dict(x=0,y=0);b.dynamic_tracker=DynamicObstacleTracker();b.turn_map=TurnCollisionMap()
        class Stamp:
            def __rsub__(self,now):return NS(to_sec=lambda:.01)
        b.ros=NS(Time=NS(now=lambda:10))
        cells=[0]*10000;cells[50*100+65]=100
        msg=NS(header=NS(frame_id='map',stamp=Stamp()),data=cells,
            info=NS(width=100,height=100,resolution=.05,origin=NS(position=NS(x=-2.5,y=-2.5),orientation=NS(x=0,y=0,z=0,w=1))))
        for count,expected in ((150,0),(3,100)):
            b.dynamic_tracker.update([(-1,0,0)]*count,b.pose,time.monotonic(),m,static)
            b.on_turn_map(msg)
            self.assertEqual(b.turn_map.cells[50*100+65],expected)
            self.assertTrue(b.turn_map.fresh())
