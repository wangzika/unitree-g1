#!/usr/bin/env python3
"""Read-only live navigation recorder. Does not publish commands or call robot APIs."""
import argparse
import datetime
import json
import math
import os
from pathlib import Path
import threading
import time
import urllib.request


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--seconds',type=int,default=1800)
    args=parser.parse_args()
    import rospy
    import tf2_ros
    from geometry_msgs.msg import Twist,PolygonStamped
    from nav_msgs.msg import Odometry,Path as RosPath
    from std_msgs.msg import Bool,String
    from sensor_msgs.msg import LaserScan
    from move_base_msgs.msg import MoveBaseActionGoal,MoveBaseActionResult
    from actionlib_msgs.msg import GoalID
    from rosgraph_msgs.msg import Log
    root=Path(__file__).resolve().parent.parent/'runtime'/'diagnostics'
    root.mkdir(parents=True,exist_ok=True)
    path=root/('navigation-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S')+'.jsonl')
    out=path.open('a',buffering=1)
    lock=threading.RLock();last={};running=threading.Event();running.set()
    def clean(value):
        if isinstance(value,float) and not math.isfinite(value):return None
        if isinstance(value,dict):return {k:clean(v) for k,v in value.items()}
        if isinstance(value,(list,tuple)):return [clean(v) for v in value]
        return value
    def record(kind,data,interval=0):
        now=time.monotonic()
        with lock:
            if now-last.get(kind,-100)<interval:return
            last[kind]=now
            out.write(json.dumps(clean(dict(time=time.time(),mono=now,kind=kind,data=data)),ensure_ascii=False,allow_nan=False)+'\n')
    def vector(m):return [m.linear.x,m.linear.y,m.angular.z]
    def pose(m):
        p,q=m.position,m.orientation
        return dict(x=p.x,y=p.y,z=p.z,q=[q.x,q.y,q.z,q.w],yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
    rospy.init_node('hongtu_navigation_watch',anonymous=True,disable_signals=True)
    tf=tf2_ros.Buffer(cache_time=rospy.Duration(10));listener=tf2_ros.TransformListener(tf)
    subs=[]
    def sub(topic,kind,typ,fn,interval=0):
        subs.append(rospy.Subscriber(topic,typ,lambda m:record(kind,fn(m),interval),queue_size=30))
    sub('/cmd_vel','planner_cmd',Twist,vector,.08)
    sub('/hongtu_web/cmd_vel','gateway_cmd',Twist,vector,.08)
    sub('/hongtu_web/enable','gateway_enable',Bool,lambda m:m.data)
    sub('/hongtu_web/adapter_status','adapter',String,lambda m:json.loads(m.data),.4)
    sub('/slam_odom','slam_odom',Odometry,lambda m:dict(frame=m.header.frame_id,child=m.child_frame_id,stamp=m.header.stamp.to_sec(),pose=pose(m.pose.pose),velocity=vector(m.twist.twist)),.08)
    sub('/move_base/goal','action_goal',MoveBaseActionGoal,lambda m:dict(id=m.goal_id.id,frame=m.goal.target_pose.header.frame_id,pose=pose(m.goal.target_pose.pose)))
    sub('/move_base/result','action_result',MoveBaseActionResult,lambda m:dict(id=m.status.goal_id.id,status=m.status.status,text=m.status.text))
    sub('/move_base/cancel','action_cancel',GoalID,lambda m:dict(id=m.id))
    sub('/move_base/GlobalPlanner/plan','global_plan',RosPath,lambda m:dict(frame=m.header.frame_id,count=len(m.poses),points=[[p.pose.position.x,p.pose.position.y] for p in m.poses[::max(1,len(m.poses)//40)]]),.4)
    sub('/move_base/TebLocalPlannerROS/local_plan','local_plan',RosPath,lambda m:dict(frame=m.header.frame_id,count=len(m.poses),poses=[pose(p.pose) for p in m.poses[::max(1,len(m.poses)//20)]]),.2)
    sub('/move_base/local_costmap/footprint','footprint',PolygonStamped,lambda m:dict(frame=m.header.frame_id,points=[[p.x,p.y] for p in m.polygon.points]),.5)
    def scan(m):
        valid=[v for v in m.ranges if math.isfinite(v) and m.range_min<=v<=m.range_max]
        return dict(stamp=m.header.stamp.to_sec(),frame=m.header.frame_id,hits=len(valid),nearest=min(valid) if valid else None)
    sub('/scan','scan',LaserScan,scan,.5)
    def roslog(m):
        if m.level>=4 and any(x in m.name for x in ('move_base','hongtu_web','localizer')):record('roslog',dict(level=m.level,node=m.name,text=m.msg))
    subs.append(rospy.Subscriber('/rosout_agg',Log,roslog,queue_size=100))
    meta=dict(pid=os.getpid(),file=str(path),started=time.time(),seconds=args.seconds,read_only=True)
    (root/'watch.json').write_text(json.dumps(meta))
    record('start',meta)
    print(json.dumps(meta,ensure_ascii=False),flush=True)
    def poll():
        last_event=0;last_phase=None
        while running.is_set():
            try:
                with urllib.request.urlopen('http://127.0.0.1:8088/api/state',timeout=2) as response:s=json.load(response)
                state={k:s.get(k) for k in ('navigation','control','checks','pose','target','quality')}
                record('state',state)
                for event in reversed(s.get('events',[])):
                    if event['time']>last_event:record('event',event)
                if s.get('events'):last_event=max(last_event,s['events'][0]['time'])
                phase=json.dumps([s['navigation'],s['control'].get('active_goal'),s['control'].get('enabled')],ensure_ascii=False)
                if phase!=last_phase:
                    print(datetime.datetime.now().isoformat(timespec='seconds'),phase,flush=True);last_phase=phase
                temp=root/'watch-state.tmp';temp.write_text(json.dumps(clean(dict(time=time.time(),**state)),ensure_ascii=False));temp.replace(root/'watch-state.json')
            except Exception as e:record('poll_error',str(e))
            running.wait(.2) if not running.is_set() else time.sleep(.2)
    thread=threading.Thread(target=poll,daemon=True);thread.start()
    end=time.monotonic()+args.seconds
    try:
        while time.monotonic()<end and not rospy.is_shutdown():
            for frame in ('body','base_link'):
                try:
                    t=tf.lookup_transform('map',frame,rospy.Time(0),rospy.Duration(.01));p,q=t.transform.translation,t.transform.rotation
                    record('tf_'+frame,dict(stamp=t.header.stamp.to_sec(),x=p.x,y=p.y,z=p.z,q=[q.x,q.y,q.z,q.w],yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))),.04)
                except Exception:pass
            time.sleep(.05)
    finally:
        running.clear();thread.join(timeout=3);record('end',dict(reason='duration or shutdown'));rospy.signal_shutdown('Read-only recorder complete');out.close()


if __name__=='__main__':main()
