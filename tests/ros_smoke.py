#!/usr/bin/env python3
"""Isolated real ROS integration. No Unitree SDK or motor driver is imported.

Run under the sourced Noetic/HongTu environment. Owns only core on 11329 and
HTTP on 18089; never connects to the production ROS master on 11311.
"""
import json
import math
import os
from pathlib import Path as FilePath
import signal
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request

ROOT = FilePath(__file__).resolve().parent.parent
REAL_PLANNER = '--real-planner' in sys.argv
LEG_SWAY = '--sway' in sys.argv
WALKING_SWAY = '--walking-sway' in sys.argv
os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:11329'
os.environ['ROS_IP'] = '127.0.0.1'
os.environ.pop('ROS_HOSTNAME', None)
sys.path.insert(0, str(ROOT))
from ros_bridge import master_state


def wait_for(fn, text, timeout=15):
    until = time.monotonic() + timeout
    while time.monotonic() < until:
        try:
            result = fn()
            if result:
                return result
        except AssertionError:
            raise
        except Exception:
            pass
        time.sleep(.1)
    raise AssertionError('Timed out: ' + text)


def http(path='/api/state', body=None, headers=None):
    base = {'Content-Type':'application/json', 'X-Hongtu-Client':'web-v1'}
    if headers: base.update(headers)
    req = urllib.request.Request('http://127.0.0.1:18089' + path,
        data=json.dumps(body).encode() if body is not None else None, headers=base)
    try:
        with urllib.request.urlopen(req, timeout=4) as r:
            raw = r.read()
            return r.status, json.loads(raw) if r.headers.get_content_type() == 'application/json' else raw
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def main():
    children = []
    logfile = tempfile.TemporaryFile()
    data_dir=tempfile.TemporaryDirectory()
    try:
        try:
            master_state()
        except Exception:
            pass
        else:
            raise AssertionError('Test port 11329 is already in use; refusing to attach')
        core = subprocess.Popen(['/opt/ros/noetic/bin/roscore','-p','11329'], stdout=logfile, stderr=logfile, start_new_session=True)
        children.append(core)
        wait_for(master_state, 'isolated roscore')
        import rospy
        import actionlib
        import tf2_ros
        from geometry_msgs.msg import TransformStamped, Twist, PoseStamped
        from nav_msgs.msg import OccupancyGrid, Path, Odometry
        from nav_msgs.srv import GetPlan, GetPlanResponse
        from map_msgs.msg import OccupancyGridUpdate
        from sensor_msgs.msg import PointCloud2, LaserScan
        from std_msgs.msg import String
        from move_base_msgs.msg import MoveBaseAction, MoveBaseResult, MoveBaseActionGoal
        from fastlio.srv import SlamReLoc, SlamReLocResponse, SlamRelocCheck, SlamRelocCheckResponse
        rospy.init_node('hongtu_web_isolated_test', disable_signals=True)
        localized = [False]
        def relocate(req):
            localized[0] = True
            return SlamReLocResponse(1,'accepted by isolated fake SLAM')
        reloc_srv = rospy.Service('/slam_reloc', SlamReLoc, relocate)
        check_srv = rospy.Service('/slam_reloc_check', SlamRelocCheck, lambda req: SlamRelocCheckResponse(localized[0]))
        map_pub = rospy.Publisher('/map_2d', OccupancyGrid, queue_size=1, latch=True)
        update_pub = rospy.Publisher('/map_2d_updates', OccupancyGridUpdate, queue_size=1)
        lidar_pub = rospy.Publisher('/livox/lidar', PointCloud2, queue_size=1)
        adapter_pub = rospy.Publisher('/hongtu_web/adapter_status', String, queue_size=1)
        cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        path_pub = rospy.Publisher('/move_base/GlobalPlanner/plan', Path, queue_size=1)
        forwarded = []
        angular_output=[];native_goals=[]
        output_sub = rospy.Subscriber('/hongtu_web/cmd_vel', Twist, lambda m: forwarded.append((time.monotonic(),m.linear.x)), queue_size=10)
        angular_sub=rospy.Subscriber('/hongtu_web/cmd_vel',Twist,
            lambda m:angular_output.append((time.monotonic(),m.linear.x,m.linear.y,m.angular.z)),queue_size=30)
        goal_sub=rospy.Subscriber('/move_base/goal',MoveBaseActionGoal,lambda m:native_goals.append(m),queue_size=30)
        collision_pub=None if REAL_PLANNER else rospy.Publisher('/move_base/local_costmap/costmap',OccupancyGrid,queue_size=1,latch=True)
        broadcaster = tf2_ros.TransformBroadcaster()
        robot=[.5,.5,.6]
        latest=[0.,0.,0.]
        sway_start=[None]
        walk_start=[None]
        def output(msg):
            latest[:]=[time.monotonic(),msg.linear.x,msg.angular.z]
        physics_sub=rospy.Subscriber('/hongtu_web/cmd_vel',Twist,output,queue_size=10)
        def make_plan(req):
            path=Path();path.header.frame_id='map';path.header.stamp=rospy.Time.now()
            path.poses=[req.start,req.goal]
            return GetPlanResponse(path)
        if not REAL_PLANNER:plan_srv=rospy.Service('/move_base/make_plan',GetPlan,make_plan)
        def wrap(a):return math.atan2(math.sin(a),math.cos(a))
        def execute(goal):
            start = time.monotonic()
            while not rospy.is_shutdown() and time.monotonic()-start < 60:
                if action.is_preempt_requested():
                    action.set_preempted()
                    return
                g=goal.target_pose.pose;d=math.hypot(g.position.x-robot[0],g.position.y-robot[1])
                q=g.orientation;goal_yaw=math.atan2(2*q.w*q.z,1-2*q.z*q.z)
                desired=math.atan2(g.position.y-robot[1],g.position.x-robot[0]) if d>.12 else goal_yaw
                error=wrap(desired-robot[2])
                # Deliberately emits linear velocity during rotation: the bridge must suppress it.
                velocity = Twist();velocity.linear.x=.15 if d>.12 else .005;velocity.linear.y=.004
                velocity.angular.z=max(-.3,min(.3,2*error));cmd_pub.publish(velocity)
                path = Path();path.header.frame_id='map';path.header.stamp=rospy.Time.now()
                first=PoseStamped();first.pose.position.x,first.pose.position.y=robot[:2]
                path.poses=[first,goal.target_pose];path_pub.publish(path)
                if d<.1 and abs(wrap(goal_yaw-robot[2]))<.04:
                    action.set_succeeded(MoveBaseResult());return
                time.sleep(.05)
            action.set_succeeded(MoveBaseResult())
        if REAL_PLANNER:
            import rospkg,rosparam
            package=FilePath(rospkg.RosPack().get_path('xju_pnc'))
            merged={}
            def merge(target,source):
                for key,value in source.items():
                    if isinstance(value,dict) and isinstance(target.get(key),dict):merge(target[key],value)
                    else:target[key]=value
            for filename in ('costmap_params.yaml','move_base_params.yaml','teb_local_planner_params.yaml','costmap_converter_params.yaml'):
                for params,_ in rosparam.load_file(str(package/'param'/filename)):merge(merged,params)
            for params,_ in rosparam.load_file(str(ROOT/'launch/navigation_overrides.yaml')):merge(merged,params)
            rosparam.upload_params('/move_base',merged)
            native=subprocess.Popen(['/opt/ros/noetic/lib/move_base/move_base','__name:=move_base'],stdout=logfile,stderr=logfile,start_new_session=True)
            children.append(native)
        else:
            action = actionlib.SimpleActionServer('/move_base',MoveBaseAction,execute_cb=execute,auto_start=False)
            action.start()
        odom_pub=rospy.Publisher('/slam_odom',Odometry,queue_size=1)
        scan_pub=rospy.Publisher('/scan',LaserScan,queue_size=1)
        base_cloud_pub=rospy.Publisher('/base_link_cloud',PointCloud2,queue_size=1)
        dynamic_obstacle=[False]
        escape_wall=[None]
        grid = OccupancyGrid();grid.header.frame_id='map';grid.info.width=grid.info.height=40;grid.info.resolution=.1
        # Leave room below the entire arrival circle plus the robot footprint.
        # Otherwise a valid arrival near y=.2 can make the next independent
        # obstacle test fail its starting-footprint check at the map border.
        grid.info.origin.position.y=-.5
        grid.info.origin.orientation.w=1;grid.data=[0]*1600
        grid.data[15*40+10]=100
        if LEG_SWAY:
            from geometry import ZoneRules
            rules=ZoneRules([dict(type='keepout',enabled=True,vertices=[[0,1.1],[3,1.1],[3,3],[0,3]])])
            meta=dict(width=40,height=40,resolution=.1,origin=dict(x=0,y=-.5,yaw=0))
            grid.data=rules.raster(meta,grid.data,padding=0)
        map_pub.publish(grid)
        feed = [True]
        def sensors():
            last=time.monotonic()
            while feed[0] and not rospy.is_shutdown():
                now=time.monotonic();dt=now-last;last=now
                if now-latest[0]<.4:
                    robot[0]+=latest[1]*math.cos(robot[2])*dt;robot[1]+=latest[1]*math.sin(robot[2])*dt
                    robot[2]=wrap(robot[2]+latest[2]*dt)
                if LEG_SWAY and sway_start[0] is None and abs(latest[2])>.01:sway_start[0]=now
                offset=0.
                if sway_start[0] is not None:
                    elapsed=now-sway_start[0]
                    offset=.07*(1-math.exp(-elapsed/.4))+.06*math.exp(-((elapsed-.9)/.18)**2)
                if WALKING_SWAY and walk_start[0] is None and latest[1]>.01:walk_start[0]=now
                if WALKING_SWAY and walk_start[0] is not None:
                    # Small (4 cm) periodic position disturbance. Larger noise
                    # can make TEB steer into a real sustained heading error;
                    # that must still be allowed to trigger re-alignment.
                    # Fade near arrival to separate final-turn drift testing.
                    remaining=math.hypot(robot[0]-1.1,robot[1]-.5)
                    amplitude=.04*min(1.,max(0.,(remaining-.3)/.15))
                    offset+=amplitude*math.sin(2*math.pi*(now-walk_start[0]))
                measured=[robot[0],robot[1]+offset,robot[2]]
                t=TransformStamped();t.header.frame_id='map';t.child_frame_id='body';t.header.stamp=rospy.Time.now();t.transform.rotation.w=1
                t.transform.translation.x,t.transform.translation.y=measured[:2]
                t.transform.rotation.z,t.transform.rotation.w=math.sin(robot[2]/2),math.cos(robot[2]/2);broadcaster.sendTransform(t)
                base_t=TransformStamped();base_t.header=t.header;base_t.child_frame_id='base_link';base_t.transform=t.transform;broadcaster.sendTransform(base_t)
                odom=Odometry();odom.header=t.header;odom.child_frame_id='base_link';odom.pose.pose.position.x,odom.pose.pose.position.y=measured[:2];odom.pose.pose.orientation=t.transform.rotation
                odom.twist.twist.linear.x,odom.twist.twist.angular.z=latest[1:];odom_pub.publish(odom)
                scan=LaserScan();scan.header.stamp=rospy.Time.now();scan.header.frame_id='base_link';scan.angle_min=-math.pi;scan.angle_max=math.pi;scan.angle_increment=math.pi/180;scan.range_min=.1;scan.range_max=10;scan.ranges=[.3 if dynamic_obstacle[0] else float('inf')]*361;scan_pub.publish(scan)
                from sensor_msgs.point_cloud2 import create_cloud_xyz32
                pts=[(0.30,0.0,-0.50),(0.30,0.05,-0.50),(0.30,-0.05,-0.50)] if dynamic_obstacle[0] else [(3.4,0.0,-0.50)]
                if escape_wall[0] is not None:
                    wx,wy=escape_wall[0]
                    for i in range(-20,21):
                        dx,dy=wx+i*.025-measured[0],wy-measured[1]
                        pts.append((math.cos(robot[2])*dx+math.sin(robot[2])*dy,
                                    -math.sin(robot[2])*dx+math.cos(robot[2])*dy,-.5))
                bcloud=create_cloud_xyz32(scan.header,pts);base_cloud_pub.publish(bcloud)
                cloud=PointCloud2();cloud.header.stamp=rospy.Time.now();lidar_pub.publish(cloud)
                if collision_pub:
                    local_grid=OccupancyGrid();local_grid.header=grid.header;local_grid.info=grid.info;data=list(grid.data)
                    if escape_wall[0] is not None:
                        wx,wy=escape_wall[0];row=int((wy-grid.info.origin.position.y)/.1)
                        for col in range(40):
                            if abs((col+.5)*.1-wx)<.5 and 0<=row<40:data[row*40+col]=100
                    local_grid.data=data;local_grid.header.stamp=rospy.Time.now();collision_pub.publish(local_grid)
                adapter_pub.publish(json.dumps(dict(enabled=False,error=None)))
                time.sleep(.05)
        threading.Thread(target=sensors,daemon=True).start()
        server = subprocess.Popen([sys.executable,str(ROOT/'server.py'),'--host','127.0.0.1','--port','18089','--data-dir',data_dir.name], stdout=logfile,stderr=logfile,start_new_session=True)
        children.append(server)
        wait_for(lambda:http()[1]['checks']['planner'], 'web ROS bridge and planner')
        assert not http()[1]['checks']['localization'], 'TF alone must not count as localization'
        assert http('/api/arm',dict(owner='integration-test',confirmed=True))[0] == 409
        assert http('/api/relocate',dict(x=.5,y=.5,yaw=.2))[0] == 200
        wait_for(lambda:http()[1]['navigation_ready'], 'confirmed relocation and live map')
        if REAL_PLANNER:
            rospy.wait_for_service('/move_base/make_plan',timeout=10)
            begin=PoseStamped();begin.header.frame_id='map';begin.pose.orientation.w=1;begin.pose.position.x=begin.pose.position.y=.5
            end=PoseStamped();end.header.frame_id='map';end.pose.orientation.w=1;end.pose.position.x=1.1;end.pose.position.y=.5
            probe=rospy.ServiceProxy('/move_base/make_plan',GetPlan)(begin,end,.05)
            print('NATIVE_PREFLIGHT',repr(probe.plan.header.frame_id),'poses=',len(probe.plan.poses),'planner=',rospy.get_param('/move_base/base_local_planner'),flush=True)
        assert http('/')[0] == 200
        assert http('/api/map.png')[1].startswith(b'\x89PNG')
        assert http(headers={'Host':'192.168.0.108:18089'})[0]==200
        assert http(headers={'Host':'untrusted.example:18089'})[0]==403
        assert http('/api/stop',{}, {'Origin':'http://evil.example'})[0] == 403
        assert http('/api/arm',dict(owner='integration-test',confirmed=True))[0] == 200
        # Occupied and non-finite goals are rejected before action submission.
        assert http('/api/goal',dict(owner='integration-test',x=1.05,y=1.05,yaw=0))[0] == 409
        assert http('/api/goal',dict(owner='integration-test',x=float('nan'),y=2,yaw=0))[0] == 409
        assert http('/api/heartbeat',dict(owner='different-tab'))[0] == 409
        for radius in (.1,.51,True,float('nan')):
            assert http('/api/goal',dict(owner='integration-test',x=1.1,y=.5,yaw=0,arrival_radius=radius))[0]==409
        beats=[True]
        def heartbeat():
            while beats[0]:
                try:http('/api/heartbeat',dict(owner='integration-test'))
                except Exception:
                    if beats[0]:raise
                time.sleep(.3)
        beat_thread=threading.Thread(target=heartbeat,daemon=True);beat_thread.start()
        assert http('/api/goal',dict(owner='integration-test',x=1.1,y=.5,yaw=-.6,arrival_radius=.3))[0] == 200
        observed=[];turn_samples=[];first_phase_at={};local_reference_samples=[];walk_decisions=[]
        def completed():
            s=http()[1];stage=s['navigation']['stage'];phase=stage['phase'] if stage else None
            map_age=(s['navigation'].get('turn_collision_map') or {}).get('age')
            assert map_age is None or map_age>=0,'Concurrent map callback produced a negative diagnostic age'
            now=time.monotonic()
            if not observed or observed[-1]!=phase:first_phase_at[phase]=now
            observed.append(phase)
            if stage and (stage.get('decision') or {}).get('phase_before')=='walk':
                walk_decisions.append(dict(phase=phase,**stage['decision']))
            if phase=='walk' and (stage.get('decision') or {}).get('reference_source')=='local_plan':
                local_reference_samples.append(stage['decision'])
            if phase in ('align','final_align') and s['pose']:
                error=wrap(stage['rotation_heading']-s['pose']['yaw'])
                if abs(error)>.26 and now-first_phase_at[phase]>.3:
                    recent=[v for v in angular_output if now-v[0]<.25]
                    if recent:turn_samples.append(recent[-1][3])
            if s['navigation']['status']=='stopped':raise AssertionError(s['navigation']['text'])
            if s['navigation']['status']=='succeeded':return s
        finished=wait_for(completed,'rotation, forward travel and final heading',40)
        assert all(phase in observed for phase in ('align','walk','final_align','done')),observed
        assert observed.index('align')<observed.index('walk')<observed.index('final_align')
        assert abs(wrap(finished['pose']['yaw']+.6))<math.radians(6.5)
        remaining=math.hypot(finished['pose']['x']-1.1,finished['pose']['y']-.5)
        # The walk now stops deeper inside the arrival circle; final acceptance
        # still uses the exact user radius, including after the final turn.
        assert 0<=remaining<=.3,remaining
        assert finished['navigation']['stage']['position_tolerance']==.3
        assert finished['target']['arrival_radius']==.3
        assert not finished['control']['active_goal']
        assert turn_samples and all(abs(w)>.001 for w in turn_samples),turn_samples
        assert not native_goals,'ForwardArcPlanner must never dispatch a TEB action'
        assert local_reference_samples,'Forward arc predictions never became the walking reference'
        assert all(0<=vx<=.30 and vy==0 and abs(w)<=.50 for _,vx,vy,w in angular_output)
        if WALKING_SWAY:
            assert len(native_goals)==0,dict(error='Walking disturbance caused an unnecessary action restart',
                phases=[p for i,p in enumerate(observed) if i==0 or p!=observed[i-1]],
                heading_decisions=[d for d in walk_decisions if d['reason'].startswith('heading')],
                local_samples=len(local_reference_samples))
            assert finished['navigation']['stage']['realign_count']==0,'Walking disturbance caused re-alignment'
        print('PHASE_TRACE',[p for i,p in enumerate(observed) if i==0 or p!=observed[i-1]],'remaining=',round(remaining,3),flush=True)
        print('CONTINUOUS_TURN',len(turn_samples),'samples without zero pulses; walking uses ForwardArcPlanner',flush=True)
        print('WALK_REFERENCE',len(local_reference_samples),'fresh local reference samples; actions=',len(native_goals),flush=True)
        wait_for(lambda:any(v>0 for _,v in forwarded), 'velocity forwarded only for own active goal')
        # A fixed wall brushing one side must trigger controlled recovery,
        # using cloud3d in --real-planner, never a TEB recovery action.
        current=http()[1]['pose'];escape_wall[0]=(current['x'],current['y']+.28)
        wait_for(lambda:not http()[1]['navigation'].get('footprint_status',{}).get('live_clear'),
                 '3D side wall reaches the physical footprint',5)
        assert http('/api/goal',dict(owner='integration-test',x=current['x']+.6,y=current['y']-.10,yaw=current['yaw']))[0]==200
        escape_modes=set()
        def escaped_arrival():
            s=http()[1];stage=s['navigation']['stage']
            if stage:escape_modes.add((stage.get('decision') or {}).get('mode'))
            assert s['navigation']['status']!='stopped',s['navigation']
            return s if s['navigation']['status']=='succeeded' else None
        wait_for(escaped_arrival,'side wall escape then measured arrival',40)
        assert escape_modes.intersection({'escape_turn','escape_forward'}),escape_modes
        assert 'planner_forward' in escape_modes,escape_modes
        escape_wall[0]=None
        wait_for(lambda:http()[1]['navigation'].get('footprint_status',{}).get('live_clear'),
                 'removed side wall clears from live costmap',5)
        # A fresh obstacle in the native local costmap must stop continuous yaw
        # control, even though no TEB rotation action is running.
        p=http()[1]['pose'];before_obstacle=len(native_goals)
        turn_request=http('/api/goal',dict(owner='integration-test',x=p['x'],y=p['y'],yaw=wrap(p['yaw']+1.2)))
        assert turn_request[0]==200,dict(turn_request=turn_request,pose=p,state=http()[1])
        began=time.monotonic()
        wait_for(lambda:any(t>began and abs(w)>.05 for t,_,_,w in angular_output),'continuous turn before dynamic obstacle')
        dynamic_obstacle[0]=True
        if not REAL_PLANNER:
            current=http()[1]['pose'];bx,by=int(current['x']/.1),int((current['y']-grid.info.origin.position.y)/.1);blocked_index=by*40+bx;old_cell=grid.data[blocked_index]
            data=list(grid.data);data[blocked_index]=100;grid.data=data;grid.header.stamp=rospy.Time.now();map_pub.publish(grid)
        def obstacle_stopped():
            s=http()[1]
            return s if s['navigation']['status']=='stopped' else None
        blocked=wait_for(obstacle_stopped,'native costmap obstacle stops rotation',5)
        assert any(word in blocked['navigation']['text'] for word in ('局部避障地图','受阻','硬底线')),blocked['navigation']
        assert not blocked['control']['enabled']
        assert len(native_goals)==before_obstacle,'An in-place turn must not submit a native XY action'
        stopped=time.monotonic();time.sleep(.3)
        assert not any(t>stopped and abs(w)>.001 for t,_,_,w in angular_output)
        dynamic_obstacle[0]=False
        if not REAL_PLANNER:
            data=list(grid.data);data[blocked_index]=old_cell;grid.data=data;grid.header.stamp=rospy.Time.now();map_pub.publish(grid)
        wait_for(lambda:http()[1]['navigation'].get('footprint_status',{}).get('live_clear'),'VoxelLayer clears removed obstacle',5)
        assert http('/api/arm',dict(owner='integration-test',confirmed=True))[0]==200
        next_x,next_y=(2.5,.3) if LEG_SWAY else (2,2)
        assert http('/api/goal',dict(owner='integration-test',x=next_x,y=next_y,yaw=.5))[0] == 200
        assert http('/api/cancel',dict(owner='integration-test'))[0] == 200
        assert not http()[1]['control']['active_goal']
        time.sleep(.3)
        assert http()[1]['navigation']['stage'] is None,'Cancelled preplanning must not restart a phase'
        assert http('/api/heartbeat',dict(owner='integration-test'))[0] == 200
        assert http('/api/goal',dict(owner='integration-test',x=next_x,y=next_y,yaw=0))[0] == 200
        # Deliberately stop browser heartbeats. The server must cancel and inhibit.
        beats[0]=False;beat_thread.join(timeout=1)
        wait_for(lambda:not http()[1]['control']['enabled'], 'browser timeout cancels motion', 5)
        stopped_at=time.monotonic();time.sleep(.3)
        assert not any(v>0 and t>stopped_at for t,v in forwarded)
        assert http('/api/goal',dict(owner='integration-test',x=next_x,y=next_y,yaw=0))[0] == 409
        assert http('/api/stop',{})[0] == 200
        # Verify incremental OccupancyGridUpdate is rendered and checked by goals.
        old_version=http()[1]['map_version']
        ix,iy=(25,3) if LEG_SWAY else (20,20)
        update=OccupancyGridUpdate();update.header.frame_id='map';update.x=ix;update.y=iy;update.width=update.height=1;update.data=[100]
        update_pub.publish(update)
        wait_for(lambda:http()[1]['map_version']>old_version,'incremental map update')
        assert http('/api/arm',dict(owner='integration-test',confirmed=True))[0] == 200
        assert http('/api/goal',dict(owner='integration-test',x=(ix+.5)*.1,y=(iy+.5)*.1+grid.info.origin.position.y,yaw=0))[0] == 409
        http('/api/stop',{})
        feed[0]=False
        print('PASS: '+('REAL GlobalPlanner + 3D local_costmap + ' if REAL_PLANNER else '')+('leg sway + keepout + ' if LEG_SWAY else '')+'isolated ROS staged navigation: initial rotate, forward walking, final rotate, measured arrival, action preemption/cancel race, timeout, occupancy updates and origin protection; no SDK/motors loaded.',flush=True)
    except Exception:
        logfile.seek(0)
        sys.stderr.write(logfile.read().decode(errors='replace')[-10000:])
        raise
    finally:
        if 'beats' in locals():beats[0]=False
        if 'feed' in locals():feed[0]=False
        if 'beat_thread' in locals():beat_thread.join(timeout=1)
        if 'rospy' in sys.modules:
            if 'action' in locals():action.action_server.status_timer.shutdown()
            sys.modules['rospy'].signal_shutdown('Isolated integration test complete')
        for p in reversed(children):
            if p.poll() is None:
                os.killpg(p.pid,signal.SIGINT)
                try:p.wait(timeout=5)
                except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM)
        logfile.close()
        data_dir.cleanup()


if __name__ == '__main__':
    main()
