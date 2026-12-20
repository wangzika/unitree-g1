import math
import os
import threading
import time
import xmlrpc.client

from control import Rejected
from dynamic_obstacles import DynamicObstacleTracker
from local_planner import ForwardArcPlanner, ClearanceField, RADIUS, ESCAPE_EXIT, HARD_CLEARANCE
from map_utils import grid_png, world_cell, footprint_grid_issue, filter_live_obstacles
from staged_navigation import StagedNavigation, arrival_radius, angle, ALIGN_TOLERANCE, path_heading
from turn_control import TurnCollisionMap, ContinuousTurn


class TimeoutTransport(xmlrpc.client.Transport):
    def make_connection(self, host):
        conn = super().make_connection(host)
        conn.timeout = 1.0
        return conn


def master_state():
    master = xmlrpc.client.ServerProxy(os.environ.get('ROS_MASTER_URI', 'http://127.0.0.1:11311'), transport=TimeoutTransport())
    code, _, state = master.getSystemState('/hongtu_web_probe')
    if code != 1:
        raise RuntimeError('ROS master unavailable')
    return state


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Bridge:
    def __init__(self, app):
        self.app = app
        self.ready = False
        self.master = False
        self.error = None
        self.pose = None
        self.path = []
        self.local_path = []
        self.local_path_at = None
        self.local_path_not_before = None
        self.nav_status = 'idle'
        self.nav_text = '等待导航服务'
        self.planner = False
        self.adapter = False
        self.adapter_enabled = False
        self.adapter_error = None
        self.legacy_controller = False
        self.localized = False
        self.lidar_at = 0
        self.pose_at = 0
        self.cmd_at = 0
        self.cmd = (0., 0., 0.)
        self.goal_generation = 0
        self.phase_generation = 0
        self.staged = None
        self.last_stage_phase = None
        self.turn_map=TurnCollisionMap();self.turn_controller=ContinuousTurn();self.turn_key=None
        self.native_action_active=False
        self.forward_planner=ForwardArcPlanner();self.planner_diag={};self.previous_forward=(0.,0.,0.)
        self.dynamic_tracker=DynamicObstacleTracker()
        self.replan_at=0.;self.replan_pending=False
        self.reloc_pending = False
        self.reloc_ok = False
        self.reloc_checked_at = 0
        self.last_probe = self.last_render = 0
        self.map_dirty = False
        self.base_grid=None;self.grid_pub=None;self.nodes=set()
        self.fitness=None;self.fitness_at=0;self.match_valid=False;self.valid_at=0
        self.auto_watch=False;self.auto_last_attempt=0;self.auto_attempts=0;self.last_good_pose=None
        self.scan=[];self.scan_at=0;self.scan_processing=False;self.cloud_processing=False
        self.live_processing=threading.Lock();self.live_received_at=0
        self.cancel_auto=False
        self.lost_since=0
        self.gate = threading.RLock()
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        while not self.app.closing:
            try:
                master_state()
                self.master = True
                break
            except Exception as e:
                self.error = str(e)
                time.sleep(1)
        if self.app.closing:
            return
        try:
            self.initialize()
            while not self.app.closing:
                self.tick()
                time.sleep(.1)
        except Exception as e:
            self.error = str(e)
            self.ready = False
            self.app.event('ROS 接口未启动：' + str(e), 'error')

    def initialize(self):
        import rospy
        import actionlib
        import tf2_ros
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import OccupancyGrid, Odometry, Path
        from map_msgs.msg import OccupancyGridUpdate
        from move_base_msgs.msg import MoveBaseAction
        from std_msgs.msg import Bool, String,Float64
        from sensor_msgs.msg import PointCloud2
        self.ros, self.Twist, self.Bool = rospy, Twist, Bool
        rospy.init_node('hongtu_web', disable_signals=True)
        self.tf = tf2_ros.Buffer(cache_time=rospy.Duration(5))
        self.tf_listener = tf2_ros.TransformListener(self.tf)
        self.action = actionlib.SimpleActionClient('/move_base', MoveBaseAction)
        self.vel_pub = rospy.Publisher('/hongtu_web/cmd_vel', Twist, queue_size=1)
        self.enable_pub = rospy.Publisher('/hongtu_web/enable', Bool, queue_size=1, latch=True)
        self.beat_pub = rospy.Publisher('/hongtu_web/heartbeat', Bool, queue_size=1)
        self.enable_pub.publish(False)
        self.grid_pub=rospy.Publisher('/map_2d',OccupancyGrid,queue_size=1,latch=True)
        for topic in ('/map_2d', '/map', '/projected_map'):
            rospy.Subscriber(topic, OccupancyGrid, self.on_map, callback_args=topic, queue_size=1, buff_size=20000000)
            rospy.Subscriber(topic + '_updates', OccupancyGridUpdate, self.on_update, callback_args=topic, queue_size=1)
        for topic in ('/move_base/GlobalPlanner/plan', '/move_base/NavfnROS/plan'):
            rospy.Subscriber(topic, Path, self.on_path, queue_size=1)
        rospy.Subscriber('/move_base/TebLocalPlannerROS/local_plan', Path, self.on_local_path, queue_size=1)
        rospy.Subscriber('/cmd_vel', Twist, self.on_cmd, queue_size=1)
        rospy.Subscriber('/move_base/local_costmap/costmap',OccupancyGrid,self.on_turn_map,queue_size=1,buff_size=4000000)
        # Livox CustomMsg is common in HongTu; AnyMsg accepts either wire type.
        rospy.Subscriber('/livox/lidar', rospy.AnyMsg, lambda _: setattr(self, 'lidar_at', time.monotonic()), queue_size=1)
        rospy.Subscriber('/hongtu_web/adapter_status', String, self.on_adapter, queue_size=1)
        rospy.Subscriber('/hongtu_web/localization_fitness',Float64,self.on_fitness,queue_size=1)
        rospy.Subscriber('/hongtu_web/localization_valid',Bool,self.on_valid,queue_size=1)
        rospy.Subscriber('/hongtu_web/mapping_cloud',PointCloud2,self.on_mapping_cloud,queue_size=1,buff_size=40000000)
        rospy.Subscriber('/base_link_cloud',PointCloud2,self.on_live_cloud,queue_size=1,buff_size=4000000)
        rospy.Subscriber('/body_cloud',PointCloud2,self.on_scan,queue_size=1,buff_size=4000000)
        self.ready, self.error = True, None
        self.app.event('ROS 已连接；等待地图、定位与规划器')

    def on_adapter(self, msg):
        import json
        try:
            state = json.loads(msg.data)
            self.adapter = True
            self.adapter_at = time.monotonic()
            self.adapter_enabled = bool(state.get('enabled'))
            self.adapter_error = state.get('error')
        except (ValueError, TypeError):
            pass

    def on_map(self, msg, topic):
        if getattr(msg,'_connection_header',{}).get('callerid')==self.ros.get_name():return
        if self.app.workspace and self.app.workspace.mode=='navigation':return
        priorities = {'/map_2d': 3, '/map': 2, '/projected_map': 1}
        if not msg.info.width or not msg.info.height or msg.info.resolution <= 0 or len(msg.data) > 16000000:
            return
        with self.app.lock:
            old = self.app.map_meta
            if old and priorities.get(old.get('topic'), 0) > priorities[topic] and time.monotonic() - self.app.map_at < 5:
                return
            self.app.map_meta = dict(width=msg.info.width, height=msg.info.height, resolution=msg.info.resolution,
                                     origin=dict(x=msg.info.origin.position.x, y=msg.info.origin.position.y, yaw=yaw(msg.info.origin.orientation)),
                                     frame=msg.header.frame_id.lstrip('/'), source='occupancy', navigable=topic != '/projected_map' and msg.header.frame_id.lstrip('/') == 'map', topic=topic)
            self.app.cells = list(msg.data)
            self.base_grid=dict(meta=dict(self.app.map_meta),cells=list(msg.data))
            self.app.map_at = time.monotonic()
            self.map_dirty = True

    def set_grid(self,grid,rules):
        from nav_msgs.msg import OccupancyGrid
        # Robot clearance is applied by the native footprint/inflation layers.
        # Baking it into this bitmap as well would count the body size twice.
        cells=rules.raster(grid['meta'],grid['cells'],padding=0);meta=dict(grid['meta'],frame='map',source='occupancy',navigable=True,topic='/map_2d')
        with self.app.lock:
            self.base_grid=grid;self.app.map_meta=meta;self.app.cells=cells;self.map_dirty=True;self.app.map_at=time.monotonic()
        msg=OccupancyGrid();msg.header.frame_id='map';msg.header.stamp=self.ros.Time.now()
        msg.info.width,msg.info.height,msg.info.resolution=meta['width'],meta['height'],meta['resolution']
        msg.info.origin.position.x,msg.info.origin.position.y=meta['origin']['x'],meta['origin']['y']
        angle=meta['origin'].get('yaw',0);msg.info.origin.orientation.z,msg.info.origin.orientation.w=math.sin(angle/2),math.cos(angle/2)
        msg.data=cells;self.grid_pub.publish(msg)

    def on_fitness(self,msg):
        self.fitness=msg.data if math.isfinite(msg.data) and msg.data>=0 else None;self.fitness_at=time.monotonic()

    def on_valid(self,msg):
        self.match_valid=bool(msg.data);self.valid_at=time.monotonic()

    def quality_state(self):
        fresh=time.monotonic()-self.fitness_at<3 and time.monotonic()-self.valid_at<3
        threshold=.15
        valid=fresh and self.match_valid and self.fitness is not None
        return dict(fitness=self.fitness if valid else None,score=(1/(1+self.fitness/threshold) if valid else 0.) if fresh else None,
                    valid=valid,source='HongTu ICP mean squared correspondence distance',threshold=threshold,
                    stale=not fresh,auto_watch=self.auto_watch,auto_attempts=self.auto_attempts)

    def on_scan(self,msg):
        if self.scan_processing or time.monotonic()-self.scan_at<1:return
        self.scan_processing=True
        def decode():
            try:
                from sensor_msgs.point_cloud2 import read_points
                n=max(1,msg.width*msg.height//1000)
                self.scan=[(float(x),float(y),float(z)) for i,(x,y,z) in enumerate(read_points(msg,field_names=('x','y','z'),skip_nans=True)) if i%n==0 and .2<x*x+y*y+z*z<1600]
                self.scan_at=time.monotonic()
            finally:self.scan_processing=False
        threading.Thread(target=decode,daemon=True).start()

    def on_live_cloud(self,msg):
        # Callback only schedules work. Never acquire the motion gate/control lock.
        if not self.live_processing.acquire(blocking=False):return
        received=time.monotonic()
        if received-self.live_received_at<.12:
            self.live_processing.release();return
        self.live_received_at=received
        def decode():
            try:
                from sensor_msgs.point_cloud2 import read_points
                stamp=msg.header.stamp
                # Old/replayed sensor frames must not become fresh on receipt.
                age=(self.ros.Time.now()-stamp).to_sec()
                if not 0<=age<1.5:return
                frame=msg.header.frame_id.lstrip('/')
                if not frame:return
                if frame=='map':
                    rotation=((1,0,0),(0,1,0),(0,0,1));translation=(0,0,0)
                else:
                    tf=self.tf.lookup_transform('map',frame,stamp,self.ros.Duration(.15)).transform
                    q=tf.rotation;x,y,z,w=q.x,q.y,q.z,q.w
                    rotation=((1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)),
                              (2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)),
                              (2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)))
                    translation=(tf.translation.x,tf.translation.y,tf.translation.z)
                with self.app.lock:ground=(self.app.cloud_meta or {}).get('ground_z')
                full_points=[]
                meta,data=filter_live_obstacles(read_points(msg,field_names=('x','y','z'),skip_nans=True),
                                                (rotation,translation),ground_z=ground,full_points=full_points)
                with self.app.lock:static_meta,static_cells=getattr(self.app,'map_meta',None),getattr(self.app,'cells',())
                if not getattr(self,'dynamic_tracker',None):self.dynamic_tracker=DynamicObstacleTracker()
                self.dynamic_tracker.update(full_points,self.pose,received-age,static_meta,static_cells)
                with self.app.lock:
                    self.app.live_obstacle_version+=1
                    meta['version']=self.app.live_obstacle_version
                    self.app.live_obstacle_meta,self.app.live_obstacle_data=meta,data
                    self.app.live_obstacle_at=received-age
            except Exception:
                # TF gaps simply expire the display; local costmap is the safety gate.
                pass
            finally:self.live_processing.release()
        threading.Thread(target=decode,daemon=True).start()

    def on_mapping_cloud(self,msg):
        ws=self.app.workspace
        if not ws or ws.mode!='mapping' or self.cloud_processing:return
        self.cloud_processing=True
        def decode():
            try:
                from sensor_msgs.point_cloud2 import read_points
                n=max(1,msg.width*msg.height//150000)
                points=[(float(x),float(y),float(z)) for i,(x,y,z) in enumerate(read_points(msg,field_names=('x','y','z'),skip_nans=True)) if i%n==0]
                ws.cloud(points,msg.header.frame_id.lstrip('/'))
            except Exception as e:self.app.event('实时点云解码失败：'+str(e),'error')
            finally:self.cloud_processing=False
        threading.Thread(target=decode,daemon=True).start()

    def on_update(self, msg, topic):
        with self.app.lock:
            meta = self.app.map_meta
            if not meta or meta.get('topic') != topic:
                return
            w, h = meta['width'], meta['height']
            if msg.x < 0 or msg.y < 0 or msg.x + msg.width > w or msg.y + msg.height > h or len(msg.data) != msg.width * msg.height:
                return
            for y in range(msg.height):
                j = (msg.y + y) * w + msg.x
                self.app.cells[j:j + msg.width] = msg.data[y * msg.width:(y + 1) * msg.width]
                if self.base_grid and self.base_grid['meta'].get('topic')==topic:self.base_grid['cells'][j:j+msg.width]=msg.data[y*msg.width:(y+1)*msg.width]
            self.map_dirty = True

    def path_points(self, msg, allow_pose_headers=False):
        frame=msg.header.frame_id.lstrip('/')
        # move_base/GetPlan leaves Path.header empty on this Noetic build,
        # while every returned PoseStamped identifies its map frame.
        if not frame and allow_pose_headers and msg.poses and all(p.header.frame_id.lstrip('/')=='map' for p in msg.poses):frame='map'
        if frame != 'map':
            return []
        step = max(1, len(msg.poses) // 1000)
        poses=msg.poses[::step]
        if poses and poses[-1] is not msg.poses[-1]:poses.append(msg.poses[-1])
        return [[p.pose.position.x, p.pose.position.y] for p in poses]

    def on_path(self, msg):
        points = self.path_points(msg)
        with self.gate:
            if self.staged and self.app.control.active_goal:
                if not self.staged.update_route(points,time.monotonic()):return
            self.path = points
            ws=self.app.workspace
            if ws and self.app.control.active_goal and not ws.rules.path_allowed(self.path):self.stop('全局路径触及区域约束，已停止')

    def on_local_path(self, msg):
        with self.gate:
            if not hasattr(self,'forward_planner') and (not self.staged or (self.staged.phase=='walk' and self.native_action_active)):
                age=(self.ros.Time.now()-msg.header.stamp).to_sec()
                not_before=self.local_path_not_before
                if not_before is not None and msg.header.stamp.to_sec()<not_before:return
                points=self.path_points(msg)
                # An old queued message cannot replace/refresh a valid path.
                # Carry its existing ROS timestamp age into the monotonic TTL.
                if len(points)>=2 and 0<=age<.35:
                    self.local_path=points
                    self.local_path_at=time.monotonic()-age

    def walking_local_path(self, now=None):
        with self.gate:
            now=time.monotonic() if now is None else now
            at=self.local_path_at
            age=now-at if at is not None else None
            valid=(self.staged and self.staged.phase=='walk' and (hasattr(self,'forward_planner') or self.native_action_active)
                   and age is not None and 0<=age<.35 and len(self.local_path)>=2)
            return (self.local_path if valid else None),age

    def on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
        self.cmd_at = time.monotonic()

    def on_turn_map(self,msg):
        age=(self.ros.Time.now()-msg.header.stamp).to_sec()
        if not 0<=age<.6:
            self.turn_map.invalidate('消息时间戳超前 %.3f 秒' % -age if age<0 else '消息到达时已延迟 %.2f 秒' % age);return
        meta=dict(frame=msg.header.frame_id.lstrip('/'),width=msg.info.width,height=msg.info.height,
            resolution=msg.info.resolution,origin=dict(x=msg.info.origin.position.x,y=msg.info.origin.position.y,
            yaw=yaw(msg.info.origin.orientation)))
        cells=msg.data
        tracker=getattr(self,'dynamic_tracker',None)
        if tracker:
            with self.app.lock:static_meta,static_cells=self.app.map_meta,self.app.cells
            cells=tracker.prune_costmap(meta,cells,static_meta,static_cells,self.pose,time.monotonic())
        self.turn_map.replace(meta,cells,time.monotonic()-age)

    def planner_rules(self):
        bridge=self
        with self.app.lock:
            key=(id(self.app.cells),getattr(self.app,'map_version',None))
            if getattr(self,'boundary_key',None)!=key:
                self.boundary_field=ClearanceField(self.app.map_meta,self.app.cells,_unknown=True)
                self.boundary_key=key
            boundary=self.boundary_field
        class Rules:
            def allowed(self,p,radius=RADIUS):
                ws=bridge.app.workspace
                limit=min(radius,HARD_CLEARANCE+.02)
                clear=boundary.exceeds(*p,limit) if hasattr(boundary,'exceeds') else boundary.clearance(*p)>limit
                return (not ws or ws.rules.allowed(p,radius=radius)) and clear
            def velocity(self,pose,command):
                ws=bridge.app.workspace
                return ws.rules.velocity(pose,command) if ws else command
        return Rules()

    def forward_command(self,now,field=None):
        if not hasattr(self,'forward_planner'):
            self.forward_planner=ForwardArcPlanner();self.previous_forward=(0.,0.,0.)
        nav=self.staged
        if field is None:field=self.turn_map.clearance_field()
        if field.clearance(self.pose['x'],self.pose['y'])<HARD_CLEARANCE:
            raise Rejected('原生局部避障地图：物理净空低于 %.2f 米硬底线，已停止' % HARD_CLEARANCE)
        command,path,diag=self.forward_planner.plan(self.pose,nav.route,nav.target,
            field,self.planner_rules(),self.previous_forward,now,
            dynamic_actors=self.dynamic_tracker.snapshot(now) if getattr(self,'dynamic_tracker',None) else ())
        self.planner_diag=diag
        if diag['mode'] in ('hard_blocked','boxed_in','blocked'):
            raise Rejected('原生局部避障地图：'+dict(hard_blocked='物理净空低于硬底线或触及未知区/边界',
                boxed_in='周围受阻，无安全空旷侧脱困方向',blocked='前方及周围均无可行方向')[diag['mode']])
        if command[0]==0 and command[2]!=0 and self.app.workspace:
            self.app.workspace.rules.require_rotation_space(self.pose)
        self.previous_forward=command;self.local_path=path;self.local_path_at=time.monotonic()
        return command,True

    def staged_command(self,now):
        phase=self.staged.phase
        if phase in ('align','final_align'):
            self.check_rotation_space()
            field=self.turn_map.clearance_field()
            planner=getattr(self,'forward_planner',None)
            was_escaping=planner is not None and planner.escape_since is not None
            was_forward=was_escaping and planner.escape_mode=='escape_forward'
            escaping=(field.clearance(self.pose['x'],self.pose['y'])<RADIUS or
                      (getattr(self,'forward_planner',None) and self.forward_planner.escape_since is not None
                       and field.clearance(self.pose['x'],self.pose['y'])<ESCAPE_EXIT))
            issue=footprint_grid_issue(field.meta,field.cells,self.pose['x'],self.pose['y'],
                                       RADIUS,occupied_threshold=100)
            if escaping or issue:return self.forward_command(now,field)
            self.forward_planner=ForwardArcPlanner()
            self.previous_forward=(0.,0.,0.)
            if was_escaping and phase=='align':
                self.staged.rotation_yaw=(path_heading(self.staged.route,self.pose) if len(self.staged.route)>=2
                    else math.atan2(self.staged.target['y']-self.pose['y'],self.staged.target['x']-self.pose['x']))
                if phase=='align' and was_forward and abs(angle(self.staged.rotation_yaw-self.pose['yaw']))<=math.radians(25):
                    self.staged._settle('walk',now)
                    self.turn_key=None
                    self.planner_diag={}
                    return (0.,0.,0.),True
            self.planner_diag={}
            key=(self.goal_generation,phase,self.staged.phase_at)
            if key!=self.turn_key:self.turn_controller.reset(now);self.turn_key=key
            return (0.,0.,self.turn_controller.command(angle(self.staged.rotation_yaw-self.pose['yaw']),now)),True
        self.turn_key=None
        if phase=='walk':return self.forward_command(now)
        self.planner_diag={}
        return (0.,0.,0.),True

    def schedule_replan(self,now):
        if (not self.staged or self.staged.phase!='walk' or getattr(self,'replan_pending',False)
                or now-getattr(self,'replan_at',0)<1):return
        self.replan_pending=True;self.replan_at=now
        generation=self.goal_generation
        start,target=dict(self.pose),dict(self.staged.target)
        def request():
            try:
                # Blocking service work must run outside both motion locks.
                points=self.request_global_plan(start,target)
                with self.gate:
                    if generation!=self.goal_generation or not self.staged:return
                    if self.app.workspace and not self.app.workspace.rules.path_allowed(points):
                        raise Rejected('全局重规划路径触及区域约束')
                    if self.staged.update_route(points,time.monotonic()):self.path=list(self.staged.route)
            except Exception:
                # Existing route expires in the stage gate if replanning fails.
                pass
            finally:self.replan_pending=False
        threading.Thread(target=request,daemon=True).start()

    def request_global_plan(self,start,target):
        from nav_msgs.srv import GetPlan
        self.ros.wait_for_service('/move_base/make_plan',timeout=2)
        service=self.ros.ServiceProxy('/move_base/make_plan',GetPlan)
        def request(origin,tolerance):
            result=service(self.stamped_pose(origin),self.stamped_pose(target),tolerance)
            return self.path_points(result.plan,allow_pose_headers=True)
        points=request(start,.05)
        if len(points)>=2:return points
        points=request(start,.15)
        if len(points)>=2:return points
        try:field=self.turn_map.clearance_field()
        except Rejected:return points
        if field.clearance(start['x'],start['y'])<HARD_CLEARANCE:return points
        with self.app.lock:meta,cells=self.app.map_meta,self.app.cells
        ws=self.app.workspace
        def allowed(x,y):return not ws or ws.rules.allowed((x,y))
        candidates=[]
        for radius in (.15,.25,.35):
            for i in range(12):
                a=i*math.tau/12;x=start['x']+radius*math.cos(a);y=start['y']+radius*math.sin(a)
                col,row=world_cell(meta,x,y)
                if not (0<=col<meta['width'] and 0<=row<meta['height'] and 0<=cells[row*meta['width']+col]<65):continue
                n=math.ceil(radius/.05)
                bridge=[(start['x']+(x-start['x'])*k/n,start['y']+(y-start['y'])*k/n) for k in range(n+1)]
                if any(field.clearance(cx,cy)<HARD_CLEARANCE or not allowed(cx,cy) for cx,cy in bridge):continue
                candidates.append((radius,-field.clearance(x,y),x,y))
        for _,_,x,y in sorted(candidates)[:6]:
            # Do not continue fallback on a costmap which expired during service calls.
            if not self.turn_map.fresh():break
            points=request(dict(start,x=x,y=y),.15)
            if len(points)>=2:
                if math.hypot(points[0][0]-start['x'],points[0][1]-start['y'])>.03:
                    points=[[start['x'],start['y']]]+points
                return points
        return []

    def tick(self):
        now = time.monotonic()
        if now - self.last_probe > 1:
            self.last_probe = now
            try:
                pubs, subs, services = master_state()
                self.master = True
                nodes = {n for _, names in pubs + subs + services for n in names};self.nodes=nodes
                self.legacy_controller = any(n.startswith('/unitree_cmd_vel_controller') for n in nodes)
                self.planner = self.action.wait_for_server(self.ros.Duration(.05))
                self.service_names = {name for name, _ in services}
            except Exception as e:
                self.master, self.planner = False, False
                self.localized = False
                self.error = str(e)
            self.adapter = now - getattr(self, 'adapter_at', 0) < 2
            self.check_relocation()
        mapping=bool(self.app.workspace and self.app.workspace.mode=='mapping')
        frame = 'map' if mapping else (self.app.map_meta or {}).get('frame', 'map')
        self.localized = False
        try:
            t = self.tf.lookup_transform(frame, 'body', self.ros.Time(0), self.ros.Duration(.02))
            age = (self.ros.Time.now() - t.header.stamp).to_sec()
            if 0 <= age < 1:
                p, q = t.transform.translation, t.transform.rotation
                self.pose = dict(x=p.x, y=p.y, yaw=yaw(q), frame=frame)
                self.pose_at = now
                quality_good=(self.match_valid and self.fitness is not None and now-self.valid_at<3 and now-self.fitness_at<3) if self.fitness_at else True
                self.localized = not mapping and frame == 'map' and not self.reloc_pending and self.reloc_ok and now - self.reloc_checked_at < 3 and quality_good
                if self.localized:self.last_good_pose=dict(self.pose)
        except Exception:
            pass
        if self.localized:self.lost_since=0
        elif not self.lost_since:self.lost_since=now
        if self.map_dirty and now - self.last_render > 1:
            with self.app.lock:
                meta, cells = dict(self.app.map_meta), list(self.app.cells)
                self.map_dirty = False
            png = grid_png(meta['width'], meta['height'], cells)
            with self.app.lock:
                self.app.map_png = png
                self.app.map_version += 1
            self.last_render = now
        self.tick_control(now)

        ws=self.app.workspace
        if self.auto_watch and self.last_good_pose and not self.localized and now-self.lost_since>3 and not self.reloc_pending and now-self.auto_last_attempt>60 and self.auto_attempts<3 and ws and ws.mode=='navigation' and (not ws.job or ws.job['status']!='running'):
            self.auto_last_attempt=now;self.auto_attempts+=1
            ws.job_start('自动恢复定位',self.auto_relocate)

    def tick_control(self,now):
        with self.gate:
            c = self.app.control
            with c.lock:
                enabled,heartbeat_at=c.enabled,c.heartbeat_at
            if enabled and c.expire():
                self.stop('网页心跳超过 1.5 秒未更新（实测 %.2f 秒），已停止；请保持控制页面连接后重新启用' % (time.monotonic()-heartbeat_at))
            elif enabled and not self.navigation_ready():
                self.stop('导航数据或服务条件失效，已停止；请检查定位、雷达与实时避障地图')
            with c.lock:
                enabled,active_goal=c.enabled,c.active_goal
            if enabled:
                self.beat_pub.publish(True)
            if enabled and active_goal and self.staged:
                msg = self.Twist()
                try:
                    command,fresh=self.staged_command(now)
                    # Sample freshness under the gate, after callbacks have
                    # finished, rather than reusing the start-of-tick clock.
                    local_path,local_age=self.walking_local_path()
                    diag=getattr(self,'planner_diag',{})
                    escaping=diag.get('mode','').startswith('escape')
                    if escaping and self.staged.phase=='align':
                        self.staged.stable_since=None
                        values=command
                        self.staged.decision=dict(stage_output=list(values),reason=diag['mode'])
                    elif escaping and self.staged.phase=='final_align':
                        raise Rejected('末端转向足迹受阻，已停止以保持到点位置容差')
                    else:values=self.staged.step(self.pose,command,fresh,now,local_path=local_path,planner_mode=diag.get('mode'))
                    self.staged.decision.update(diag)
                    self.schedule_replan(now)
                    self.staged.decision['local_path_age']=local_age
                    # A settle phase can enter rotation in this same step. Check
                    # before dispatching even the native action, and every tick.
                    self.check_rotation_space()
                    if self.staged.take_cancel():self.cancel_stage_action()
                    phase_goal=self.staged.take_dispatch()
                    if phase_goal:self.nav_status='active'
                    self.update_stage_text()
                    if self.staged.phase=='done':
                        with c.lock:c.active_goal=False
                        self.nav_status='succeeded'
                        self.path,self.local_path=[],[]
                        self.app.event(self.nav_text)
                    values=self.app.workspace.rules.velocity(self.pose,values) if self.app.workspace else values
                    self.staged.decision['gateway_output']=list(values)
                    self.staged.decision['region_adjusted']=list(values)!=self.staged.decision['stage_output']
                    msg.linear.x,msg.linear.y,msg.angular.z=values
                    if c.expire():
                        self.stop('网页心跳超过 1.5 秒未更新，已停止')
                    else:
                        if not self.turn_map.fresh():raise Rejected('原生局部避障地图超过 0.6 秒未更新，已停止')
                        self.vel_pub.publish(msg)
                except Rejected as e:self.stop(str(e))
                except Exception as e:self.stop('阶段控制异常，已停止：'+str(e))
            else:
                self.vel_pub.publish(self.Twist())


    def navigation_ready(self):
        meta = self.app.map_meta or {}
        return (self.ready and self.master and meta.get('navigable', False) and self.localized and time.monotonic() - self.lidar_at < 2
                and self.planner and self.adapter and not self.adapter_error and not self.legacy_controller
                and self.turn_map.fresh())

    def check_rotation_space(self):
        nav=self.staged
        if (nav and nav.phase in ('align','final_align') and self.app.workspace
                and abs(angle(nav.rotation_yaw-self.pose['yaw']))>ALIGN_TOLERANCE):
            self.app.workspace.rules.require_rotation_space(self.pose)

    def footprint_issue(self,pose):
        return self.turn_map.footprint_issue(pose)

    def require_map_footprint(self):
        field=self.turn_map.clearance_field()
        if field.clearance(self.pose['x'],self.pose['y'])<RADIUS:
            target=dict(self.pose,x=self.pose['x']+math.cos(self.pose['yaw']),y=self.pose['y']+math.sin(self.pose['yaw']))
            _,_,diag=ForwardArcPlanner().plan(self.pose,[],target,field,self.planner_rules())
            if diag['mode'] in ('hard_blocked','boxed_in','blocked'):
                raise Rejected('原生局部避障地图足迹受阻，无安全脱困方向')
        if self.app.workspace and not self.app.workspace.rules.allowed((self.pose['x'],self.pose['y']),radius=RADIUS):
            raise Rejected('当前位置触及禁行区或超出作业区')
        with self.app.lock:
            issue=footprint_grid_issue(self.app.map_meta,self.app.cells,self.pose['x'],self.pose['y'])
            boundary=footprint_grid_issue(self.app.map_meta,self.app.cells,self.pose['x'],self.pose['y'],occupied_threshold=101)
        if boundary:issue=boundary
        if issue and issue['kind']=='occupied':
            self.app.event('静态图附近存在旧占用格，但实时三维避障地图确认周围净空，按实时三维感知启动')
            return
        if issue:
            kind=dict(occupied='障碍格',unknown='未知区域',outside='地图外区域')[issue['kind']]
            raise Rejected('当前位置的 30 厘米足迹与地图%s重叠，不能启动导航；请先核对机器人实际位置、朝向及地图障碍' % kind)

    def arm(self, owner, confirmed):
        with self.gate:
            if self.app.workspace and not self.app.workspace.control_view_matches():raise Rejected('请先应用当前预览地图')
            self.app.control.arm(owner, confirmed, self.navigation_ready())
            self.cmd_at = 0
            self.enable_pub.publish(True)
            self.app.event('网页导航已启用')

    def goal(self, owner, pose, radius=None):
        with self.gate:
            self.app.control.check(owner)
            radius=arrival_radius(radius)
            if self.app.workspace and not self.app.workspace.control_view_matches():raise Rejected('当前预览地图尚未应用，不能下发目标')
            if not self.navigation_ready():
                raise Rejected('导航条件不足，请检查地图、定位与运动适配器')
            self.require_map_footprint()
            x, y, heading = pose
            if self.app.workspace and not self.app.workspace.rules.allowed((x,y)):raise Rejected('目标触及禁行区或超出作业区')
            with self.app.lock:
                m = self.app.map_meta
                col, row = world_cell(m, x, y)
                if not 0 <= col < m['width'] or not 0 <= row < m['height']:
                    raise Rejected('目标超出地图范围')
                cell = self.app.cells[row * m['width'] + col]
                if cell < 0 or cell >= 65:
                    raise Rejected('目标位于未知区域或障碍物中')
            if self.app.control.active_goal:
                raise Rejected('已有导航任务，请先取消')
            self.goal_generation += 1
            generation = self.goal_generation
            self.cmd_at = 0
            self.path,self.local_path=[],[]
            self.app.target = dict(x=x, y=y, yaw=heading,arrival_radius=radius)
            self.staged=StagedNavigation(self.app.target,time.monotonic())
            self.forward_planner=ForwardArcPlanner();self.previous_forward=(0.,0.,0.);self.planner_diag={}
            self.last_stage_phase=None
            self.nav_status = 'pending'
            with self.app.control.lock:self.app.control.active_goal = True
            self.update_stage_text()
            self.app.event('导航目标：%.2f, %.2f；到点半径 %.2f 米' % (x, y,radius))
            threading.Thread(target=self.prepare_staged_goal,args=(generation,),daemon=True).start()

    def stamped_pose(self, pose):
        from geometry_msgs.msg import PoseStamped
        msg=PoseStamped();msg.header.frame_id='map';msg.header.stamp=self.ros.Time.now()
        msg.pose.position.x,msg.pose.position.y=pose['x'],pose['y']
        msg.pose.orientation.z,msg.pose.orientation.w=math.sin(pose['yaw']/2),math.cos(pose['yaw']/2)
        return msg

    def prepare_staged_goal(self,generation):
        try:
            with self.gate:
                if generation!=self.goal_generation or not self.staged:return
                start,target=dict(self.pose),dict(self.staged.target)
            points=self.request_global_plan(start,target)
            with self.gate:
                if generation!=self.goal_generation or not self.staged or not self.app.control.active_goal:return
                if not self.navigation_ready():raise Rejected('预规划期间导航条件失效，已停止')
                if self.app.workspace and not self.app.workspace.rules.path_allowed(points):raise Rejected('预规划路径触及区域约束，已停止')
                self.staged.configure(points,self.pose,time.monotonic())
                self.check_rotation_space()
                self.path=list(self.staged.route)
                self.update_stage_text()
        except Exception as e:
            with self.gate:
                if generation==self.goal_generation:self.stop('路径预规划失败：'+str(e))

    def cancel_stage_action(self):
        self.phase_generation+=1
        if self.native_action_active:self.action.cancel_goal()
        self.native_action_active=False
        self.cmd_at=0
        self.local_path=[]
        self.local_path_at=None
        self.local_path_not_before=None
        self.vel_pub.publish(self.Twist())

    def send_stage_goal(self,pose):
        from move_base_msgs.msg import MoveBaseGoal
        self.phase_generation+=1
        generation,phase_generation=self.goal_generation,self.phase_generation
        self.cmd_at=0
        self.local_path=[];self.local_path_at=None
        self.local_path_not_before=self.ros.Time.now().to_sec()
        self.native_action_active=True
        goal=MoveBaseGoal();goal.target_pose=self.stamped_pose(pose)
        def done(status,result):
            with self.gate:
                if generation!=self.goal_generation or phase_generation!=self.phase_generation or not self.staged:return
                self.native_action_active=False
                try:
                    detail=self.action.get_goal_status_text() if hasattr(self.action,'get_goal_status_text') else ''
                    self.staged.planner_finished(status,self.pose,time.monotonic(),detail)
                    self.update_stage_text()
                except Rejected as e:self.stop(str(e))
        def active():
            with self.gate:
                if generation==self.goal_generation and phase_generation==self.phase_generation:self.nav_status='active'
        self.action.send_goal(goal,done_cb=done,active_cb=active)

    def update_stage_text(self):
        if not self.staged:return
        snapshot=self.staged.snapshot();self.nav_text=snapshot['text']
        if getattr(self,'planner_diag',{}).get('mode')=='yield_wait':self.nav_text='前方有动态障碍，正在让行等待'
        if self.staged.decision.get('mode','').startswith('escape'):self.nav_text='贴近障碍，正自动向空旷侧调整'
        if self.staged.phase in ('align','final_align'):self.nav_status='active'
        if self.last_stage_phase!=snapshot['phase']:
            self.last_stage_phase=snapshot['phase']
            self.app.event(self.nav_text)

    def cancel(self, owner):
        with self.gate:
            self.app.control.check(owner)
            self.goal_generation += 1
            self.phase_generation += 1
            self.staged = None
            if self.native_action_active:self.action.cancel_goal()
            self.native_action_active=False;self.turn_key=None
            with self.app.control.lock:self.app.control.active_goal = False
            self.vel_pub.publish(self.Twist())
            self.cmd_at = 0
            self.nav_status, self.nav_text = 'cancelled', '导航已取消'
            self.path, self.local_path = [], []
            self.app.event('已取消当前导航任务')

    def stop(self, reason='已停止，重新启用后才能继续'):
        with self.gate:
            self.app.control.stop(reason)
            self.goal_generation += 1
            self.phase_generation += 1
            self.staged = None
            self.native_action_active=False;self.turn_key=None
            if self.ready:
                self.enable_pub.publish(False)
                self.vel_pub.publish(self.Twist())
                if self.planner:
                    self.action.cancel_all_goals()
            self.cmd_at = 0
            self.nav_status, self.nav_text = 'stopped', reason
            self.path, self.local_path = [], []
            self.app.event(reason, 'warning')

    def relocate(self, pose):
        if self.app.workspace and not self.app.workspace.control_view_matches():raise Rejected('请先应用当前预览地图再恢复定位')
        if not self.app.map_meta or self.app.map_meta.get('frame') != 'map':
            raise Rejected('请在 map 坐标系下的点云或导航地图上设置定位')
        if not self.ready or not self.master or '/slam_reloc' not in getattr(self, 'service_names', set()):
            raise Rejected('重定位服务未运行，请先启动 HongTu 定位导航')
        if self.app.control.active_goal:
            raise Rejected('请先停止导航再设置定位')
        if not os.path.isfile(self.app.pcd_path):
            raise Rejected('定位点云不存在')
        if self.reloc_pending:
            raise Rejected('重定位正在处理，请稍候')
        self.stop('正在重定位，行走已关闭')
        self.reloc_pending = True
        self.reloc_ok = False
        self.reloc_started = time.monotonic()
        # Services may block in native SLAM; don't hold HTTP or control locks.
        def request():
            try:
                from fastlio.srv import SlamReLoc
                x, y, heading = pose
                result = self.ros.ServiceProxy('/slam_reloc', SlamReLoc)(self.app.pcd_path, x, y, 0., 0., 0., heading)
                if result.status != 1:
                    raise RuntimeError(result.message)
                self.app.event('定位姿态已提交，等待底层定位确认')
            except Exception as e:
                self.reloc_pending = False
                self.app.event('重定位失败：' + str(e), 'error')
        threading.Thread(target=request, daemon=True).start()

    def check_relocation(self):
        # HongTu's bool response is a success flag, not Galbot's numerical score.
        if self.reloc_pending and time.monotonic() - self.reloc_started > 30:
            self.reloc_pending = False
            self.app.event('重定位等待超时，请重新选取位置', 'error')
            return
        if '/slam_reloc_check' not in getattr(self, 'service_names', set()) or getattr(self, 'checking_reloc', False):
            return
        self.checking_reloc = True
        def check():
            try:
                from fastlio.srv import SlamRelocCheck
                result = self.ros.ServiceProxy('/slam_reloc_check', SlamRelocCheck)(True)
                self.reloc_ok = bool(result.status)
                self.reloc_checked_at = time.monotonic()
                if result.status and self.reloc_pending and time.monotonic() - self.reloc_started > 2:
                    with self.gate:
                        self.reloc_pending = False
                        self.nav_status,self.nav_text='idle','定位已恢复，等待导航目标'
                        with self.app.control.lock:
                            if not self.app.control.enabled:self.app.control.last_reason='定位已恢复；行走保持关闭'
                    self.app.event('底层报告重定位成功')
            except Exception:
                pass
            finally:
                self.checking_reloc = False
        threading.Thread(target=check, daemon=True).start()

    def auto_relocate(self):
        from localization import coarse_candidates,level_scan
        from map_utils import pcd_xyz
        ws=self.app.workspace
        self.live_processing=threading.Lock();self.live_received_at=0
        self.cancel_auto=False
        if not ws or not ws.library.state.get('active') or not ws.matches():raise Rejected('请先应用当前地图')
        if time.monotonic()-self.scan_at>3 or not self.scan:raise Rejected('没有新鲜的雷达扫描，请先启动定位服务')
        if '/slam_reloc' not in getattr(self,'service_names',set()):raise Rejected('定位服务尚未启动')
        self.stop('自动恢复定位，已关闭行走')
        item=ws.library.read(ws.library.state['active']['id'],ws.library.state['active']['version'])
        from tf.transformations import quaternion_matrix
        t=self.tf.lookup_transform('map','body',self.ros.Time(0),self.ros.Duration(1));q=t.transform.rotation
        leveled=level_scan(self.scan,quaternion_matrix([q.x,q.y,q.z,q.w])[:3,:3])
        candidates=coarse_candidates(pcd_xyz(self.app.pcd_path),leveled,item['grid'],self.last_good_pose,item['annotations']['points'])
        for i,candidate in enumerate(candidates):
            if self.app.closing or self.cancel_auto:raise Rejected('自动恢复已停止')
            if ws.job:ws.job['message']='正在验证候选位置 %s/%s'%(i+1,len(candidates))
            self.reloc_pending=False
            self.relocate((candidate['x'],candidate['y'],candidate['yaw']))
            started=time.monotonic();good=0
            while time.monotonic()-started<22:
                if self.cancel_auto:raise Rejected('自动恢复已停止')
                if self.fitness_at>started and self.valid_at>started and self.match_valid:
                    good+=1
                    if good>=3 and self.localized:
                        return dict(self.pose,fitness=self.fitness,quality=self.quality_state()['score'],seed=dict(x=candidate['x'],y=candidate['y'],yaw=candidate['yaw']))
                else:good=0
                time.sleep(.5)
        self.reloc_pending=False;self.reloc_ok=False
        raise Rejected('自动恢复未通过底层 ICP 确认，请在地图上手动指定实际位置')
