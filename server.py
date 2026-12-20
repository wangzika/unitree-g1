#!/usr/bin/env python3
import argparse
import collections
import gzip
import json
import logging
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit,parse_qs

from control import Control, Rejected, pose_input
from map_utils import preview_pcd, pcd_xyz, encode_cloud, grid_png, footprint_grid_issue, occupied_cells
from ros_bridge import Bridge, master_state
from workspace import Workspace
from staged_navigation import POSITION_TOLERANCE, MIN_ARRIVAL_RADIUS, MAX_ARRIVAL_RADIUS

ROOT = Path(__file__).resolve().parent


class App:
    def __init__(self, args):
        self.args = args
        self.lock, self.process_lock = threading.RLock(), threading.Lock()
        self.control = Control()
        self.closing = False
        self.map_meta, self.map_png, self.cells = None, None, []
        self.map_version, self.map_at = 0, 0
        self.cloud_meta, self.cloud_data, self.cloud_version = None, None, 0
        self.live_obstacle_meta,self.live_obstacle_data=None,None
        self.live_obstacle_version,self.live_obstacle_at=0,0
        self.view_meta,self.view_png=None,None
        self.preview_generation=0
        self.pcd_path = os.path.abspath(os.path.expanduser(args.pcd))
        self.target = None
        self.events = collections.deque(maxlen=40)
        self.children = {}
        self.workspace=None if args.demo else Workspace(self,args.data_dir)
        if self.workspace and self.workspace.library.state.get('active'):
            a=self.workspace.library.state['active'];self.pcd_path=str(self.workspace.library.path(a['id'],a['version'])/'map.pcd')
        self.event('控制台已启动，默认关闭行走')
        self.bridge = Bridge(self) if not args.demo else None
        if args.demo:
            from demo import setup
            setup(self)
        else:
            threading.Thread(target=self.load_preview, daemon=True).start()

    def event(self, text, level='info'):
        with self.lock:
            self.events.appendleft(dict(time=time.time(), text=text, level=level))
        logging.info('%s: %s', level, text)

    def load_preview(self):
        signature, last_error = None, None
        while not self.closing:
            try:
                if self.workspace and self.workspace.mode=='mapping':
                    time.sleep(.5)
                    continue
                path=self.workspace.preview_path() if self.workspace else self.pcd_path
                stat = os.stat(path)
                current = (path,stat.st_mtime_ns, stat.st_size,self.preview_generation)
                if current != signature:
                    points = pcd_xyz(path)
                    cloud_meta, cloud = encode_cloud(points)
                    meta, png = preview_pcd(path, points)
                    selected=self.workspace.library.read() if self.workspace else None
                    if selected:cloud_meta.update(map_id=selected['manifest']['id'],map_version=selected['version'])
                    if selected and selected['grid']:
                        meta=selected['grid']['meta'];png=grid_png(meta['width'],meta['height'],selected['grid']['cells'])
                    compressed = gzip.compress(cloud, compresslevel=3)
                    after = os.stat(path)
                    if current != (path,after.st_mtime_ns,after.st_size,self.preview_generation):
                        time.sleep(.5)
                        continue
                    with self.lock:
                        self.cloud_version += 1
                        cloud_meta['version'] = self.cloud_version
                        self.cloud_meta, self.cloud_data = cloud_meta, compressed
                        self.view_meta,self.view_png=meta,png
                        self.map_version+=1
                    signature, last_error = current, None
                    self.event('已加载三维点云：%s 个点；导航通行性仍由栅格判定' % len(points))
            except Exception as e:
                if str(e) != last_error:
                    self.event('暂无点云数据：' + str(e), 'warning')
                    last_error = str(e)
            for _ in range(20):
                if self.closing:
                    return
                time.sleep(.1)

    def invalidate_preview(self):
        with self.lock:self.preview_generation+=1

    def display_live(self):
        return bool(self.workspace and (self.workspace.mode=='mapping' or (self.workspace.matches() and self.workspace.mode=='navigation') or (self.workspace.legacy_safe() and self.map_meta and self.map_meta.get('source')=='occupancy')))

    def obstacles(self,version=None):
        with self.lock:
            if version is not None and version!=str(self.map_version):raise Rejected('地图已更新，请重新加载障碍格')
            meta=self.map_meta
            if not meta or meta.get('frame')!='map' or not self.cells:return None
            cached=getattr(self,'_obstacle_cache',None)
            if cached is None or cached['version']!=self.map_version:
                cached=dict(occupied_cells(meta,self.cells),version=self.map_version)
                self._obstacle_cache=cached
            return cached

    def live_obstacles(self):
        """Caller holds app.lock; only metadata enters the polled state."""
        meta=getattr(self,'live_obstacle_meta',None)
        age=time.monotonic()-getattr(self,'live_obstacle_at',0)
        return dict(meta,age=age) if meta and 0<=age<1.5 else None

    def footprint_status(self,pose):
        if (not pose or pose.get('frame')!='map'
                or not all(isinstance(pose.get(k),(int,float)) and math.isfinite(pose[k]) for k in ('x','y','yaw'))):return None
        static=None;local=None;boundary=None
        with self.lock:
            if self.map_meta and self.map_meta.get('frame')=='map' and self.cells:
                static=footprint_grid_issue(self.map_meta,self.cells,pose['x'],pose['y'])
                boundary=footprint_grid_issue(self.map_meta,self.cells,pose['x'],pose['y'],occupied_threshold=101)
                if boundary:static=boundary
        turn_map=getattr(self.bridge,'turn_map',None)
        if turn_map:local=turn_map.footprint_issue(pose)
        source='both' if static and local else 'static' if static else 'local' if local else None
        names={'static':'静态保存地图','local':'实时三维避障地图（雷达）','both':'静态保存地图与实时三维避障地图'}
        details=[]
        for name,issue in (('静态保存地图',static),('实时三维避障地图（雷达）',local)):
            if issue:details.append('%s格 [%s, %s]（%s）'%(name,*issue['cell'],issue['kind']))
        text=names[source]+'足迹受阻：'+'；'.join(details) if source else '当前足迹未检测到地图冲突'
        live_clear=bool(turn_map and turn_map.fresh() and local is None)
        blocking=not live_clear or bool(static and static['kind'] in ('unknown','outside'))
        if not turn_map or not turn_map.fresh():text+='；实时三维避障地图缺失或过期，禁止启动导航'
        if static and static['kind']=='occupied' and live_clear:text+='；实时三维净空，静态旧占用格仅供核对'
        return dict(blocking=blocking,live_clear=live_clear,clear=source is None,source=source,issue=static or local,static_issue=static,local_issue=local,text=text)

    def state(self):
        now, b = time.monotonic(), self.bridge
        workspace=self.workspace.snapshot() if self.workspace else None
        display_live=self.display_live()
        staged=getattr(b,'staged',None)
        with self.control.lock:
            c = self.control
            control = dict(enabled=c.enabled, stopped=c.stopped, owner=c.owner, active_goal=c.active_goal, reason=c.last_reason,
                           heartbeat_age=max(0,time.monotonic()-c.heartbeat_at) if c.enabled else None,
                           heartbeat_max_gap=c.heartbeat_max_gap, heartbeat_count=c.heartbeat_count,heartbeat_last_gap=c.heartbeat_last_gap,
                           heartbeat_lock_wait=c.heartbeat_lock_wait,heartbeat_max_lock_wait=c.heartbeat_max_lock_wait,
                           heartbeat_client=dict(c.heartbeat_client))
        with self.lock:
            mapping=bool(self.workspace and self.workspace.mode=='mapping')
            pose = b.pose if b and now - b.pose_at < 1.5 and (mapping or b.localized or (b.pose and b.pose['frame'] != 'map')) else None
            checks = dict(ros=bool(b and b.master and b.ready), map=bool(self.map_meta and self.map_meta.get('navigable')),
                          localization=bool(b and b.localized), planner=bool(b and b.planner),
                          adapter=bool(b and b.adapter and not b.adapter_error), lidar=bool(b and now - b.lidar_at < 2),
                          collision_map=bool(b and getattr(b,'turn_map',None) and b.turn_map.fresh()),
                          legacy_controller=bool(b and b.legacy_controller))
            return dict(demo=self.args.demo, robot='宇树 G1', address='192.168.0.108', map=self.map_meta if display_live else self.view_meta or self.map_meta,
                        map_version=self.map_version, cloud=self.cloud_meta, pose=pose, path=b.path if b else [], local_path=b.local_path if b else [],
                        target=self.target, checks=checks, navigation_ready=bool(b and b.navigation_ready()),
                        navigation=dict(status=b.nav_status if b else 'idle', text=b.nav_text if b else '演示环境',
                                        stage=staged.snapshot() if staged else None,mode='staged_forward',
                                        live_obstacles_3d=self.live_obstacles(),
                                        dynamic_obstacles=b.dynamic_tracker.snapshot(time.monotonic()) if b and getattr(b,'dynamic_tracker',None) else [],
                                        footprint_status=self.footprint_status(pose),
                                        local_obstacles=b.turn_map.obstacles() if b and getattr(b,'turn_map',None) else None,
                                        rotation_controller='continuous_yaw',
                                        turn_collision_map=b.turn_map.snapshot() if b and getattr(b,'turn_map',None) else None,
                                        rotation_space=self.workspace.rules.rotation_space(pose) if pose and self.workspace and self.workspace.mode=='navigation' else None,
                                        arrival_radius=dict(default=POSITION_TOLERANCE,min=MIN_ARRIVAL_RADIUS,max=MAX_ARRIVAL_RADIUS)),
                        control=control,
                        relocating=bool(b and b.reloc_pending), events=list(self.events), server_time=time.time(),
                        error=b.error if b and not b.master else None,workspace=workspace,quality=b.quality_state() if b and not self.args.demo else None)

    def start_process(self, name, command, env=None):
        with self.process_lock:
            p = self.children.get(name)
            if p and p.poll() is None:
                return
            logs = ROOT / 'runtime'
            logs.mkdir(exist_ok=True)
            with open(logs / (name + '.log'), 'ab') as f:
                p = subprocess.Popen(command, cwd=str(ROOT), stdout=f, stderr=subprocess.STDOUT,
                                     stdin=subprocess.DEVNULL, env=env, start_new_session=True)
            self.children[name] = p
            self.event(name + ' 启动请求已提交')

    def command(self, route, data):
        if self.args.demo:
            raise Rejected('演示模式只展示交互，不连接或控制机器人')
        b, owner = self.bridge, data.get('owner')
        if route.startswith(('/api/library/','/api/annotations/','/api/edit/','/api/mapping/','/api/stack/','/api/localization/','/api/waypoint/')):
            return self.workspace.route(route,data)
        if route == '/api/ros/start':
            uri = urlsplit(os.environ.get('ROS_MASTER_URI', 'http://127.0.0.1:11311'))
            if uri.hostname not in ('127.0.0.1', 'localhost'):
                raise Rejected('ROS_MASTER_URI 指向外部主机，请在该主机启动 ROS')
            try:
                master_state()
            except Exception:
                self.start_process('roscore', ['/opt/ros/noetic/bin/roscore', '-p', str(uri.port or 11311)])
        elif route == '/api/adapter/start':
            if not b.ready or not b.master:
                raise Rejected('请先连接 ROS')
            if b.legacy_controller:
                raise Rejected('检测到原有运控程序，请先在原终端退出 g1_control.py')
            if b.adapter:
                return
            python = os.path.expanduser(self.args.sdk_python)
            if not os.path.isfile(python):
                raise Rejected('宇树 SDK Python 环境不存在')
            self.start_process('motion-adapter', [python, str(ROOT / 'safe_controller.py'), self.args.interface])
        elif route == '/api/arm':
            b.arm(owner, data.get('confirmed'))
        elif route == '/api/heartbeat':
            self.control.beat(owner,diagnostics=data.get('diagnostics'))
        elif route == '/api/goal':
            b.goal(owner, pose_input(data),data.get('arrival_radius'))
        elif route == '/api/relocate':
            b.relocate(pose_input(data))
        elif route == '/api/cancel':
            b.cancel(owner)
        elif route == '/api/stop':
            b.cancel_auto=True
            b.stop()
        else:
            raise Rejected('未知操作')

    def close(self):
        if self.closing:
            return
        if self.bridge and not self.args.demo:
            self.bridge.stop('网页服务关闭，已停止')
        self.closing = True
        for p in list(self.children.values()):
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)


def handler(app):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, fmt, *args):
            if not args or '/api/state' not in str(args[0]):
                logging.info(fmt, *args)

        def response_headers(self, status, kind, length=None, encoding=None, live_version=None):
            self.send_response(status)
            self.send_header('Content-Type', kind)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('X-Frame-Options', 'DENY')
            self.send_header('Content-Security-Policy', "default-src 'self'; script-src 'self'; style-src 'self'; img-src 'self' data:; connect-src 'self'; worker-src 'self'; frame-ancestors 'none'")
            if live_version is not None:self.send_header('X-Live-Version',str(live_version))
            if length is not None:
                self.send_header('Content-Length', str(length))
            if encoding:
                self.send_header('Content-Encoding', encoding)
            self.end_headers()

        def send_json(self, status, value):
            body = json.dumps(value, ensure_ascii=False, allow_nan=False).encode()
            self.response_headers(status, 'application/json; charset=utf-8', len(body))
            self.wfile.write(body)

        def valid_host(self):
            host = urlsplit('http://' + self.headers.get('Host', '')).hostname
            return host in app.args.allowed_host

        def do_GET(self):
            if not self.valid_host():
                return self.send_json(403, dict(error='Host not allowed'))
            route = urlsplit(self.path).path
            if route == '/api/state':
                return self.send_json(200, app.state())
            if route=='/api/obstacles.json':
                version=parse_qs(urlsplit(self.path).query).get('v',[None])[0]
                try:
                    result=app.obstacles(version)
                    return self.send_json(200,result) if result is not None else self.send_json(404,dict(error='暂无静态障碍地图'))
                except Rejected as e:return self.send_json(409,dict(error=str(e)))
            if route=='/api/library/export':
                if not app.workspace:return self.send_json(409,dict(error='演示模式不支持导出'))
                id=parse_qs(urlsplit(self.path).query).get('id',[None])[0]
                try:
                    body=app.workspace.library.export(id)
                    self.send_response(200);self.send_header('Content-Type','application/zip');self.send_header('Content-Length',str(len(body)));self.send_header('Content-Disposition','attachment; filename="map-'+id+'.zip"');self.end_headers();self.wfile.write(body)
                except Rejected as e:self.send_json(409,dict(error=str(e)))
                return
            if route == '/api/live_obstacles.bin':
                with app.lock:
                    meta=app.live_obstacles()
                    cloud=getattr(app,'live_obstacle_data',None)
                if meta is None or cloud is None:
                    return self.send_json(404,dict(error='暂无新鲜实时三维障碍点云'))
                version=parse_qs(urlsplit(self.path).query).get('v',[None])[0]
                if version is not None and version!=str(meta['version']):
                    return self.send_json(409,dict(error='实时点云已更新，请重新加载'))
                self.response_headers(200,'application/octet-stream',len(cloud),live_version=meta['version'])
                self.wfile.write(cloud)
                return
            if route == '/api/cloud.bin':
                with app.lock:
                    cloud = app.cloud_data
                    version = app.cloud_version
                if not cloud:
                    return self.send_json(404, dict(error='暂无三维点云'))
                query = urlsplit(self.path).query
                if query and query != 'v=' + str(version):
                    return self.send_json(409, dict(error='点云已更新，请重新加载'))
                self.response_headers(200, 'application/octet-stream', len(cloud), encoding='gzip')
                self.wfile.write(cloud)
                return
            if route == '/api/map.png':
                live=app.display_live()
                with app.lock:
                    png = app.map_png if live else app.view_png or app.map_png
                if not png:
                    return self.send_json(404, dict(error='暂无地图'))
                self.response_headers(200, 'image/png', len(png))
                self.wfile.write(png)
                return
            files = {'/': 'index.html', '/app.js': 'app.js', '/heartbeat-worker.js':'heartbeat-worker.js', '/manager.js':'manager.js', '/pointcloud3d.js': 'pointcloud3d.js', '/style.css': 'style.css'}
            if route not in files:
                return self.send_json(404, dict(error='Not found'))
            file = ROOT / 'static' / files[route]
            body = file.read_bytes()
            kind = {'.html': 'text/html', '.js': 'application/javascript', '.css': 'text/css'}[file.suffix]
            self.response_headers(200, kind + '; charset=utf-8', len(body))
            self.wfile.write(body)

        def do_POST(self):
            try:
                if not self.valid_host():
                    return self.send_json(403, dict(error='Host not allowed'))
                origin = self.headers.get('Origin')
                if origin and urlsplit(origin).netloc != self.headers.get('Host'):
                    return self.send_json(403, dict(error='跨站控制请求被拒绝'))
                if self.headers.get('X-Hongtu-Client') != 'web-v1' or self.headers.get('Content-Type', '').split(';')[0] != 'application/json':
                    return self.send_json(403, dict(error='无效的控制请求'))
                length = int(self.headers.get('Content-Length', '0'))
                limit=70000000 if urlsplit(self.path).path=='/api/library/import' else 65536
                if not 0 < length <= limit:
                    return self.send_json(400, dict(error='请求长度无效'))
                data = json.loads(self.rfile.read(length))
                if not isinstance(data, dict):
                    raise ValueError('Expected object')
                result=app.command(urlsplit(self.path).path, data)
                return self.send_json(200, dict(ok=True,**(result or {})))
            except Rejected as e:
                return self.send_json(409, dict(error=str(e)))
            except (ValueError, TypeError) as e:
                return self.send_json(400, dict(error='请求格式无效'))
            except Exception as e:
                logging.exception('Command failed')
                return self.send_json(503, dict(error='操作失败：' + str(e)))
    return Handler


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=8088)
    default_pcd = str(ROOT / 'ros_ws/src/fastlio2/PCD/map.pcd') if (ROOT / 'ros_ws/src/fastlio2/PCD/map.pcd').exists() else '~/HongTu/G1Nav2D/src/fastlio2/PCD/map.pcd'
    default_sdk = str(ROOT / '.venv-sdk/bin/python') if (ROOT / '.venv-sdk/bin/python').exists() else '~/HongTu/.venv-sdk/bin/python'
    parser.add_argument('--pcd', default=default_pcd)
    parser.add_argument('--interface', default='eth0')
    parser.add_argument('--sdk-python', default=default_sdk)
    parser.add_argument('--allowed-host', action='append', default=['127.0.0.1', 'localhost', '192.168.0.108', '192.168.123.164', socket.gethostname()])
    parser.add_argument('--demo', action='store_true')
    parser.add_argument('--data-dir',default=str(ROOT/'runtime/library'))
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(message)s')
    app = App(args)
    server = ThreadingHTTPServer((args.host, args.port), handler(app))
    server.daemon_threads = True
    def stop(signum, frame):
        app.close()
        threading.Thread(target=server.shutdown, daemon=True).start()
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    print('HongTu navigation console: http://%s:%s' % (args.host, args.port), flush=True)
    try:
        server.serve_forever()
    finally:
        app.close()
        server.server_close()


if __name__ == '__main__':
    main()
