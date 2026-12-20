import base64
import copy
import gzip
import json
import math
import os
from pathlib import Path
import signal
import threading
import time
import uuid
from functools import wraps

from control import Rejected, pose_input
from geometry import ZoneRules
from library import Library
from map_utils import align_grid, encode_cloud, grid_png


def changes_snapshot(fn):
    @wraps(fn)
    def changed(self,*args,**kwargs):
        self.invalidate_snapshot()
        try:return fn(self,*args,**kwargs)
        finally:self.invalidate_snapshot()
    return changed


class Workspace:
    def __init__(self,app,root):
        self.app=app;self.library=Library(Path(root)/'maps');self.root=Path(root)
        self._snapshot_cache=None
        self.lock=threading.RLock();self.job=None;self.mode='idle';self.session=None
        self.running_map=None;self.last_live=0;self.live_points=None;self.rules=ZoneRules()
        if not self.library.list() and os.path.isfile(app.pcd_path):self.library.create('原有 HongTu 地图',app.pcd_path,origin='existing')

    def selected(self):return self.library.read(with_grid=False)

    def preview_path(self):
        item=self.selected()
        return item['pcd'] if item else self.app.pcd_path

    def invalidate_snapshot(self):
        with self.lock:
            # Keep the last complete library view while a background mutation
            # is in progress (ZIP extraction also creates temporary manifests).
            if not self.job or self.job['status']!='running':self._snapshot_cache=None

    def library_snapshot(self):
        with self.lock:
            if self._snapshot_cache is None:
                selected=self.selected()
                state=self.library.state
                active=copy.deepcopy(state.get('active'))
                matches=bool(active and selected and active['id']==state['selected'] and active['version']==selected['version'])
                legacy=bool(not active and selected and selected['manifest']['origin']=='existing' and selected['version']==1)
                if selected:
                    selected=dict(manifest=selected['manifest'],version=selected['version'],annotations=selected['annotations'],versions=self.library.versions(selected['manifest']['id']))
                self._snapshot_cache=dict(maps=self.library.list(),selected=selected,active=active,
                                          matches_active=matches,control_view_matches=matches or legacy,legacy_safe=legacy)
            return copy.deepcopy(self._snapshot_cache)

    def matches(self):return self.library_snapshot()['matches_active']

    def legacy_safe(self):return self.library_snapshot()['legacy_safe']

    def control_view_matches(self):return self.library_snapshot()['control_view_matches']

    def snapshot(self):
        result=self.library_snapshot();result.pop('legacy_safe')
        process=self.app.children.get('navigation-stack' if self.mode=='navigation' else 'mapping-stack')
        result.update(mode=self.mode,job=copy.deepcopy(self.job),session=self.session['name'] if self.session else None,
                      process_running=bool(process and process.poll() is None))
        return result

    @changes_snapshot
    def job_start(self,kind,fn):
        with self.lock:
            if self.job and self.job['status']=='running':raise Rejected('另一个地图操作正在执行，请稍候')
            self.library_snapshot()
            self.job=dict(id=uuid.uuid4().hex,type=kind,status='running',message='处理中',started=time.time())
            def run():
                try:
                    result=fn()
                    with self.lock:
                        self.job.update(status='done',message='操作完成',result=result,finished=time.time())
                        self.invalidate_snapshot()
                    self.app.event(kind+'：完成')
                except Exception as e:
                    with self.lock:
                        self.job.update(status='failed',message=str(e),finished=time.time())
                        self.invalidate_snapshot()
                    self.app.event(kind+'：'+str(e),'error')
                finally:self.invalidate_snapshot()
            threading.Thread(target=run,daemon=True).start()
            return dict(job=self.job['id'])

    def idle_motion(self,reason):
        self.app.bridge.stop(reason)

    def stop_owned(self,name):
        p=self.app.children.get(name)
        if p and p.poll() is None:
            os.killpg(p.pid,signal.SIGINT)
            try:p.wait(timeout=10)
            except Exception:
                os.killpg(p.pid,signal.SIGTERM)
                try:p.wait(timeout=3)
                except Exception:os.killpg(p.pid,signal.SIGKILL)
        if name=='navigation-stack' and p is not None:
            try:self.app.bridge.ros.delete_param('/hongtu_web/map_pose_convention')
            except Exception:pass

    def require_ros(self):
        if not self.app.bridge.ready or not self.app.bridge.master:raise Rejected('请先连接 ROS')

    def no_external_stack(self):
        nodes=getattr(self.app.bridge,'nodes',set())
        managed=any(p and p.poll() is None for n,p in self.app.children.items() if n in ('mapping-stack','navigation-stack'))
        if not managed and nodes.intersection({'/map_builder_node','/localizer_node','/move_base','/livox_lidar_publisher2'}):raise Rejected('检测到外部启动的导航或雷达，请先在原终端退出，以免重复启动')

    @changes_snapshot
    def mapping_start(self,name):
        self.require_ros();self.no_external_stack();self.idle_motion('进入建图，已关闭行走')
        self.stop_owned('navigation-stack');self.stop_owned('mapping-stack')
        path=self.root/'sessions'/uuid.uuid4().hex;path.mkdir(parents=True)
        self.session=dict(name=str(name or '新建地图')[:80],directory=str(path));self.mode='mapping';self.live_points=None
        self.app.bridge.base_grid=None
        with self.app.lock:self.app.map_meta=None;self.app.cells=[]
        self.app.start_process('mapping-stack',['/opt/ros/noetic/bin/roslaunch',str(Path(__file__).parent/'launch/mapping_web.launch'),'session_dir:='+str(path)])
        time.sleep(1)
        p=self.app.children['mapping-stack']
        if p.poll() is not None:self.mode='idle';raise Rejected('建图进程启动失败，请查看服务日志')
        return dict(session=self.session['name'])

    @changes_snapshot
    def stop_stack(self):
        self.idle_motion('已停止建图/导航服务，行走关闭')
        self.stop_owned('mapping-stack');self.stop_owned('navigation-stack');self.mode='idle';self.running_map=None
        with self.app.lock:self.app.map_meta=None;self.app.map_png=None;self.app.cells=[]
        self.app.invalidate_preview()

    def cloud(self,points,frame):
        if self.mode!='mapping' or frame!='map' or not points:return
        self.live_points=points;self.last_live=time.monotonic()
        meta,data=encode_cloud(points,frame,'live_mapping')
        with self.app.lock:
            self.app.cloud_version+=1;meta['version']=self.app.cloud_version
            self.app.cloud_meta,self.app.cloud_data=meta,gzip.compress(data,compresslevel=2)

    def grid_for_save(self):
        b=self.app.bridge
        with self.app.lock:
            raw=copy.deepcopy(getattr(b,'base_grid',None))
        if not raw:raise Rejected('尚未收到建图栅格，请等待雷达数据后再保存')
        frame=raw['meta']['frame']
        if frame=='map':return align_grid(raw)
        try:
            t=b.tf.lookup_transform('map',frame,b.ros.Time(0),b.ros.Duration(1))
            q=t.transform.rotation
            roll=math.atan2(2*(q.w*q.x+q.y*q.z),1-2*(q.x*q.x+q.y*q.y))
            pitch=math.asin(max(-1,min(1,2*(q.w*q.y-q.z*q.x))))
            if abs(roll)>.1 or abs(pitch)>.1:raise Rejected('地图倾斜超过二维导航允许范围，请先校正建图姿态')
            heading=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            return align_grid(raw,t.transform.translation.x,t.transform.translation.y,heading)
        except Rejected:raise
        except Exception as e:raise Rejected('缺少栅格与点云的坐标变换，无法保存可导航地图：'+str(e))

    @changes_snapshot
    def mapping_save(self):
        self.require_ros()
        if self.mode!='mapping' or not self.session:raise Rejected('当前没有网页建图会话')
        if time.monotonic()-self.last_live>5:raise Rejected('实时建图点云已中断，不能保存')
        grid=self.grid_for_save();path=Path(self.session['directory'])/'checkpoint.pcd'
        from fastlio.srv import SaveMap
        result=self.app.bridge.ros.ServiceProxy('/save_map',SaveMap)(str(path),.05)
        if result.status!=1 or not path.exists():raise Rejected('底层保存点云失败：'+result.message)
        name=self.session['name'];self.stop_owned('mapping-stack');self.mode='idle'
        with self.app.lock:self.app.map_meta=None;self.app.map_png=None;self.app.cells=[]
        result=self.library.create(name,path,grid,origin='web_mapping');self.session=None
        self.app.invalidate_preview();return result

    @changes_snapshot
    def apply(self,id,confirmed=False):
        self.require_ros();item=self.library.read(id)
        if not item['grid']:raise Rejected('本地图没有二维通行栅格，需完成建图或导入配套地图')
        if confirmed is not True:raise Rejected('请确认地图与现场一致后应用')
        self.no_external_stack();self.idle_motion('正在应用地图，已关闭行走')
        self.stop_owned('mapping-stack');self.stop_owned('navigation-stack')
        self.library.select(id);self.library.active(id,item['version']);self.app.pcd_path=item['pcd']
        self.rules=ZoneRules(item['annotations']['zones']);self.app.bridge.set_grid(item['grid'],self.rules)
        self.mode='navigation';self.running_map=dict(id=id,version=item['version']);self.app.bridge.reloc_ok=False
        self.app.bridge.last_good_pose=None;self.app.bridge.fitness_at=0;self.app.bridge.valid_at=0
        self.app.start_process('navigation-stack',['/opt/ros/noetic/bin/roslaunch',str(Path(__file__).parent/'launch/navigation_managed.launch')])
        self.app.invalidate_preview();time.sleep(1)
        if self.app.children['navigation-stack'].poll() is not None:self.mode='idle';raise Rejected('导航进程启动失败，查看服务日志')
        return dict(applied=id,version=item['version'],localization_required=True)

    @changes_snapshot
    def annotations(self,id,kind,data):
        old=self.library.manifest(id);active=self.library.state.get('active')
        if kind=='points' and data.get('use_current'):
            b=self.app.bridge
            if not self.matches() or not b.localized or not b.pose or time.monotonic()-b.pose_at>1.5:raise Rejected('当前地图尚未应用或没有有效实时位姿')
            data=dict(data,x=b.pose['x'],y=b.pose['y'],yaw=b.pose['yaw'])
        if kind=='zones':self.idle_motion('区域约束更新，已关闭行走')
        result=self.library.annotate(id,kind,data,data.get('version'))
        if active and active==dict(id=id,version=old['version']):
            item=self.library.read(id);self.library.active(id,item['version']);self.app.pcd_path=item['pcd']
            self.rules=ZoneRules(item['annotations']['zones'])
            if kind=='zones' and item['grid']:self.app.bridge.set_grid(item['grid'],self.rules)
        self.app.invalidate_preview();return result

    @changes_snapshot
    def route(self,route,data):
        lib=self.library;id=data.get('map_id') or lib.state['selected']
        if route=='/api/library/select':
            lib.select(id);self.app.invalidate_preview();return {}
        if route=='/api/library/import':
            try:raw=base64.b64decode(data.get('data',''),validate=True)
            except Exception:raise Rejected('文件编码无效')
            def importing():
                if data.get('format')=='pcd':
                    path=self.root/('import-'+uuid.uuid4().hex+'.pcd');path.write_bytes(raw)
                    try:result=lib.create(data.get('name','导入点云'),path,origin='imported_pcd')
                    finally:path.unlink()
                else:result=lib.import_zip(raw)
                self.app.invalidate_preview();return result
            return self.job_start('导入地图',importing)
        if route=='/api/library/apply':return self.job_start('应用地图',lambda:self.apply(id,data.get('confirmed')))
        if route=='/api/library/trash':lib.trash(id);self.app.invalidate_preview();return {}
        if route=='/api/library/restore':return self.job_start('恢复历史版本',lambda:lib.restore(id,int(data['revision'])))
        if route=='/api/annotations/points':return self.annotations(id,'points',data)
        if route=='/api/annotations/zones':return self.annotations(id,'zones',data)
        if route=='/api/edit/preview':return self.job_start('预览编辑',lambda:lib.preview_edit(id,data))
        if route in ('/api/edit/save','/api/edit/apply'):
            self.idle_motion('编辑地图，已关闭行走')
            def edit():
                result=lib.edit(id,data);self.app.invalidate_preview();return result
            return self.job_start('保存编辑版本',edit)
        if route=='/api/mapping/start':return self.job_start('开始建图',lambda:self.mapping_start(data.get('name')))
        if route=='/api/mapping/save':return self.job_start('保存建图',self.mapping_save)
        if route=='/api/stack/stop':return self.job_start('停止服务',self.stop_stack)
        if route=='/api/localization/auto':return self.job_start('自动恢复定位',self.app.bridge.auto_relocate)
        if route=='/api/localization/watch':
            enabled=data.get('enabled') is True
            if enabled and not self.app.bridge.auto_watch:self.app.bridge.auto_attempts=0;self.app.bridge.auto_last_attempt=0
            self.app.bridge.auto_watch=enabled;return {}
        if route=='/api/waypoint/go':
            if not self.matches():raise Rejected('请先应用当前点位所属的地图')
            point=next((p for p in self.selected()['annotations']['points'] if p['id']==data.get('id')),None)
            if not point:raise Rejected('点位不存在')
            self.app.bridge.goal(data.get('owner'),pose_input(point),data.get('arrival_radius'));return {}
        raise Rejected('未知地图操作')
