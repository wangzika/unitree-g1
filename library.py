"""Versioned map library. Immutable revisions, atomic metadata, recoverable trash."""
import base64
import copy
import io
import json
import math
import os
from pathlib import Path
import shutil
import struct
import threading
import time
import uuid
import zipfile

from control import Rejected, pose_input
from geometry import finite, inside, polygon, zone_input
from map_utils import pcd_xyz, world_cell, grid_png, estimate_ground_z


def atomic_json(path,value):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    temp=path.with_suffix('.tmp-'+uuid.uuid4().hex)
    temp.write_text(json.dumps(value,ensure_ascii=False,allow_nan=False,indent=2))
    os.replace(str(temp),str(path))


def write_pcd(path,points):
    if not points:raise Rejected('修改后地图为空，请缩小编辑范围')
    header=('VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH %d\nHEIGHT 1\nPOINTS %d\nDATA binary\n'%(len(points),len(points))).encode()
    with open(path,'wb') as f:
        f.write(header)
        for p in points:f.write(struct.pack('<4f',*p,0.))


def write_grid(directory,grid):
    meta,cells=grid['meta'],grid['cells'];w,h=meta['width'],meta['height']
    if not w or not h or len(cells)!=w*h or len(cells)>4000000:raise Rejected('二维地图尺寸无效')
    if any(not isinstance(v,int) or v < -1 or v > 100 for v in cells):raise Rejected('二维地图占用值无效')
    finite(meta['resolution'],.01,1)
    for k in ('x','y','yaw'):finite(meta['origin'].get(k,0))
    atomic_json(directory/'grid.json',grid)
    pixels=bytearray(205 if v<0 else (0 if v>=65 else 254) for y in range(h-1,-1,-1) for v in cells[y*w:(y+1)*w])
    (directory/'map.pgm').write_bytes(('P5\n%d %d\n255\n'%(w,h)).encode()+pixels)
    o=meta['origin']
    (directory/'map.yaml').write_text('image: map.pgm\nresolution: %s\norigin: [%s, %s, %s]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n'%(meta['resolution'],o['x'],o['y'],o.get('yaw',0)))


def obstacle_projection(points,ground_z=None,data=None):
    data=data or {}
    ground_z=estimate_ground_z(points) if ground_z is None else ground_z
    low,high=(-.1,.15) if ground_z is None else (ground_z+.20,ground_z+1.40)
    explicit=any(k in data for k in ('obstacle_min_z','obstacle_max_z'))
    low=finite(data.get('obstacle_min_z',low));high=finite(data.get('obstacle_max_z',high))
    if low>high:raise Rejected('障碍投影最低高度必须小于或等于最高高度')
    minimum=data.get('obstacle_min_points',2 if ground_z is not None or len(points)>=1000 else 1)
    if type(minimum) is not int or not 1<=minimum<=20:raise Rejected('障碍最少点数须为 1～20 的整数')
    return dict(min_z=low,max_z=high,ground_z=ground_z,
                mode='manual' if explicit else 'ground_relative' if ground_z is not None else 'legacy',min_points=minimum)


class Library:
    def __init__(self,root):
        self.root=Path(root);self.root.mkdir(parents=True,exist_ok=True);self.lock=threading.RLock()
        state=self.root/'state.json'
        self.state=json.loads(state.read_text()) if state.exists() else dict(selected=None,active=None)

    def path(self,id,version=None):
        if not isinstance(id,str) or len(id)!=32 or any(c not in '0123456789abcdef' for c in id):raise Rejected('地图 ID 无效')
        folder=self.root/id
        if not (folder/'manifest.json').is_file():raise Rejected('地图不存在')
        m=json.loads((folder/'manifest.json').read_text())
        return folder/('v%04d'%(m['version'] if version is None else int(version)))

    def manifest(self,id):
        self.path(id)
        return json.loads((self.root/id/'manifest.json').read_text())

    def read(self,id=None,version=None,with_grid=True):
        with self.lock:
            id=id or self.state['selected']
            if not id:return None
            m=self.manifest(id);folder=self.path(id,version)
            if not folder.is_dir():raise Rejected('地图版本不存在')
            a=json.loads((folder/'annotations.json').read_text())
            g=json.loads((folder/'grid.json').read_text()) if with_grid and (folder/'grid.json').exists() else None
            return dict(manifest=m,version=int(folder.name[1:]),annotations=a,grid=g,directory=str(folder),pcd=str(folder/'map.pcd'))

    def list(self):
        with self.lock:
            result=[]
            for file in self.root.glob('*/manifest.json'):
                m=json.loads(file.read_text())
                if not m.get('trashed'):result.append(m)
            return sorted(result,key=lambda m:m['updated'],reverse=True)

    def select(self,id):
        with self.lock:
            m=self.manifest(id)
            if m.get('trashed'):raise Rejected('地图已移入回收站')
            self.state['selected']=id;atomic_json(self.root/'state.json',self.state)

    def active(self,id,version):
        with self.lock:
            self.path(id,version)
            self.state['active']=dict(id=id,version=version);atomic_json(self.root/'state.json',self.state)

    def create(self,name,pcd,grid=None,annotations=None,origin='created'):
        name=str(name).strip()
        if not name or len(name)>80:raise Rejected('地图名称为必填项，最多 80 字')
        # Parse before committing. Invalid or empty PCD must not enter the library.
        points=pcd_xyz(pcd)
        if not points:raise Rejected('点云地图为空')
        with self.lock:
            id=uuid.uuid4().hex;folder=self.root/id/'v0001';folder.mkdir(parents=True)
            shutil.copy2(pcd,folder/'map.pcd')
            atomic_json(folder/'annotations.json',annotations or dict(points=[],zones=[]))
            if grid:write_grid(folder,grid)
            m=dict(id=id,name=name,version=1,created=time.time(),updated=time.time(),origin=origin,points=len(points),has_grid=bool(grid),trashed=False)
            projection=obstacle_projection(points)
            m.update(ground_z=projection['ground_z'],obstacle_projection=projection)
            atomic_json(folder/'revision.json',dict(version=1,time=time.time(),reason='创建地图',ground_z=m['ground_z'],obstacle_projection=projection))
            atomic_json(self.root/id/'manifest.json',m)
            self.select(id)
            return m

    def revise(self,id,reason,mutator,expected=None):
        with self.lock:
            m=self.manifest(id)
            if expected is not None and int(expected)!=m['version']:raise Rejected('地图已被其他操作更新，请刷新后重试')
            old=self.path(id);version=m['version']+1;new=self.root/id/('v%04d'%version)
            if new.exists():shutil.rmtree(new)
            shutil.copytree(old,new)
            try:
                metadata=mutator(new) or {}
                m.update(metadata)
                m.update(version=version,updated=time.time(),has_grid=(new/'grid.json').exists(),points=len(pcd_xyz(new/'map.pcd')))
                atomic_json(new/'revision.json',dict(version=version,time=time.time(),reason=reason,
                    **{k:m[k] for k in ('ground_z','obstacle_projection') if k in m}))
                atomic_json(self.root/id/'manifest.json',m)
            except Exception:
                shutil.rmtree(new)
                raise
            return m

    def annotate(self,id,kind,data,expected=None):
        def update(folder):
            a=json.loads((folder/'annotations.json').read_text());items=a[kind];item_id=data.get('id') or uuid.uuid4().hex
            if data.get('delete'):
                a[kind]=[item for item in items if item['id']!=item_id]
            else:
                if kind=='points':
                    x,y,yaw=pose_input(data);name=str(data.get('name','')).strip()
                    if not name or len(name)>80:raise Rejected('请填写点位名称（最多 80 字）')
                    point_type=data.get('type','waypoint')
                    if point_type not in ('waypoint','pickup','dropoff','charging'):raise Rejected('点位类型无效')
                    item=dict(id=item_id,name=name,type=point_type,x=x,y=y,yaw=yaw)
                else:item=dict(id=item_id,**zone_input(data))
                a[kind]=[old for old in items if old['id']!=item_id]+[item]
            atomic_json(folder/'annotations.json',a)
        if kind not in ('points','zones'):raise Rejected('标注类型无效')
        return self.revise(id,'更新'+('点位' if kind=='points' else '区域'),update,expected)

    def edit(self,id,data):
        vertices=polygon(data.get('vertices'));low=finite(data.get('min_z',-1000));high=finite(data.get('max_z',1000))
        if low>high:raise Rejected('最低高度必须小于最高高度')
        mode=data.get('mode')
        if mode not in ('erase','crop'):raise Rejected('请选择擦除或保留区域')
        def edit(folder):
            pts=pcd_xyz(folder/'map.pcd',max_points=None)
            projection=obstacle_projection(pts,self.manifest(id).get('ground_z'),data)
            kept=[p for p in pts if ((inside(p,vertices) and low<=p[2]<=high) if mode=='crop' else not (inside(p,vertices) and low<=p[2]<=high))]
            if len(kept)<30:raise Rejected('修改后有效点过少，请重新选择范围')
            write_pcd(folder/'map.pcd',kept)
            if (folder/'grid.json').exists():
                g=json.loads((folder/'grid.json').read_text());meta=g['meta'];cells=[0 if v>=65 else v for v in g['cells']]
                counts={};w,h=meta['width'],meta['height']
                for p in kept:
                    if projection['min_z']<=p[2]<=projection['max_z']:
                        x,y=world_cell(meta,p[0],p[1])
                        if 0<=x<w and 0<=y<h:counts[(x,y)]=counts.get((x,y),0)+1
                if 'obstacle_min_points' not in data and any(n>=2 for n in counts.values()):projection['min_points']=2
                for (x,y),count in counts.items():
                    supported=count>=projection['min_points'] or sum(counts.get((x+dx,y+dy),0) for dx in (-1,0,1) for dy in (-1,0,1))>=projection['min_points']
                    if supported:cells[y*w+x]=100
                if mode=='crop':
                    o=meta['origin'];r=meta['resolution'];yaw=o.get('yaw',0);c,s=math.cos(yaw),math.sin(yaw)
                    for y in range(meta['height']):
                        for x in range(meta['width']):
                            p=(o['x']+c*(x+.5)*r-s*(y+.5)*r,o['y']+s*(x+.5)*r+c*(y+.5)*r)
                            if not inside(p,vertices):cells[y*meta['width']+x]=100
                write_grid(folder,dict(meta=meta,cells=cells))
            return dict(ground_z=projection['ground_z'],obstacle_projection=projection)
        return self.revise(id,'点云'+('擦除' if mode=='erase' else '裁剪'),edit,data.get('version'))

    def restore(self,id,version):
        source=self.path(id,version)
        if not source.is_dir():raise Rejected('历史版本不存在')
        def restore(new):
            for file in new.iterdir():
                if file.is_file():file.unlink()
            for file in source.iterdir():
                if file.is_file():shutil.copy2(file,new/file.name)
            revision=json.loads((source/'revision.json').read_text())
            projection=revision.get('obstacle_projection') or obstacle_projection(pcd_xyz(source/'map.pcd'))
            return dict(ground_z=projection['ground_z'],obstacle_projection=projection)
        return self.revise(id,'从 v%s 恢复'%version,restore)

    def versions(self,id):
        self.path(id)
        return [json.loads(f.read_text()) for f in sorted((self.root/id).glob('v*/revision.json'),reverse=True)]

    def trash(self,id):
        with self.lock:
            if self.state.get('active') and self.state['active']['id']==id:raise Rejected('不能删除当前应用的地图')
            m=self.manifest(id);m['trashed']=True;atomic_json(self.root/id/'manifest.json',m)
            if self.state['selected']==id:self.state['selected']=None;atomic_json(self.root/'state.json',self.state)

    def export(self,id):
        with self.lock:
            m=self.manifest(id);folder=self.path(id);stream=io.BytesIO()
            with zipfile.ZipFile(stream,'w',zipfile.ZIP_DEFLATED) as z:
                z.writestr('manifest.json',json.dumps(m,ensure_ascii=False))
                for f in folder.iterdir():
                    if f.is_file():z.write(f,f.name)
            return stream.getvalue()

    def import_zip(self,data):
        if len(data)>50000000:raise Rejected('导入文件不能超过 50 MB')
        import tempfile
        with tempfile.TemporaryDirectory(dir=str(self.root)) as temp:
            folder=Path(temp)
            with zipfile.ZipFile(io.BytesIO(data)) as archive:
                allowed={'manifest.json','map.pcd','grid.json','map.pgm','map.yaml','annotations.json','revision.json'}
                infos=archive.infolist()
                if any(i.filename not in allowed or i.is_dir() or (i.external_attr>>16)&0o170000==0o120000 for i in infos):raise Rejected('地图包包含不支持的路径或文件')
                if sum(i.file_size for i in infos)>150000000:raise Rejected('解压后的地图过大')
                for i in infos:(folder/i.filename).write_bytes(archive.read(i))
            if not (folder/'map.pcd').exists():raise Rejected('地图包缺少 map.pcd')
            m=json.loads((folder/'manifest.json').read_text()) if (folder/'manifest.json').exists() else {'name':'导入地图'}
            annotations=json.loads((folder/'annotations.json').read_text()) if (folder/'annotations.json').exists() else dict(points=[],zones=[])
            if not isinstance(annotations,dict) or set(annotations)!= {'points','zones'}:raise Rejected('标注格式无效')
            if not isinstance(annotations['points'],list) or not isinstance(annotations['zones'],list) or len(annotations['points'])>1000 or len(annotations['zones'])>128:raise Rejected('标注数量超出限制')
            clean=dict(points=[],zones=[])
            for z in annotations['zones']:clean['zones'].append(dict(id=uuid.uuid4().hex,**zone_input(z)))
            for p in annotations['points']:
                x,y,yaw=pose_input(p);name=str(p.get('name','')).strip();kind=p.get('type','waypoint')
                if not name or len(name)>80 or kind not in ('waypoint','pickup','dropoff','charging'):raise Rejected('导入点位的名称或类型无效')
                clean['points'].append(dict(id=uuid.uuid4().hex,name=name,type=kind,x=x,y=y,yaw=yaw))
            annotations=clean
            grid=json.loads((folder/'grid.json').read_text()) if (folder/'grid.json').exists() else None
            if grid is None and (folder/'map.yaml').exists() and (folder/'map.pgm').exists():
                import yaml
                from PIL import Image
                spec=yaml.safe_load((folder/'map.yaml').read_text());image=Image.open(folder/'map.pgm').convert('L');w,h=image.size
                pixels=list(image.getdata());cells=[]
                for y in range(h-1,-1,-1):
                    for v in pixels[y*w:(y+1)*w]:
                        p=(v/255 if spec.get('negate',0) else (255-v)/255)
                        cells.append(100 if p>spec.get('occupied_thresh',.65) else 0 if p<spec.get('free_thresh',.196) else -1)
                o=spec['origin'];grid=dict(meta=dict(width=w,height=h,resolution=spec['resolution'],origin=dict(x=o[0],y=o[1],yaw=o[2]),frame='map'),cells=cells)
            return self.create(m['name']+'（导入）',folder/'map.pcd',grid,annotations,'imported')

    def preview_edit(self,id,data):
        vertices=polygon(data.get('vertices'));lo=finite(data.get('min_z',-1000));hi=finite(data.get('max_z',1000));mode=data.get('mode')
        if mode not in ('erase','crop') or lo>hi:raise Rejected('编辑参数无效')
        points=pcd_xyz(self.path(id)/'map.pcd',max_points=None)
        removed=[p for p in points if (inside(p,vertices) and lo<=p[2]<=hi) == (mode=='erase')]
        return dict(before=len(points),after=len(points)-len(removed),removed=len(removed),preview=removed[::max(1,len(removed)//2000)][:2000])
