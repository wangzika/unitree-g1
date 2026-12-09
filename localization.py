"""Bounded coarse pose search before HongTu's native ICP verification."""
import math
from control import Rejected


def level_scan(scan,rotation):
    import numpy as np
    r=np.asarray(rotation,dtype=float)
    heading=math.atan2(r[1,0],r[0,0]);c,s=math.cos(-heading),math.sin(-heading)
    remove_yaw=np.array([[c,-s,0],[s,c,0],[0,0,1.]])
    return np.asarray(scan,dtype=float)@(remove_yaw@r).T


def coarse_candidates(map_points,scan,grid,last=None,waypoints=()):
    import numpy as np
    from scipy.spatial import cKDTree
    if len(scan)<30:raise Rejected('当前扫描点过少，无法自动定位')
    target=np.asarray(map_points,dtype=float)[::max(1,len(map_points)//80000)]
    source=np.asarray(scan,dtype=float)[::max(1,len(scan)//180)]
    tree=cKDTree(target);positions=[]
    if last:
        for dx in (-1,-.5,0,.5,1):
            for dy in (-1,-.5,0,.5,1):positions.append((last['x']+dx,last['y']+dy))
    positions.extend((p['x'],p['y']) for p in waypoints)
    if grid:
        m=grid['meta'];o=m['origin'];r=m['resolution'];c,s=math.cos(o.get('yaw',0)),math.sin(o.get('yaw',0))
        free=[i for i,v in enumerate(grid['cells']) if v==0]
        for index in free[::max(1,len(free)//60)][:60]:
            x,y=(index%m['width']+.5)*r,(index//m['width']+.5)*r
            positions.append((o['x']+c*x-s*y,o['y']+s*x+c*y))
    if not positions:raise Rejected('缺少可用地图或已知位置，请先手动指定定位姿态')
    headings=[i*math.pi/8 for i in range(16)]
    if last:headings+=[last['yaw']]
    rotated=[(a,source@np.array([[math.cos(a),-math.sin(a),0],[math.sin(a),math.cos(a),0],[0,0,1]]).T) for a in headings]
    results=[]
    for x,y in positions:
        for a,cloud in rotated:
            distances,_=tree.query(cloud+np.array([x,y,0.]))
            overlap=float(np.mean(distances<.35));error=float(np.mean(np.minimum(distances,1)))
            results.append(dict(x=float(x),y=float(y),yaw=a,overlap=overlap,rank=overlap-error*.3))
    results.sort(key=lambda item:item['rank'],reverse=True);chosen=[]
    for candidate in results:
        if candidate['overlap']<.25:break
        if all(math.hypot(candidate['x']-old['x'],candidate['y']-old['y'])>.5 or abs(math.atan2(math.sin(candidate['yaw']-old['yaw']),math.cos(candidate['yaw']-old['yaw'])))>math.pi/4 for old in chosen):chosen.append(candidate)
        if len(chosen)==3:break
    if not chosen:raise Rejected('自动搜索未找到足够重叠的候选位置，请手动定位')
    return chosen
