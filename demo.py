"""Explicit, read-only UI demonstration. Never used in robot deployment."""
import math
import time
from map_utils import grid_png, encode_cloud
import gzip


def setup(app):
    w, h = 260, 190
    cells = [-1] * (w * h)
    for y in range(15, 175):
        for x in range(15, 245):
            cells[y*w+x] = 0
    for y in range(15, 175):
        for x in range(15, 245):
            if x in (15,16,243,244) or y in (15,16,173,174) or (x in (80,81,165,166) and not 75 < y < 105) or (y in (60,61,125,126) and not 110 < x < 135):
                cells[y*w+x] = 100
    for x,y,rw,rh in [(33,30,25,15),(100,30,30,14),(192,30,20,17),(30,140,26,15),(185,137,35,18),(104,140,25,15)]:
        for yy in range(y,y+rh):
            for xx in range(x,x+rw):
                cells[yy*w+xx] = 100
    app.map_meta = dict(width=w,height=h,resolution=.05,origin=dict(x=-6.5,y=-4.75,yaw=0),frame='map',source='occupancy',navigable=True,topic='/map_2d')
    app.cells, app.map_png, app.map_version = cells, grid_png(w,h,cells), 1
    points = []
    for y in range(h):
        for x in range(w):
            if cells[y*w+x] == 100:
                for z in range(0, 22):
                    points.append((x*.05-6.5, y*.05-4.75, z*.1))
    app.cloud_meta, data = encode_cloud(points, source='demo')
    app.cloud_meta['version'] = app.cloud_version = 1
    app.cloud_data = gzip.compress(data, compresslevel=3)
    class DemoBridge:
        ready = master = planner = adapter = localized = True
        adapter_error = error = None
        legacy_controller = reloc_pending = False
        lidar_at = pose_at = time.monotonic() + 1e9
        pose = dict(x=-4.3,y=-.5,yaw=.2,frame='map')
        path = [[-4.3,-.5],[-3.6,-.4],[-2.3,-.3],[-1.2,-.15],[0,0],[1.3,.15],[2.2,.3],[3.2,.5]]
        local_path = [[-4.3,-.5],[-4,-.47],[-3.5,-.4],[-3.1,-.37]]
        nav_status, nav_text = 'idle', '交互演示'
        @staticmethod
        def navigation_ready():
            return False
    app.bridge = DemoBridge()
    app.event('演示模式：可预览地图、选点和朝向，所有机器人指令均禁用')
