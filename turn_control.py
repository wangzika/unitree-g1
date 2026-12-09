"""Continuous heading feedback, gated by the native local collision map."""
import math
import threading

from control import Rejected
from map_utils import footprint_grid_issue

MAX_MAP_AGE = .6
TURN_RADIUS = .37


class TurnCollisionMap:
    def __init__(self):
        self.lock=threading.RLock()
        self.meta=None;self.cells=();self.at=None

    def invalidate(self):
        with self.lock:self.meta=None;self.cells=();self.at=None

    def replace(self,meta,cells,now):
        valid=(meta.get('frame')=='map' and 0<meta.get('width',0)<=2000
               and 0<meta.get('height',0)<=2000
               and math.isfinite(meta.get('resolution',0)) and .005<=meta['resolution']<=1
               and meta['width']*meta['height']==len(cells)
               and all(math.isfinite(meta['origin'].get(k,0)) for k in ('x','y','yaw'))
               and all(isinstance(v,int) and -1<=v<=100 for v in cells))
        with self.lock:
            if valid:self.meta=dict(meta,origin=dict(meta['origin']));self.cells=tuple(cells);self.at=now
            else:self.meta=None;self.cells=();self.at=None

    def fresh(self,now):
        with self.lock:return self.meta is not None and self.at is not None and 0<=now-self.at<MAX_MAP_AGE

    def snapshot(self,now):
        with self.lock:
            return dict(source='/move_base/local_costmap/costmap',fresh=self.fresh(now),
                        age=now-self.at if self.at is not None else None,footprint_radius=TURN_RADIUS)

    def require_clear(self,pose,now):
        with self.lock:
            if not self.fresh(now):raise Rejected('原生局部避障地图缺失或超过 0.6 秒未更新，已停止转向')
            # ROS costmap OccupancyGrid: 100=lethal, 99=inscribed inflation.
            # Check the complete physical circle against lethal cells; testing
            # the circle against inflation as well would count body size twice.
            issue=footprint_grid_issue(self.meta,self.cells,pose['x'],pose['y'],TURN_RADIUS,occupied_threshold=100)
        if issue:raise Rejected('原生局部避障地图检测到转向足迹触及障碍或未知区域，已停止')


class ContinuousTurn:
    def __init__(self):self.reset(0.)

    def reset(self,now):self.at=now;self.speed=0.

    def command(self,error,now):
        """Only call after current-pose collision and region checks succeed."""
        if not math.isfinite(error):raise Rejected('转向朝向误差无效，已停止')
        dt=max(0.,min(.2,now-self.at));self.at=now
        desired=0. if abs(error)<=math.radians(6) else max(-.30,min(.30,1.2*error))
        if desired==0.:self.speed=0.;return 0.
        # Decelerate before changing direction rather than jumping across zero.
        self.speed+=max(-.30*dt,min(.30*dt,desired-self.speed))
        return self.speed
