"""Continuous heading feedback, gated by the native local collision map."""
import math
import threading
import time

from control import Rejected
from map_utils import footprint_grid_issue, occupied_cells

MAX_MAP_AGE = .6
TURN_RADIUS = .28


class TurnCollisionMap:
    def __init__(self,clock=None):
        self.lock=threading.RLock()
        self.clock=clock or time.monotonic
        self.meta=None;self.cells=();self.at=None
        self.invalid_reason='尚未收到地图'
        self._obstacles=None;self._field=None

    def invalidate(self,reason='地图数据无效'):
        with self.lock:self._obstacles=None;self._field=None;self.meta=None;self.cells=();self.at=None;self.invalid_reason=reason

    def replace(self,meta,cells,now):
        # C-level map/set and min/max avoid a Python predicate per grid cell.
        # Check types before numeric bounds so floats/strings cannot be coerced.
        valid=(meta.get('frame')=='map' and 0<meta.get('width',0)<=2000
               and 0<meta.get('height',0)<=2000
               and math.isfinite(meta.get('resolution',0)) and .005<=meta['resolution']<=1
               and meta['width']*meta['height']==len(cells)
               and all(math.isfinite(meta['origin'].get(k,0)) for k in ('x','y','yaw'))
               and set(map(type,cells)).issubset({int,bool})
               and (not cells or (min(cells)>=-1 and max(cells)<=100)))
        with self.lock:
            self._obstacles=None;self._field=None
            if valid:self.meta=dict(meta,origin=dict(meta['origin']));self.cells=tuple(cells);self.at=now;self.invalid_reason=None
            else:self.meta=None;self.cells=();self.at=None;self.invalid_reason='坐标帧或栅格数据无效'

    def fresh(self,now=None):
        with self.lock:
            # A map callback can replace self.at after the control tick starts.
            # Read the clock under the same lock as that timestamp, not at the
            # start of a tick or HTTP request. Explicit time is for pure tests.
            now=self.clock() if now is None else now
            return self.meta is not None and self.at is not None and 0<=now-self.at<MAX_MAP_AGE

    def snapshot(self,now=None):
        with self.lock:
            now=self.clock() if now is None else now
            return dict(source='/move_base/local_costmap/costmap',fresh=self.fresh(now),
                        age=now-self.at if self.at is not None else None,footprint_radius=TURN_RADIUS,
                        invalid_reason=self.invalid_reason)

    def footprint_issue(self,pose,now=None):
        """Read-only diagnostic; freshness/availability is reported separately."""
        with self.lock:
            if not self.fresh(now):return None
            return footprint_grid_issue(self.meta,self.cells,pose['x'],pose['y'],TURN_RADIUS,occupied_threshold=100)

    def obstacles(self,now=None):
        import copy
        with self.lock:
            if not self.fresh(now):return None
            if self._obstacles is None:
                self._obstacles=occupied_cells(self.meta,self.cells,threshold=100,limit=1200)
            return copy.deepcopy(self._obstacles)

    def clearance_field(self,now=None):
        from local_planner import ClearanceField
        with self.lock:
            if not self.fresh(now):
                raise Rejected('原生局部避障地图缺失、无效或超过 0.6 秒未更新，已停止')
            if self._field is None:self._field=ClearanceField(self.meta,self.cells)
            return self._field

    def clearance(self,pose,now=None):
        return self.clearance_field(now).clearance(pose['x'],pose['y'])

    def require_clear(self,pose,now=None):
        with self.lock:
            now=self.clock() if now is None else now
            if self.meta is None or self.at is None:
                raise Rejected('原生局部避障地图缺失或无效（%s），已停止转向' % self.invalid_reason)
            age=now-self.at
            if age<0:raise Rejected('原生局部避障地图接收时序异常，已停止转向')
            if age>=MAX_MAP_AGE:
                raise Rejected('原生局部避障地图已 %.2f 秒未更新（上限 0.6 秒），已停止转向' % age)
            # ROS costmap OccupancyGrid: 100=lethal, 99=inscribed inflation.
            # Check the complete physical circle against lethal cells; testing
            # the circle against inflation as well would count body size twice.
            issue=footprint_grid_issue(self.meta,self.cells,pose['x'],pose['y'],TURN_RADIUS,occupied_threshold=100)
        if issue:raise Rejected('原生局部避障地图检测到转向足迹触及障碍或未知区域，已停止')


class ContinuousTurn:
    def __init__(self):self.reset(0.)

    def reset(self,now):self.at=now;self.speed=0.;self.holding=False

    def command(self,error,now):
        """Only call after current-pose collision and region checks succeed."""
        if not math.isfinite(error):raise Rejected('转向朝向误差无效，已停止')
        dt=max(0.,min(.2,now-self.at));self.at=now
        if abs(error)<=math.radians(6):self.holding=True
        elif abs(error)>math.radians(9):self.holding=False
        desired=0. if self.holding else max(-.50,min(.50,1.4*error))
        if desired==0.:self.speed=0.;return 0.
        # Decelerate before changing direction rather than jumping across zero.
        self.speed+=max(-.55*dt,min(.55*dt,desired-self.speed))
        return self.speed
