"""Single-browser lease and motion interlocks. No ROS imports for unit testing."""
import math
import threading
import time


class Rejected(Exception):
    pass


class Control:
    def __init__(self):
        self.lock = threading.RLock()
        self.owner = None
        self.heartbeat_at = 0
        self.heartbeat_max_gap = 0
        self.heartbeat_count = 0
        self.heartbeat_last_gap = 0
        self.heartbeat_lock_wait = self.heartbeat_max_lock_wait = 0
        self.heartbeat_client = {}
        self.enabled = False
        self.stopped = True
        self.active_goal = False
        self.last_reason = '运动控制未启用'

    def arm(self, owner, confirmed, ready, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            if confirmed is not True:
                raise Rejected('请先确认现场有人看护、机器人可安全行走')
            if not ready:
                raise Rejected('地图、定位、规划器或运动适配器尚未就绪')
            if self.enabled and self.owner != owner:
                raise Rejected('另一个页面正在控制机器人')
            if not isinstance(owner, str) or not 8 <= len(owner) <= 100:
                raise Rejected('无效的页面会话')
            self.owner, self.enabled, self.stopped = owner, True, False
            self.heartbeat_at, self.last_reason = now, '已启用网页导航'
            self.heartbeat_max_gap, self.heartbeat_count = 0, 0
            self.heartbeat_last_gap = 0
            self.heartbeat_lock_wait = self.heartbeat_max_lock_wait = 0
            self.heartbeat_client = {}

    def beat(self, owner, now=None, diagnostics=None):
        waiting=time.monotonic()
        with self.lock:
            self.heartbeat_lock_wait=time.monotonic()-waiting
            self.heartbeat_max_lock_wait=max(self.heartbeat_max_lock_wait,self.heartbeat_lock_wait)
            now = time.monotonic() if now is None else now
            if not self.enabled or owner != self.owner or now - self.heartbeat_at > 1.5:
                raise Rejected('当前页面没有控制权，请重新启用')
            self.heartbeat_last_gap=now-self.heartbeat_at
            if isinstance(diagnostics,dict):
                self.heartbeat_client={k:v for k,v in diagnostics.items() if k in ('sent','ended','timeouts','retries','maxGap','rtt')
                                       and type(v) in (int,float) and 0<=v<=1e16 and math.isfinite(v)}
            self.heartbeat_max_gap = max(self.heartbeat_max_gap, now-self.heartbeat_at)
            self.heartbeat_count += 1
            self.heartbeat_at = now

    def check(self, owner, now=None):
        with self.lock:
            now = time.monotonic() if now is None else now
            if not self.enabled or self.stopped or owner != self.owner or now - self.heartbeat_at > 1.5:
                raise Rejected('导航未启用或控制连接已超时')

    def expire(self, now=None):
        with self.lock:
            now = time.monotonic() if now is None else now
            return self.enabled and now - self.heartbeat_at > 1.5

    def stop(self, reason='已停止，重新启用后才能继续'):
        with self.lock:
            self.enabled, self.stopped, self.active_goal = False, True, False
            self.owner, self.last_reason = None, reason


def pose_input(data):
    try:
        values = tuple(float(data[k]) for k in ('x', 'y', 'yaw'))
        if not all(math.isfinite(x) for x in values) or max(abs(values[0]), abs(values[1])) > 10000:
            raise ValueError()
        return values[0], values[1], math.atan2(math.sin(values[2]), math.cos(values[2]))
    except (ValueError, TypeError, KeyError, OverflowError):
        raise Rejected('位置或朝向无效')
