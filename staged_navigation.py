"""Forward walking phases. The bridge supplies collision-checked commands.

This module neither imports ROS nor synthesizes motor commands. In a rotation
phase it permits only an angular command in the requested direction.
"""
import math

from control import Rejected

MAX_FORWARD = .15
MAX_TURN = .30
POSITION_TOLERANCE = .20
MIN_ARRIVAL_RADIUS = .15
MAX_ARRIVAL_RADIUS = .50
ALIGN_TOLERANCE = math.radians(6)
REALIGN_THRESHOLD = math.radians(20)
SETTLE_SECONDS = .4


def angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def distance(a, b):
    return math.hypot(a['x'] - b['x'], a['y'] - b['y'])


def arrival_radius(value=None):
    if value is None:return POSITION_TOLERANCE
    try:
        radius=float(value)
        if isinstance(value,bool) or not math.isfinite(radius) or not MIN_ARRIVAL_RADIUS<=radius<=MAX_ARRIVAL_RADIUS:raise ValueError()
        return radius
    except (TypeError,ValueError,OverflowError):
        raise Rejected('到点半径须为 0.15～0.50 米')


def path_heading(points, pose, lookahead=.35):
    """Direction to an arc-length lookahead from the nearest route segment."""
    if len(points) < 2:
        raise Rejected('规划路径过短，无法确定前进方向')
    best = None
    for i, (a, b) in enumerate(zip(points, points[1:])):
        dx, dy = b[0]-a[0], b[1]-a[1]
        length = math.hypot(dx, dy)
        if length < 1e-6:
            continue
        t = max(0., min(1., ((pose['x']-a[0])*dx+(pose['y']-a[1])*dy)/(length*length)))
        q = (a[0]+t*dx, a[1]+t*dy)
        d = math.hypot(pose['x']-q[0], pose['y']-q[1])
        if best is None or d < best[0]:
            best = (d, i, q)
    if best is None:
        raise Rejected('规划路径没有有效线段')
    _, i, q = best
    remaining = lookahead
    point = q
    for b in points[i+1:]:
        length = math.hypot(b[0]-point[0], b[1]-point[1])
        if length >= remaining and length > 1e-6:
            f = remaining/length
            point = (point[0]+f*(b[0]-point[0]), point[1]+f*(b[1]-point[1]))
            break
        remaining -= length
        point = b
    dx, dy = point[0]-pose['x'], point[1]-pose['y']
    if math.hypot(dx, dy) < .02:
        a, b = points[best[1]], points[best[1]+1]
        dx, dy = b[0]-a[0], b[1]-a[1]
    return math.atan2(dy, dx)


class StagedNavigation:
    def __init__(self, target, now):
        self.target = dict(target)
        self.position_tolerance = arrival_radius(target.get('arrival_radius'))
        self.phase = 'planning'
        self.phase_at = now
        self.route = []
        self.route_at = 0
        self.dispatch = None
        self.cancel_requested = False
        self.stable_since = None
        self.rotation_origin = None
        self.rotation_yaw = None
        self.approach_yaw = None
        self.progress_pose = None
        self.progress_at = now
        self.heading_since = None
        self.heading_hold_started = None
        self.heading_candidate = None

    def configure(self, points, pose, now):
        if not points or any(len(p) != 2 or not all(math.isfinite(v) for v in p) for p in points):
            raise Rejected('规划器没有返回有效路径')
        if math.hypot(points[-1][0]-self.target['x'], points[-1][1]-self.target['y']) > .15:
            raise Rejected('规划路径未到达目标，已停止')
        self.route, self.route_at = [list(p) for p in points], now
        near_goal=distance(pose,self.target)<=self.position_tolerance
        self.approach_yaw = path_heading(list(reversed(points)), self.target, .3) + math.pi if not near_goal else pose['yaw']
        self.approach_yaw = angle(self.approach_yaw)
        self._begin('final_align' if near_goal else 'align', pose, now)

    def _begin(self, phase, pose, now):
        self.phase, self.phase_at, self.stable_since = phase, now, None
        self.progress_at, self.progress_pose = now, dict(pose)
        self.heading_since=self.heading_hold_started=None
        if phase == 'walk':
            goal = dict(self.target, yaw=self.approach_yaw)
        else:
            self.rotation_yaw = self.target['yaw'] if phase == 'final_align' else path_heading(self.route, pose)
            self.rotation_origin = dict(pose)
            # The bridge runs continuous yaw feedback using the native local
            # costmap. Do not submit/reanchor XY goals to TEB while rotating.
            goal = None
        self.dispatch = goal

    def _settle(self, next_phase, now):
        self.phase, self.phase_at = 'settle_'+next_phase, now
        self.stable_since = None
        self.cancel_requested = True

    def update_route(self, points, now):
        # Rotation-only goals publish their own short path: never use that as the walking route.
        if self.phase != 'walk' or len(points)<2:
            return False
        if math.hypot(points[-1][0]-self.target['x'], points[-1][1]-self.target['y']) > .15:
            return False
        if any(not all(math.isfinite(v) for v in p) for p in points):
            return False
        self.route, self.route_at = [list(p) for p in points], now
        return True

    def planner_finished(self, status, pose, now):
        if status != 3:
            raise Rejected('路径规划任务结束（状态 %s），已关闭行走' % status)
        if self.phase == 'walk':
            if distance(pose, self.target) > self.position_tolerance + .02:
                raise Rejected('规划器报告到达，但实时位置未到目标，已停止')
            self._settle('final_align', now)
        # Rotation completion is checked against fresh measured heading in step().

    def step(self, pose, command, command_fresh, now):
        zero = (0., 0., 0.)
        if not pose or not all(math.isfinite(pose[k]) for k in ('x','y','yaw')):
            raise Rejected('缺少有效实时姿态，已停止')
        if self.phase == 'planning':
            if now-self.phase_at > 8:
                raise Rejected('路径预规划超时，已停止')
            return zero
        if self.phase == 'done':
            return zero
        if self.phase.startswith('settle_'):
            if now-self.phase_at >= SETTLE_SECONDS:
                self._begin(self.phase[len('settle_'):], pose, now)
            return zero
        if not all(math.isfinite(v) for v in command):
            raise Rejected('规划速度无效，已停止')
        if self.phase in ('align', 'final_align'):
            if self.phase == 'final_align' and distance(pose, self.target) > self.position_tolerance+.02:
                raise Rejected('末端转向期间偏离目标位置，已停止')
            error = angle(self.rotation_yaw-pose['yaw'])
            if abs(error) <= ALIGN_TOLERANCE:
                if self.stable_since is None:
                    self.stable_since = now
                if now-self.stable_since >= SETTLE_SECONDS:
                    if self.phase == 'final_align':
                        self.phase, self.cancel_requested = 'done', True
                    else:
                        self._settle('walk', now)
                return zero
            self.stable_since = None
            if now-self.phase_at > 30:
                raise Rejected('原地转向超时，请检查现场障碍和机器人朝向')
            # The bridge must check fresh native collision data before passing
            # an angular command. Invalid, stale, opposite or XY commands stop.
            w = command[2]
            # An arc that relies on significant translation is not a valid in-place turn.
            # Permit only numerical residual XY velocity from a rotation-only native plan.
            pure_turn = math.hypot(command[0],command[1]) <= .02
            return (0., 0., max(-MAX_TURN,min(MAX_TURN,w))) if command_fresh and pure_turn and w*error>0 else zero
        if distance(pose, self.target) <= self.position_tolerance:
            self._settle('final_align', now)
            return zero
        if now-self.route_at > 5:
            if now-self.route_at > 10:
                raise Rejected('前进路径更新中断，已停止')
            return zero
        heading = path_heading(self.route, pose)
        if abs(angle(heading-pose['yaw'])) >= REALIGN_THRESHOLD:
            if self.heading_hold_started is None:self.heading_hold_started=now
            if self.heading_since is None or abs(angle(heading-self.heading_candidate))>math.radians(10):
                self.heading_since=now;self.heading_candidate=heading
            if now-self.heading_hold_started>8:raise Rejected('路径方向持续波动，已停止')
            if now-self.heading_since>=SETTLE_SECONDS:self._settle('align', now)
            return zero
        self.heading_since=self.heading_hold_started=None
        if distance(pose, self.progress_pose) >= .04:
            self.progress_pose, self.progress_at = dict(pose), now
        if now-self.progress_at > 20:
            raise Rejected('行走长时间无进展，已停止，请检查路径和运控状态')
        if not command_fresh:
            return zero
        # Forward only. Lateral/backward commands can never reach the SDK.
        if command[0] < -.001:
            return zero
        return max(0.,min(MAX_FORWARD,command[0])), 0., max(-MAX_TURN,min(MAX_TURN,command[2]))

    def take_dispatch(self):
        goal, self.dispatch = self.dispatch, None
        return goal

    def take_cancel(self):
        value, self.cancel_requested = self.cancel_requested, False
        return value

    def snapshot(self):
        text = dict(planning='正在预规划路径',align='原地转向路径方向',walk='朝前沿路径行走',
                    final_align='已到位置，原地调整最终朝向',done='已到达目标并完成朝向调整',
                    settle_walk='转向已对齐，停稳后开始前进',settle_align='朝向偏差较大，停稳后重新转向',
                    settle_final_align='已到目标位置，停稳后调整朝向')
        message=text.get(self.phase,self.phase)
        if self.phase=='walk' and self.heading_since is not None:message='路径方向变化，暂停前进确认'
        return dict(mode='staged_forward',phase=self.phase,text=message,
                    rotation_controller='continuous_yaw',
                    max_forward=MAX_FORWARD,max_turn=MAX_TURN,position_tolerance=self.position_tolerance,
                    align_degrees=6,realign_degrees=20,rotation_displacement_limit=None,
                    rotation_origin=self.rotation_origin,rotation_heading=self.rotation_yaw)
