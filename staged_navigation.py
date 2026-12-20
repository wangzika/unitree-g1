"""Forward walking phases. The bridge supplies collision-checked commands.

This module neither imports ROS nor synthesizes motor commands. In a rotation
phase it permits only an angular command in the requested direction.
"""
import math

from control import Rejected

MAX_FORWARD = .30
MAX_TURN = .50
POSITION_TOLERANCE = .20
MIN_ARRIVAL_RADIUS = .15
MAX_ARRIVAL_RADIUS = .50
ALIGN_TOLERANCE = math.radians(6)
REALIGN_THRESHOLD = math.radians(30)
REALIGN_RELEASE = math.radians(20)
REALIGN_IMMEDIATE = math.radians(60)
REALIGN_CONFIRM_SECONDS = .8
HEADING_SAMPLE_MAX_GAP = .35
WALK_LOCAL_LOOKAHEAD = .15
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


def path_heading(points, pose, lookahead=.35, tangent=False):
    """Lookahead direction; tangent=True excludes cross-track displacement."""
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
    origin = q if tangent else (pose['x'],pose['y'])
    dx, dy = point[0]-origin[0], point[1]-origin[1]
    if math.hypot(dx, dy) < .02:
        a, b = points[best[1]], points[best[1]+1]
        dx, dy = b[0]-a[0], b[1]-a[1]
    return math.atan2(dy, dx)


def reverse_local_prefix(points, pose):
    """A backwards local manoeuvre is not a requested forward-facing turn."""
    if not points or len(points)<2 or any(
            len(p)!=2 or not all(math.isfinite(v) for v in p) for p in points):return False
    a=points[0]
    for b in points[1:]:
        dx,dy=b[0]-a[0],b[1]-a[1]
        if math.hypot(dx,dy)>=.01:
            return dx*math.cos(pose['yaw'])+dy*math.sin(pose['yaw'])<-.005
    return False


class StagedNavigation:
    def __init__(self, target, now):
        self.target = dict(target)
        self.position_tolerance = arrival_radius(target.get('arrival_radius'))
        self.walk_stop_radius = max(.08,min(self.position_tolerance*.55,self.position_tolerance-.08))
        self.min_arrival_distance = None
        self.drift_since = self.drift_checked_at = None
        self.reverse_since = self.reverse_checked_at = None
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
        self.heading_sign = None
        self.heading_checked_at = None
        self.settle_rotation_yaw = None
        self.realign_count = 0
        self.decision = {}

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

    def _begin(self, phase, pose, now, rotation_yaw=None):
        self.phase, self.phase_at, self.stable_since = phase, now, None
        self.progress_at, self.progress_pose = now, dict(pose)
        self._reset_heading_confirmation()
        self.reverse_since = self.reverse_checked_at = None
        self.drift_since = self.drift_checked_at = None
        self.settle_rotation_yaw = None
        if phase == 'walk':
            goal = dict(self.target, yaw=self.approach_yaw)
        else:
            self.rotation_yaw = self.target['yaw'] if phase == 'final_align' else (
                rotation_yaw if rotation_yaw is not None else path_heading(self.route, pose))
            self.rotation_origin = dict(pose)
            # The bridge runs continuous yaw feedback using the native local
            # costmap. Do not submit/reanchor XY goals to TEB while rotating.
            goal = None
        self.dispatch = goal

    def _settle(self, next_phase, now, rotation_yaw=None):
        self.phase, self.phase_at = 'settle_'+next_phase, now
        self.stable_since = None
        self.cancel_requested = True
        self.settle_rotation_yaw = rotation_yaw
        if next_phase == 'align':self.realign_count += 1

    def _reset_heading_confirmation(self):
        self.heading_since = self.heading_sign = self.heading_checked_at = None

    def _reset_reverse_confirmation(self):
        self.reverse_since = self.reverse_checked_at = None

    def _emit(self, values, reason):
        self.decision.update(reason=reason, phase_after=self.phase, stage_output=list(values))
        return values

    def _walk_heading(self, pose, local_path):
        global_heading = path_heading(self.route, pose)
        local_heading = None
        # The bridge supplies only a fresh path from the active walking action.
        # Invalid/degenerate local paths fall back to the validated global route.
        if local_path and len(local_path) >= 2 and all(
                len(p) == 2 and all(math.isfinite(v) for v in p) for p in local_path):
            # Judge current travel direction, not bearing to a distant carrot:
            # TEB already handles cross-track correction and upcoming curves.
            try:local_heading = path_heading(local_path, pose, WALK_LOCAL_LOOKAHEAD, tangent=True)
            except Rejected:pass
        selected = global_heading if local_heading is None else local_heading
        self.decision.update(reference_source='global_plan' if local_heading is None else 'local_plan',
            local_reference='near_path_tangent',local_lookahead=WALK_LOCAL_LOOKAHEAD,
            global_heading=global_heading, local_heading=local_heading, reference_heading=selected,
            global_error=angle(global_heading-pose['yaw']),
            local_error=angle(local_heading-pose['yaw']) if local_heading is not None else None,
            heading_error=angle(selected-pose['yaw']))
        return selected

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

    def planner_finished(self, status, pose, now, detail=''):
        if status != 3:
            detail=' '.join(str(detail or '').split())[:240]
            if 'oscillat' in detail.lower():
                raise Rejected('原生规划器振荡失败（状态 %s）：反复尝试但未取得足够进展，已关闭行走；%s' % (status,detail))
            if detail:
                raise Rejected('路径规划任务结束（状态 %s），已关闭行走；%s' % (status,detail))
            raise Rejected('路径规划任务结束（状态 %s），已关闭行走' % status)
        if self.phase == 'walk':
            if distance(pose, self.target) > self.position_tolerance + .02:
                raise Rejected('规划器报告到达，但实时位置未到目标，已停止')
            self._settle('final_align', now)
        # Rotation completion is checked against fresh measured heading in step().

    def step(self, pose, command, command_fresh, now, local_path=None, planner_mode=None):
        zero = (0., 0., 0.)
        self.decision = dict(phase_before=self.phase, planner_command=list(command),
                             command_fresh=bool(command_fresh), confirmation_elapsed=0.)
        if not pose or not all(math.isfinite(pose[k]) for k in ('x','y','yaw')):
            raise Rejected('缺少有效实时姿态，已停止')
        if self.phase == 'planning':
            if now-self.phase_at > 8:
                raise Rejected('路径预规划超时，已停止')
            return self._emit(zero, 'planning')
        if self.phase == 'done':
            return self._emit(zero, 'done')
        if self.phase.startswith('settle_'):
            if now-self.phase_at >= SETTLE_SECONDS:
                self._begin(self.phase[len('settle_'):], pose, now, self.settle_rotation_yaw)
            return self._emit(zero, 'phase_settle')
        if not all(math.isfinite(v) for v in command):
            raise Rejected('规划速度无效，已停止')
        if self.phase in ('align', 'final_align'):
            if self.phase == 'final_align':
                dist=distance(pose,self.target)
                if dist>self.position_tolerance+.12:
                    raise Rejected('末端转向期间偏离目标位置，已停止')
                if dist>self.position_tolerance+.02:
                    if (self.drift_since is None or self.drift_checked_at is None
                            or not 0<=now-self.drift_checked_at<=HEADING_SAMPLE_MAX_GAP):
                        self.drift_since=now
                    if now-self.drift_since>=.5:
                        raise Rejected('末端转向期间持续偏离目标位置，已停止')
                else:self.drift_since=None
                self.drift_checked_at=now
            error = angle(self.rotation_yaw-pose['yaw'])
            if abs(error) <= ALIGN_TOLERANCE:
                if self.stable_since is None:
                    self.stable_since = now
                if now-self.stable_since >= SETTLE_SECONDS:
                    if self.phase == 'final_align':
                        if distance(pose,self.target)>self.position_tolerance+.02:
                            return self._emit(zero,'arrival_outside_tolerance')
                        self.phase, self.cancel_requested = 'done', True
                    else:
                        self._settle('walk', now)
                return self._emit(zero, 'rotation_aligned')
            self.stable_since = None
            if now-self.phase_at > 30:
                raise Rejected('原地转向超时，请检查现场障碍和机器人朝向')
            # The bridge must check fresh native collision data before passing
            # an angular command. Invalid, stale, opposite or XY commands stop.
            w = command[2]
            # An arc that relies on significant translation is not a valid in-place turn.
            # Permit only numerical residual XY velocity from a rotation-only native plan.
            pure_turn = math.hypot(command[0],command[1]) <= .02
            values = (0., 0., max(-MAX_TURN,min(MAX_TURN,w))) if command_fresh and pure_turn and w*error>0 else zero
            return self._emit(values, 'rotation' if any(values) else 'rotation_command_blocked')
        dist=distance(pose,self.target)
        if dist<=self.position_tolerance:
            self.min_arrival_distance=dist if self.min_arrival_distance is None else min(dist,self.min_arrival_distance)
        if (dist<=self.walk_stop_radius or (self.min_arrival_distance is not None
                and dist>=self.min_arrival_distance+.015)):
            self._settle('final_align', now)
            return self._emit(zero, 'arrival')
        if now-self.route_at > 5:
            self._reset_reverse_confirmation()
            if now-self.route_at > 10:
                raise Rejected('前进路径更新中断，已停止')
            self._reset_heading_confirmation()
            return self._emit(zero, 'stale_route')
        if planner_mode=='yield_wait' and command_fresh:
            if getattr(self,'yield_started_at',None) is None:self.yield_started_at=now
            if now-self.yield_started_at>=6:
                raise Rejected('前方障碍持续阻挡超过 6 秒，已停止')
            self.progress_at=now
            self._reset_heading_confirmation();self._reset_reverse_confirmation()
            return self._emit(zero,'yield_wait')
        self.yield_started_at=None
        if distance(pose, self.progress_pose) >= .04:
            self.progress_pose, self.progress_at = dict(pose), now
        if now-self.progress_at > 20:
            raise Rejected('行走长时间无进展，已停止，请检查路径和运控状态')
        if not command_fresh:
            self._reset_reverse_confirmation()
            self._reset_heading_confirmation()
            return self._emit(zero, 'stale_command')
        # Check unsupported manoeuvres BEFORE deriving a turn reference. A
        # reversing TEB prefix can point behind the robot while the goal is
        # still ahead. Never turn the robot around to execute that manoeuvre.
        reverse_path=reverse_local_prefix(local_path,pose)
        residual=(-.01<=command[0]<0 and abs(command[2])>=.05 and not reverse_path)
        if (command[0]<-.001 and not residual) or reverse_path:
            self._reset_heading_confirmation()
            if (self.reverse_checked_at is not None and
                    not 0<=now-self.reverse_checked_at<=HEADING_SAMPLE_MAX_GAP):
                self._reset_reverse_confirmation()
            if self.reverse_since is None:self.reverse_since=now
            self.reverse_checked_at=now
            self.decision['reverse_blocked_elapsed']=now-self.reverse_since
            if reverse_path:self.decision['local_path_rejected']='reverse_prefix'
            if now-self.reverse_since>=2.5:
                heading=path_heading(self.route,pose,tangent=True)
                if abs(angle(heading-pose['yaw']))>=math.radians(15) and self.realign_count<3:
                    self._settle('align',now,heading)
                    self._reset_reverse_confirmation()
                    return self._emit(zero,'reverse_realign')
                raise Rejected('局部规划持续要求倒退，无法前向通过，已停止')
            return self._emit(zero,'reverse_command_blocked' if command[0]<-.001 else 'reverse_path_blocked')
        self._reset_reverse_confirmation()
        if residual:
            self._reset_heading_confirmation()
            return self._emit((0.,0.,max(-MAX_TURN,min(MAX_TURN,command[2]))),'reverse_residual_turn')
        if not any(command):
            self._reset_heading_confirmation()
            return self._emit(zero, 'planner_zero')
        if planner_mode in ('turn_avoid','escape_turn','escape_forward'):
            self._reset_heading_confirmation()
            values=(max(0.,min(MAX_FORWARD,command[0])),0.,max(-MAX_TURN,min(MAX_TURN,command[2])))
            return self._emit(values,planner_mode)
        heading = self._walk_heading(pose, local_path)
        error = angle(heading-pose['yaw'])
        magnitude = abs(error)
        # Stop immediately for a real turn. For moderate deviations, allow the
        # native planner's checked correction while confirming persistence.
        # Never synthesize an extra angular/linear command here.
        if magnitude >= REALIGN_IMMEDIATE:
            self._settle('align', now, heading)
            return self._emit(zero, 'heading_large')
        sign = 1 if error > 0 else -1
        if (self.heading_checked_at is not None and
                not 0 <= now-self.heading_checked_at <= HEADING_SAMPLE_MAX_GAP):
            self._reset_heading_confirmation()
        if magnitude <= REALIGN_RELEASE or (self.heading_sign is not None and sign != self.heading_sign):
            self._reset_heading_confirmation()
        if magnitude >= REALIGN_THRESHOLD and self.heading_since is None:
            self.heading_since, self.heading_sign = now, sign
        self.heading_checked_at = now
        if self.heading_since is not None:
            elapsed = now-self.heading_since
            self.decision['confirmation_elapsed'] = elapsed
            if elapsed >= REALIGN_CONFIRM_SECONDS:
                self._settle('align', now, heading)
                return self._emit(zero, 'heading_sustained')
        # Forward only. Lateral/backward commands can never reach the SDK.
        values = max(0.,min(MAX_FORWARD,command[0])), 0., max(-MAX_TURN,min(MAX_TURN,command[2]))
        reason = 'heading_confirming' if self.heading_since is not None else 'planner_forward'
        if not any(values):reason = 'planner_zero'
        return self._emit(values, reason)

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
        if self.phase=='walk' and self.heading_since is not None:message='行走中修正朝向，确认是否需要停转'
        if self.decision.get('mode','').startswith('escape'):message='贴近障碍，正自动向空旷侧调整'
        return dict(mode='staged_forward',planner_mode=self.decision.get('mode'),
                    clearance=self.decision.get('clearance'),min_arc_clearance=self.decision.get('min_arc_clearance'),
                    phase=self.phase,text=message,
                    rotation_controller='continuous_yaw',
                    max_forward=MAX_FORWARD,max_turn=MAX_TURN,position_tolerance=self.position_tolerance,
                    walk_stop_radius=self.walk_stop_radius,min_arrival_distance=self.min_arrival_distance,
                    align_degrees=6,realign_degrees=30,realign_release_degrees=20,
                    realign_immediate_degrees=60,realign_confirm_seconds=REALIGN_CONFIRM_SECONDS,
                    realign_count=self.realign_count,decision=dict(self.decision),rotation_displacement_limit=None,
                    rotation_origin=self.rotation_origin,rotation_heading=self.rotation_yaw)
