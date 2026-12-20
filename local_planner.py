"""ROS-free forward-only arc planner. Distances are metres, headings radians."""
import math
from bisect import bisect_left, bisect_right

from control import Rejected
from map_utils import footprint_grid_issue
from staged_navigation import angle, path_heading

RADIUS = .28
ESCAPE_EXIT = RADIUS + .05
HARD_CLEARANCE = .20
MAX_FORWARD = .30
MAX_TURN = .50
YIELD_MAX_SECONDS = 6.0


def _edt(values):
    """Exact squared 1-D Euclidean transform (lower parabola envelope)."""
    sites = [i for i, v in enumerate(values) if math.isfinite(v)]
    if not sites:return [math.inf]*len(values)
    vertices=[];breaks=[]
    for q in sites:
        s=-math.inf
        while vertices:
            p=vertices[-1]
            s=((values[q]+q*q)-(values[p]+p*p))/(2*(q-p))
            if s>breaks[-1]:break
            vertices.pop();breaks.pop()
        if not vertices:s=-math.inf
        vertices.append(q);breaks.append(s)
    result=[];k=0
    for q in range(len(values)):
        while k+1<len(vertices) and breaks[k+1]<q:k+=1
        result.append((q-vertices[k])**2+values[vertices[k]])
    return result


class ClearanceField:
    def __init__(self, meta, cells, _unknown=False):
        self.meta=dict(meta,origin=dict(meta['origin']));self.cells=tuple(cells)
        self.width=meta['width'];self.height=meta['height'];self.resolution=meta['resolution']
        w,h=self.width,self.height
        if w<=0 or h<=0 or len(cells)!=w*h or self.resolution<=0:raise ValueError('Invalid grid')
        rows=[]
        for y in range(h):
            rows.extend(_edt([0. if v<0 or (not _unknown and v>=100) else math.inf for v in cells[y*w:(y+1)*w]]))
        self.occupied_rows = [(y, [x for x in range(w) if cells[y*w+x]<0 or (not _unknown and cells[y*w+x]>=100)]) for y in range(h)]
        self.occupied_rows = [(y,xs) for y,xs in self.occupied_rows if xs]
        self.occupied_row_indices = [y for y, _ in self.occupied_rows]
        self.squared=[math.inf]*(w*h)
        for x in range(w):
            col=_edt([rows[y*w+x] for y in range(h)])
            for y,v in enumerate(col):self.squared[y*w+x]=v
        a=meta['origin'].get('yaw',0);self.c,self.s=math.cos(a),math.sin(a)
        self.unknown=None if _unknown else ClearanceField(meta,cells,_unknown=True)

    def clearance(self,x,y,cap=None):
        o=self.meta['origin'];dx,dy=x-o['x'],y-o['y']
        gx,gy=self.c*dx+self.s*dy,-self.s*dx+self.c*dy
        r=self.resolution;ix,iy=math.floor(gx/r),math.floor(gy/r)
        if not 0<=ix<self.width or not 0<=iy<self.height:return 0.
        edge=min(gx,gy,self.width*r-gx,self.height*r-gy)
        if not self.occupied_rows:return max(0.,min(edge,cap) if cap is not None else edge)
        d_center=math.sqrt(self.squared[iy*self.width+ix])*r
        offset=math.hypot(gx-(ix+.5)*r,gy-(iy+.5)*r)
        if cap is not None and min(edge,d_center-r/math.sqrt(2)-offset)>=cap:return cap
        # Exact distance to the union of occupied squares. Triangle inequality
        # guarantees the nearest occupied square is within d_center + offset.
        best=min(edge,d_center+offset)
        if cap is not None and cap<best:best=cap
        best2=best*best
        rows=self.occupied_rows;n=len(rows);qcol=gx/r
        mid=bisect_left(self.occupied_row_indices,iy)
        for step_dir in (0,1):
            idx=mid if step_dir else mid-1
            delta=1 if step_dir else -1
            while 0<=idx<n:
                row,columns=rows[idx]
                dy=row*r-gy if gy<row*r else (gy-(row+1)*r if gy>(row+1)*r else 0.)
                dy2=dy*dy
                if dy2>=best2:break
                k=bisect_left(columns,qcol)
                if k>0:
                    col=columns[k-1]
                    dx=col*r-gx if gx<col*r else (gx-(col+1)*r if gx>(col+1)*r else 0.)
                    d2=dx*dx+dy2
                    if d2<best2:best2=d2
                if k<len(columns):
                    col=columns[k]
                    dx=col*r-gx if gx<col*r else (gx-(col+1)*r if gx>(col+1)*r else 0.)
                    d2=dx*dx+dy2
                    if d2<best2:best2=d2
                idx+=delta
        return math.sqrt(best2) if best2>0. else 0.

    def score_clearance(self,x,y,cap=.65):
        """Fast clearance for arc scoring after exact safety checks pass."""
        o=self.meta['origin'];dx,dy=x-o['x'],y-o['y']
        gx,gy=self.c*dx+self.s*dy,-self.s*dx+self.c*dy
        r=self.resolution;ix,iy=math.floor(gx/r),math.floor(gy/r)
        if not 0<=ix<self.width or not 0<=iy<self.height:return 0.
        edge=min(gx,gy,self.width*r-gx,self.height*r-gy)
        if not self.occupied_rows:return max(0.,min(edge,cap))
        d_center=math.sqrt(self.squared[iy*self.width+ix])*r
        offset=math.hypot(gx-(ix+.5)*r,gy-(iy+.5)*r)
        if d_center-r/math.sqrt(2)-offset>=.40:return min(cap,edge,max(0.,d_center-.5*r))
        return self.clearance(x,y,cap=cap)

    def exceeds(self,x,y,radius):
        """Exact fast check for clearance(x, y) > radius using O(1) EDT bounds."""
        o=self.meta['origin'];dx,dy=x-o['x'],y-o['y']
        gx,gy=self.c*dx+self.s*dy,-self.s*dx+self.c*dy
        r=self.resolution;ix,iy=math.floor(gx/r),math.floor(gy/r)
        if not 0<=ix<self.width or not 0<=iy<self.height:return False
        edge=min(gx,gy,self.width*r-gx,self.height*r-gy)
        if edge<=radius:return False
        if not self.occupied_rows:return True
        d_center=math.sqrt(self.squared[iy*self.width+ix])*r
        offset=math.hypot(gx-(ix+.5)*r,gy-(iy+.5)*r)
        if d_center-r/math.sqrt(2)-offset>radius:return True
        if d_center+offset<=radius:return False
        return self.clearance(x,y)>radius

    def gradient(self,x,y):
        r=self.resolution
        return ((self.clearance(x+r,y)-self.clearance(x-r,y))/(2*r),
                (self.clearance(x,y+r)-self.clearance(x,y-r))/(2*r))

    def protected(self,x,y,radius=RADIUS):
        # Escape may overlap lethal cells, never unknown space or map edges.
        return self.unknown.exceeds(x,y,radius)


class ForwardArcPlanner:
    def __init__(self):
        self.yield_since=None
        self.escape_since=None
        self.escape_heading=None
        self.escape_progress_at=None
        self.escape_best_clearance=None
        self.escape_last_yaw=None
        self.escape_mode=None
        self.escape_last_pos=None

    @staticmethod
    def trajectory(pose,v,w,duration,dt=.15):
        x,y,a=pose['x'],pose['y'],pose['yaw'];points=[[x,y]]
        for _ in range(math.ceil(duration/dt)):
            if abs(w)<1e-9:x+=v*dt*math.cos(a);y+=v*dt*math.sin(a)
            else:
                x+=v/w*(math.sin(a+w*dt)-math.sin(a))
                y-=v/w*(math.cos(a+w*dt)-math.cos(a))
            a+=w*dt;points.append([x,y])
        return points,a

    def plan(self,pose,route,target,clearance_field,rules=None,prev_cmd=(0.,0.,0.),now=0.,dynamic_actors=()):
        if not all(math.isfinite(pose[k]) for k in ('x','y','yaw')):raise Rejected('实时姿态无效')
        f=clearance_field;c=f.clearance(pose['x'],pose['y'])
        def allowed(p,radius=RADIUS):return f.protected(*p,radius=radius) and (rules is None or rules.allowed(p,radius=radius))
        diag=dict(mode='blocked',clearance=c,min_arc_clearance=c,feasible_arcs=0,escape_heading=None)
        def result(mode,cmd=(0.,0.,0.),path=None,minimum=c):
            self.escape_mode=mode
            diag.update(mode=mode,min_arc_clearance=minimum,escape_heading=self.escape_heading)
            return cmd,path or [[pose['x'],pose['y']]],diag
        if c<HARD_CLEARANCE:return result('hard_blocked')
        if not allowed((pose['x'],pose['y'])):return result('hard_blocked')
        if c>=ESCAPE_EXIT and self.escape_since is not None:
            saved_yield=self.yield_since;self.__init__();self.yield_since=saved_yield
        if c<RADIUS and self.escape_since is None:
            self.escape_since=self.escape_progress_at=now
            self.escape_best_clearance=c
            self.escape_last_yaw=pose['yaw']
            self.escape_last_pos=(pose['x'],pose['y'])
        escape=self.escape_since is not None
        if escape:
            clearance_progress=c-self.escape_best_clearance>=.015
            yaw_progress=(self.escape_mode=='escape_turn' and self.escape_heading is not None
                and abs(angle(self.escape_heading-self.escape_last_yaw))
                    -abs(angle(self.escape_heading-pose['yaw']))>=math.radians(5))
            displacement_progress=(self.escape_mode=='escape_forward' and self.escape_last_pos is not None
                and math.dist(self.escape_last_pos,(pose['x'],pose['y']))>=.08)
            if clearance_progress or yaw_progress or displacement_progress:
                self.escape_progress_at=now
                self.escape_best_clearance=max(c,self.escape_best_clearance)
                self.escape_last_yaw=pose['yaw']
                self.escape_last_pos=(pose['x'],pose['y'])
            if now-self.escape_since>=12 and c<RADIUS:
                raise Rejected('单次脱困超过 12 秒仍未恢复安全净空，已停止')
            if now-self.escape_progress_at>=6:
                raise Rejected('周围受阻且连续 6 秒无有效脱困进展，已停止')
        to_goal=math.hypot(target['x']-pose['x'],target['y']-pose['y'])
        if to_goal<.7:
            heading=math.atan2(target['y']-pose['y'],target['x']-pose['x']) if to_goal>1e-4 else pose['yaw']
        elif len(route)>=2:
            try:heading=path_heading(route,pose,.70)
            except Rejected:heading=math.atan2(target['y']-pose['y'],target['x']-pose['x'])
        else:
            heading=math.atan2(target['y']-pose['y'],target['x']-pose['x'])
        actors=[]
        for actor in dynamic_actors:
            if (actor.get('moving') and actor.get('speed',0)>=.15 and 0<=actor.get('age',0)<.55
                    and all(math.isfinite(actor.get(k,float('nan'))) for k in ('x','y','vx','vy','radius'))):
                age=actor.get('age',0)
                actors.append((actor['x']+actor['vx']*age,actor['y']+actor['vy']*age,
                    actor['vx'],actor['vy'],max(0.,actor['radius'])))
        candidates=[]
        speeds=(.06,.12) if escape else (.06,.12,.20,.30)
        for v in speeds:
            if not escape:
                goal_scale=min(1.,max(.25,math.hypot(target['x']-pose['x'],target['y']-pose['y'])/.60))
                clearance_scale=min(1.,max(.5,.5+.5*(c-RADIUS)/(.45-RADIUS)))
                v*=min(goal_scale,clearance_scale)
            for i in range(-6,7):
                w=(i/6)*(.40 if escape else MAX_TURN)
                speed=v
                if rules is not None and hasattr(rules,'velocity'):
                    try:speed,_,w=rules.velocity(pose,(v,0.,w))
                    except Rejected:continue
                # Includes a .2s command latency and braking at .35 m/s².
                duration=(.7 if escape else 1.2)+.2+speed/.35
                path,end_yaw=self.trajectory(pose,speed,w,duration)
                dynamic_penalty=0.;collision=False
                for k,p in enumerate(path[:11]):
                    t=k*.15
                    for ax,ay,vx,vy,r in actors:
                        dx,dy=p[0]-ax-vx*t,p[1]-ay-vy*t
                        d=math.hypot(dx,dy)
                        if t<=1.2 and d<r+RADIUS+.06+.08*t:
                            collision=True;break
                        soft=r+RADIUS+.45+.12*t
                        if d<soft:
                            dynamic_penalty+=(soft-d)*.8
                            along=(dx*vx+dy*vy)/max(.15,math.hypot(vx,vy))
                            if along>0:dynamic_penalty+=(soft-d)*along
                    if collision:break
                if collision:continue
                if any(not allowed(p) for p in path):continue
                if not escape:
                    if any(not f.exceeds(*p,RADIUS-1e-9) for p in path):continue
                    cs=[f.score_clearance(*p) for p in path]
                else:
                    cs=[f.clearance(*p,cap=.65) for p in path]
                if escape:
                    if min(cs)<max(HARD_CLEARANCE,c-.01):continue
                    # Enforce monotonic clearance gain while still inside the 0.30 m envelope;
                    # once recovered above RADIUS, allow normal corridor-width variation >= RADIUS.
                    if any(b<a-.015 for a,b in zip(cs,cs[1:]) if a<RADIUS or b<RADIUS):continue
                    if cs[-1]<=c or (cs[-1]<c+.04 and cs[-1]<RADIUS):continue
                elif min(cs)<RADIUS:continue
                # Certify the swept intervals too: endpoint-only checks can
                # miss a cell corner between samples. Half chord plus sagitta
                # bounds every point of the circular segment about its midpoint.
                floor=max(HARD_CLEARANCE,c-.01) if escape else RADIUS
                swept_safe=True
                for a,b in zip(path,path[1:]):
                    midpoint=((a[0]+b[0])/2,(a[1]+b[1])/2)
                    margin=math.dist(a,b)/2+speed*abs(w)*.15**2/8+1e-7
                    if (not allowed(midpoint,RADIUS+margin) or
                            (not f.exceeds(*midpoint,floor+margin) and footprint_grid_issue(
                                f.meta,f.cells,*midpoint,floor+margin,occupied_threshold=100) is not None)):
                        swept_safe=False;break
                if not swept_safe:continue
                progress=speed*math.cos(angle(heading-pose['yaw']))
                # Reward clearance along the arc, beyond its fixed start point.
                gain=sum(min(.65,d) for d in cs[1:])/len(cs[1:])-min(.65,c)
                score=(16 if escape else 9)*gain+2*progress-.22*abs(angle(heading-end_yaw))-.04*abs(w-prev_cmd[2])
                for ax,ay,avx,avy,ar in actors:
                    # Give an approaching pedestrian room before emergency braking.
                    distance=math.hypot(ax-pose['x'],ay-pose['y'])
                    closing=avx*math.cos(pose['yaw'])+avy*math.sin(pose['yaw'])
                    if closing<-.15 and distance<2.5:
                        end=path[min(10,len(path)-1)]
                        lateral=abs((end[1]-ay-avy*1.5)*math.cos(pose['yaw'])-
                            (end[0]-ax-avx*1.5)*math.sin(pose['yaw']))
                        dynamic_penalty+=24.*max(0.,ar+RADIUS+.3-lateral)*(1-distance/2.5)
                score-=dynamic_penalty
                candidates.append((score,speed,w,path,min(cs)))
        diag['feasible_arcs']=len(candidates)
        if candidates:
            self.yield_since=None
            _,v,w,path,minimum=max(candidates,key=lambda a:a[0])
            return result('escape_forward' if escape else 'planner_forward',(v,0.,w),path,minimum)
        # Search reachable radial rays, not isolated free endpoints behind walls.
        openings=[]
        for i in range(72):
            a=-math.pi+i*math.tau/72
            for reach in (.20,.30,.40,.55,.70,.90):
                distances=[d for d in (.05,.10,.15,.20,.30,.40,.55,.70,.90) if d<=reach]
                samples=[(pose['x']+d*math.cos(a),pose['y']+d*math.sin(a)) for d in distances]
                if any(not allowed(p) for p in samples):continue
                cs=[f.clearance(*p,cap=.8) for p in samples]
                if escape:
                    if min(cs)<max(HARD_CLEARANCE,c-.01):continue
                    if any(b<a-.015 for a,b in zip([c]+cs,cs) if a<RADIUS or b<RADIUS):continue
                    if cs[-1]<max(RADIUS+.03,c+.05):continue
                elif min(cs)<RADIUS:continue
                error=angle(a-pose['yaw'])
                if abs(error)<.08:continue
                score=2*min(.8,cs[-1])-.35*abs(angle(a-heading))-.08*abs(error)
                openings.append((score,a,error))
        if not escape and c>=RADIUS:
            blocking=any(math.hypot(ax-pose['x'],ay-pose['y'])<=2.0
                and (ax-pose['x'])*math.cos(pose['yaw'])+(ay-pose['y'])*math.sin(pose['yaw'])>-.1
                and abs((ay-pose['y'])*math.cos(pose['yaw'])-(ax-pose['x'])*math.sin(pose['yaw']))<r+RADIUS+.6
                for ax,ay,vx,vy,r in actors)
            if self.yield_since is None:self.yield_since=now
            elapsed=now-self.yield_since
            waiting=blocking or not openings or elapsed<1.8
            if waiting and elapsed>=YIELD_MAX_SECONDS:
                raise Rejected('前方障碍持续阻挡超过 6 秒，已停止')
            if waiting:return result('yield_wait')
        if openings:
            _,a,error=max(openings)
            self.escape_heading=a if escape else None
            limit=.40 if escape else MAX_TURN
            w=max(-limit,min(limit,error))
            return result('escape_turn' if escape else 'turn_avoid',(0.,0.,w))
        return result('boxed_in' if escape else 'blocked')
