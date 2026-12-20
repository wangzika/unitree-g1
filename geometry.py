"""Map annotations and motion constraints in the map XY coordinate frame."""
import math
from control import Rejected
from map_utils import world_cell

# Reserve for measured body/sensor displacement while a legged robot turns.
# This is additional room, not a reduction of the hard footprint constraint.
TURN_SWAY_RESERVE = .15


def finite(value, low=-10000, high=10000):
    try:
        value = float(value)
        if not math.isfinite(value) or not low <= value <= high:
            raise ValueError()
        return value
    except (TypeError, ValueError):
        raise Rejected('数值无效或超出范围')


def distance_segment(p, a, b):
    dx,dy=b[0]-a[0],b[1]-a[1]
    t=max(0,min(1,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/max(1e-12,dx*dx+dy*dy)))
    return math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)


def inside(p, vertices):
    hit=False
    for a,b in zip(vertices,vertices[1:]+vertices[:1]):
        if distance_segment(p,a,b)<1e-8:return True
        if (a[1]>p[1]) != (b[1]>p[1]) and p[0] < (b[0]-a[0])*(p[1]-a[1])/(b[1]-a[1])+a[0]:hit=not hit
    return hit


def polygon(raw):
    if not isinstance(raw,list) or not 3<=len(raw)<=128:
        raise Rejected('区域至少需要 3 个顶点，最多 128 个')
    result=[[finite(p[0]),finite(p[1])] for p in raw if isinstance(p,(list,tuple)) and len(p)==2]
    if len(result)!=len(raw):raise Rejected('区域坐标无效')
    area=abs(sum(a[0]*b[1]-b[0]*a[1] for a,b in zip(result,result[1:]+result[:1])))/2
    if area<.01:raise Rejected('区域面积过小')
    # Non-adjacent segment crossings make fill rules ambiguous: reject them.
    def orient(a,b,c):return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    for i,(a,b) in enumerate(zip(result,result[1:]+result[:1])):
        for j,(c,d) in enumerate(zip(result,result[1:]+result[:1])):
            if j<=i+1 or (i==0 and j==len(result)-1):continue
            if orient(a,b,c)*orient(a,b,d)<0 and orient(c,d,a)*orient(c,d,b)<0:raise Rejected('区域边界不能自相交')
    return result


def zone_input(data):
    kind=data.get('type','keepout')
    if kind not in ('keepout','speed','work'):raise Rejected('无效的区域类型')
    name=str(data.get('name','')).strip()
    if not name or len(name)>80:raise Rejected('请填写区域名称（最多 80 字）')
    return dict(name=name,type=kind,vertices=polygon(data.get('vertices')),enabled=data.get('enabled',True) is True,
                max_speed=finite(data.get('max_speed',.15),.02,.35),max_angular=finite(data.get('max_angular',.3),.05,.55))


class ZoneRules:
    def __init__(self,zones=(),radius=.30):
        self.zones=[z for z in zones if z.get('enabled',True)]
        self.radius=radius
        self.works=[z for z in self.zones if z['type']=='work']

    def near(self,p,z,radius=None):
        vertices=z['vertices'];r=self.radius if radius is None else radius
        return inside(p,vertices) or any(distance_segment(p,a,b)<=r for a,b in zip(vertices,vertices[1:]+vertices[:1]))

    def allowed(self,p,radius=None):
        radius=self.radius if radius is None else radius
        if any(z['type']=='keepout' and self.near(p,z,radius) for z in self.zones):return False
        if self.works:
            # Require the robot's conservative circular footprint to fit inside a work area.
            if not any(inside(p,z['vertices']) and all(distance_segment(p,a,b)>=radius for a,b in zip(z['vertices'],z['vertices'][1:]+z['vertices'][:1])) for z in self.works):return False
        return True

    def rotation_space(self,pose):
        """Signed center clearance to annotation boundaries, not laser obstacles."""
        p=(pose['x'],pose['y']);limits=[]
        for z in self.zones:
            if z['type']!='keepout':continue
            vertices=z['vertices']
            gap=min(distance_segment(p,a,b) for a,b in zip(vertices,vertices[1:]+vertices[:1]))
            limits.append((-gap if inside(p,vertices) else gap,z['name']))
        if self.works:
            candidates=[]
            for z in self.works:
                vertices=z['vertices']
                gap=min(distance_segment(p,a,b) for a,b in zip(vertices,vertices[1:]+vertices[:1]))
                candidates.append((gap if inside(p,vertices) else -gap,z['name']))
            # As in allowed(), fitting in one work area is sufficient.
            limits.append(max(candidates,key=lambda item:item[0]))
        gap,name=min(limits,key=lambda item:item[0]) if limits else (None,None)
        required=self.radius+TURN_SWAY_RESERVE
        ok=gap is None or (gap>self.radius and gap>=required)
        text='区域转向余量充足'
        if not ok:
            text=('原地转向空间不足：距「%s」边界 %.0f 厘米，需至少 %.0f 厘米'
                  '（足迹 %.0f + 摆动余量 %.0f）；请用遥控器移至开阔处后重新选点' %
                  (name,gap*100,required*100,self.radius*100,TURN_SWAY_RESERVE*100))
        return dict(allowed=ok,clearance=gap,required=required,footprint=self.radius,
                    sway_reserve=TURN_SWAY_RESERVE,boundary=name,text=text)

    def require_rotation_space(self,pose):
        status=self.rotation_space(pose)
        if not status['allowed']:raise Rejected(status['text'])

    def path_allowed(self,points):
        if not points:return True
        for a,b in zip(points,points[1:]):
            n=max(1,math.ceil(math.hypot(b[0]-a[0],b[1]-a[1])/.05))
            for i in range(n+1):
                if not self.allowed((a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n)):return False
        return self.allowed(points[-1])

    def velocity(self,pose,values):
        x,y,heading=pose['x'],pose['y'],pose['yaw'];vx,vy,w=values
        dx,dy=math.cos(heading)*vx-math.sin(heading)*vy,math.sin(heading)*vx+math.cos(heading)*vy
        projected=[(x+dx*i/20,y+dy*i/20) for i in range(11)]
        if any(not self.allowed(p) for p in projected):raise Rejected('运动轨迹触及禁行区或越出作业区，已停止')
        linear,angular=.30,.50
        for z in self.zones:
            if z['type']=='speed' and any(self.near(p,z) for p in projected):linear=min(linear,z['max_speed']);angular=min(angular,z['max_angular'])
        speed=math.hypot(vx,vy);scale=min(1,linear/max(speed,1e-12))
        return vx*scale,vy*scale,max(-angular,min(angular,w))

    def raster(self,meta,cells,padding=None):
        if not self.zones:return list(cells)
        result=list(cells);w,h=meta['width'],meta['height'];o=meta['origin'];r=meta['resolution'];c,s=math.cos(o.get('yaw',0)),math.sin(o.get('yaw',0))
        for y in range(h):
            for x in range(w):
                p=(o['x']+c*(x+.5)*r-s*(y+.5)*r,o['y']+s*(x+.5)*r+c*(y+.5)*r)
                if not self.allowed(p,radius=padding):result[y*w+x]=100
        return result
