"""Rolling map-frame 3D hits and lightweight 2.5D actor tracking (no ROS)."""
import math
import threading

from map_utils import world_cell

CELL = .05
GHOST_TTL = .55
NEIGHBORS = tuple((x, y) for x in (-1, 0, 1) for y in (-1, 0, 1))


def static_near(meta, cells, x, y, unknown=True):
    if not meta or not cells:return True  # Missing static evidence never authorizes clearing.
    col, row = world_cell(meta, x, y)
    w, h = meta['width'], meta['height']
    for dx, dy in NEIGHBORS:
        cx, cy = col+dx, row+dy
        if not (0 <= cx < w and 0 <= cy < h):
            if unknown:return True
            continue
        v = cells[cy*w+cx]
        if v >= 65 or (unknown and v < 0):return True
    return False


class DynamicObstacleTracker:
    def __init__(self):
        self.lock = threading.RLock()
        self.last_at = None
        self.last_point_count = 0
        self.hits = {}
        self.tracks = {}
        self.next_id = 1

    def update(self, points, robot_pose, now, static_meta=None, static_cells=()):
        occupied=set();count=0
        floor=math.floor;finite=math.isfinite;add=occupied.add
        for p in points:
            if len(p)!=3:continue
            x,y,z=p
            if not (finite(x) and finite(y) and finite(z)):continue
            add((floor(x/CELL),floor(y/CELL)));count+=1
        with self.lock:
            if self.last_at is not None and now <= self.last_at:return
            self.last_at, self.last_point_count = now, count
            self.hits = {c:t for c,t in self.hits.items() if 0 <= now-t <= GHOST_TTL}
            self.hits.update(dict.fromkeys(occupied, now))
            self.tracks = {i:t for i,t in self.tracks.items() if 0 <= now-t['at'] < GHOST_TTL}
            if robot_pose is None:return
            remaining={c for c in occupied if not static_near(static_meta, static_cells,
                (c[0]+.5)*CELL, (c[1]+.5)*CELL, unknown=False)} if static_meta else set(occupied)
            clusters=[]
            while remaining:
                seed=remaining.pop();group=[seed];stack=[seed]
                while stack:
                    x,y=stack.pop()
                    for dx,dy in NEIGHBORS:
                        q=(x+dx,y+dy)
                        if q in remaining:remaining.remove(q);stack.append(q);group.append(q)
                if len(group)<3:continue
                x=sum(c[0]+.5 for c in group)*CELL/len(group)
                y=sum(c[1]+.5 for c in group)*CELL/len(group)
                radius=max(math.hypot((cx+.5)*CELL-x,(cy+.5)*CELL-y) for cx,cy in group)+CELL/2
                if .06 <= radius <= .85 and math.hypot(x-robot_pose['x'],y-robot_pose['y'])<=3.2:
                    clusters.append((x,y,radius))
            # Globally nearest pairs avoid assigning a track twice in one frame.
            pairs=sorted((math.hypot(x-t['x'],y-t['y']),i,k) for k,(x,y,r) in enumerate(clusters)
                for i,t in self.tracks.items() if .05 <= now-t['at'] <= .60
                and math.hypot(x-t['x'],y-t['y'])<=.45)
            matched={};used=set()
            for d,i,k in pairs:
                if k not in matched and i not in used:matched[k]=i;used.add(i)
            for k,(x,y,r) in enumerate(clusters):
                i=matched.get(k);old=self.tracks.get(i)
                vx=vy=0.;hits=1
                if old:
                    dt=now-old['at'];vx=.55*old['vx']+.45*(x-old['x'])/dt
                    vy=.55*old['vy']+.45*(y-old['y'])/dt;hits=old['hits']+1
                else:i=self.next_id;self.next_id+=1
                speed=math.hypot(vx,vy)
                if speed>2.2:vx*=2.2/speed;vy*=2.2/speed
                self.tracks[i]=dict(id=i,x=x,y=y,vx=vx,vy=vy,radius=r,hits=hits,at=now)

    def snapshot(self, now):
        with self.lock:
            return [dict(id=t['id'],x=t['x'],y=t['y'],vx=t['vx'],vy=t['vy'],radius=t['radius'],
                speed=math.hypot(t['vx'],t['vy']),moving=t['hits']>=3 and math.hypot(t['vx'],t['vy'])>=.15,
                age=now-t['at']) for t in self.tracks.values() if 0<=now-t['at']<GHOST_TTL]

    def prune_ghost_cells(self, now):
        with self.lock:self.hits={c:t for c,t in self.hits.items() if 0<=now-t<=GHOST_TTL}

    def prune_costmap(self, meta, cells, static_meta, static_cells, robot_pose, now):
        with self.lock:
            if (self.last_at is None or not 0<=now-self.last_at<.45 or self.last_point_count<150
                    or not robot_pose or meta.get('frame')!='map' or not static_meta):return cells
            recent={c for c,t in self.hits.items() if 0<=now-t<=GHOST_TTL}
        result=list(cells);r=meta['resolution'];o=meta['origin'];a=o.get('yaw',0);ca,sa=math.cos(a),math.sin(a)
        for i,v in enumerate(cells):
            if v!=100:continue
            gx,gy=(i%meta['width']+.5)*r,(i//meta['width']+.5)*r
            x,y=o['x']+ca*gx-sa*gy,o['y']+sa*gx+ca*gy
            if not .30<=math.hypot(x-robot_pose['x'],y-robot_pose['y'])<=3.:continue
            if static_near(static_meta,static_cells,x,y):continue
            cx,cy=math.floor(x/CELL),math.floor(y/CELL)
            # Cover the whole costmap square as well as a one-hit-cell halo.
            pad=1+math.ceil(max(0.,math.sqrt(2)*r-CELL)/CELL)
            if any((cx+dx,cy+dy) in recent for dx in range(-pad,pad+1) for dy in range(-pad,pad+1)):continue
            result[i]=0
        return result
