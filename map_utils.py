"""PCD preview and ROS occupancy rendering, without extra pip dependencies."""
import math
import struct
import zlib


def png_rgb(width, height, pixels):
    def chunk(kind, data):
        return struct.pack('!I', len(data)) + kind + data + struct.pack('!I', zlib.crc32(kind + data) & 0xffffffff)
    rows = b''.join(b'\0' + pixels[y * width * 3:(y + 1) * width * 3] for y in range(height))
    return b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('!2I5B', width, height, 8, 2, 0, 0, 0)) + chunk(b'IDAT', zlib.compress(rows, 3)) + chunk(b'IEND', b'')


def lzf_decode(data, expected):
    out = bytearray()
    i = 0
    while i < len(data):
        ctrl = data[i]
        i += 1
        if ctrl < 32:
            size = ctrl + 1
            out.extend(data[i:i + size])
            i += size
        else:
            size = ctrl >> 5
            offset = (ctrl & 31) << 8
            if size == 7:
                size += data[i]
                i += 1
            offset += data[i]
            i += 1
            ref = len(out) - offset - 1
            if ref < 0:
                raise ValueError('Invalid LZF back reference')
            for j in range(size + 2):
                out.append(out[ref + j])
        if len(out) > expected:
            raise ValueError('Invalid LZF length')
    if len(out) != expected:
        raise ValueError('Incomplete compressed PCD')
    return bytes(out)


def pcd_xyz(path, max_points=180000):
    with open(path, 'rb') as f:
        header = {}
        while True:
            line = f.readline()
            if not line:
                raise ValueError('Missing PCD data')
            parts = line.decode('ascii').strip().split()
            if not parts or parts[0].startswith('#'):
                continue
            header[parts[0]] = parts[1:]
            if parts[0] == 'DATA':
                break
        fields = header['FIELDS']
        sizes = list(map(int, header['SIZE']))
        counts = list(map(int, header.get('COUNT', ['1'] * len(fields))))
        n = int(header.get('POINTS', [str(int(header['WIDTH'][0]) * int(header.get('HEIGHT', ['1'])[0]))])[0])
        if not 0 < n <= 10000000:
            raise ValueError('PCD point count out of bounds')
        offsets, stride = {}, 0
        for name, size, count, kind in zip(fields, sizes, counts, header['TYPE']):
            if name in ('x', 'y', 'z') and (size != 4 or count != 1 or kind != 'F'):
                raise ValueError('Preview requires float32 XYZ')
            offsets[name] = stride
            stride += size * count
        mode = header['DATA'][0]
        if mode == 'ascii':
            indices=[sum(counts[:fields.index(k)]) for k in ('x','y','z')]
            step=max(1,n//max_points) if max_points else 1
            points=[];seen=0
            for line in f:
                columns=line.split()
                if not columns:continue
                if seen%step==0:
                    p=tuple(float(columns[i]) for i in indices)
                    if all(math.isfinite(v) for v in p):points.append(p)
                seen+=1
                if seen>=n:break
            if seen!=n:raise ValueError('Incomplete ASCII PCD')
            return points
        if mode == 'binary_compressed':
            compressed, raw = struct.unpack('<II', f.read(8))
            if raw != n * stride or raw > 320000000 or compressed>raw+raw//8+1024:
                raise ValueError('Invalid PCD size')
            data = lzf_decode(f.read(compressed), raw)
            def xyz(i):
                return tuple(struct.unpack_from('<f', data, offsets[k] * n + i * 4)[0] for k in ('x', 'y', 'z'))
        elif mode == 'binary':
            data = f.read(n * stride)
            def xyz(i):
                return tuple(struct.unpack_from('<f', data, i * stride + offsets[k])[0] for k in ('x', 'y', 'z'))
        else:
            raise ValueError('Unsupported PCD encoding: ' + mode)
        step=max(1,n//max_points) if max_points else 1
        return [p for p in (xyz(i) for i in range(0, n, step)) if all(math.isfinite(x) for x in p)]


def preview_pcd(path, pts=None):
    pts = pcd_xyz(path) if pts is None else pts
    if not pts:
        raise ValueError('Empty PCD')
    xmin, xmax = min(p[0] for p in pts) - .5, max(p[0] for p in pts) + .5
    ymin, ymax = min(p[1] for p in pts) - .5, max(p[1] for p in pts) + .5
    resolution = max(.04, (xmax - xmin) / 1200, (ymax - ymin) / 1200)
    width, height = math.ceil((xmax - xmin) / resolution), math.ceil((ymax - ymin) / resolution)
    pixels = bytearray(bytes((235, 241, 245)) * width * height)
    zmin, zmax = min(p[2] for p in pts), max(p[2] for p in pts)
    for x, y, z in pts:
        col, row = int((x - xmin) / resolution), height - 1 - int((y - ymin) / resolution)
        if 0 <= col < width and 0 <= row < height:
            t = (z - zmin) / max(.1, zmax - zmin)
            j = (row * width + col) * 3
            pixels[j:j + 3] = bytes((int(32 + 40 * t), int(84 + 65 * t), int(105 + 65 * t)))
    meta = dict(width=width, height=height, resolution=resolution, origin=dict(x=xmin, y=ymin, yaw=0), frame='map', source='pcd_preview', navigable=False, points=len(pts))
    return meta, png_rgb(width, height, pixels)


def encode_cloud(points, frame='map', source='saved_pcd'):
    """XYZ float32 little endian; independent of the navigation occupancy grid."""
    points = [p for p in points if len(p) == 3 and all(math.isfinite(v) for v in p)]
    if not points:
        raise ValueError('Empty point cloud')
    bounds = dict(min=[min(p[k] for p in points) for k in range(3)],
                  max=[max(p[k] for p in points) for k in range(3)])
    data = bytearray(len(points) * 12)
    for i, point in enumerate(points):
        struct.pack_into('<fff', data, i * 12, *point)
    return dict(count=len(points), frame=frame, source=source, bounds=bounds,
                ground_z=estimate_ground_z(points), encoding='float32-le-xyz', stride=12), bytes(data)


def grid_png(width, height, cells):
    if width * height != len(cells) or width * height > 16000000:
        raise ValueError('Invalid occupancy dimensions')
    pixels = bytearray(width * height * 3)
    for row in range(height):
        for col in range(width):
            value = cells[(height - 1 - row) * width + col]
            color = (210, 221, 229) if value < 0 else ((36, 55, 67) if value >= 65 else (248, 250, 251))
            j = (row * width + col) * 3
            pixels[j:j + 3] = bytes(color)
    return png_rgb(width, height, pixels)


def world_cell(meta, x, y):
    origin = meta['origin']
    dx, dy, yaw = x - origin['x'], y - origin['y'], origin.get('yaw', 0)
    return (math.floor((math.cos(yaw) * dx + math.sin(yaw) * dy) / meta['resolution']),
            math.floor((-math.sin(yaw) * dx + math.cos(yaw) * dy) / meta['resolution']))


ROBOT_RADIUS = .28


def footprint_grid_issue(meta,cells,x,y,radius=ROBOT_RADIUS,occupied_threshold=65):
    """First blocked cell intersecting a circular footprint, in grid coordinates.

    Check cell squares, including their edges, rather than only the center cell
    or a sparse perimeter. Unknown space and outside-map space are blocked too.
    """
    o=meta['origin'];a=o.get('yaw',0);c,s=math.cos(a),math.sin(a)
    dx,dy=x-o['x'],y-o['y'];gx,gy=c*dx+s*dy,-s*dx+c*dy
    r=meta['resolution'];w,h=meta['width'],meta['height']
    for row in range(math.floor((gy-radius)/r),math.floor((gy+radius)/r)+1):
        for col in range(math.floor((gx-radius)/r),math.floor((gx+radius)/r)+1):
            sx=max(col*r-gx,0.,gx-(col+1)*r)
            sy=max(row*r-gy,0.,gy-(row+1)*r)
            if sx*sx+sy*sy>radius*radius:continue
            value=cells[row*w+col] if 0<=col<w and 0<=row<h else None
            if value is None or value<0 or value>=occupied_threshold:
                kind='outside' if value is None else 'unknown' if value<0 else 'occupied'
                wx,wy=(col+.5)*r,(row+.5)*r
                return dict(kind=kind,cell=[col,row],value=value,
                            x=o['x']+c*wx-s*wy,y=o['y']+s*wx+c*wy,radius=radius)
    return None


def align_grid(grid, tx=0, ty=0, angle=0):
    """Resample a ROS occupancy grid into axis-aligned global map coordinates."""
    m=grid['meta'];o=m['origin'];r=m['resolution'];yaw=o.get('yaw',0)+angle
    c,s=math.cos(angle),math.sin(angle)
    ox,oy=tx+c*o['x']-s*o['y'],ty+s*o['x']+c*o['y']
    c,s=math.cos(yaw),math.sin(yaw)
    corners=[(ox+c*x-s*y,oy+s*x+c*y) for x in (0,m['width']*r) for y in (0,m['height']*r)]
    xmin,ymin=min(p[0] for p in corners),min(p[1] for p in corners)
    xmax,ymax=max(p[0] for p in corners),max(p[1] for p in corners)
    w,h=math.ceil((xmax-xmin)/r-1e-8),math.ceil((ymax-ymin)/r-1e-8)
    if w*h>4000000:raise ValueError('Aligned map exceeds four million cells')
    result=[-1]*(w*h)
    for y in range(h):
        for x in range(w):
            dx,dy=xmin+(x+.5)*r-ox,ymin+(y+.5)*r-oy
            col,row=math.floor((c*dx+s*dy)/r),math.floor((-s*dx+c*dy)/r)
            if 0<=col<m['width'] and 0<=row<m['height']:result[y*w+x]=grid['cells'][row*m['width']+col]
    meta=dict(m,width=w,height=h,origin=dict(x=xmin,y=ymin,yaw=0),frame='map',source='occupancy',navigable=True,topic='/map_2d')
    return dict(meta=meta,cells=result)


def occupied_cells(meta, cells, threshold=65, limit=20000):
    """Bounded deterministic sample of occupied cell centers (rotated grids too)."""
    from array import array
    indices=array('I',(i for i,v in enumerate(cells) if v>=threshold))
    count=len(indices);n=min(limit,count);o=meta['origin'];r=meta['resolution']
    c,s=math.cos(o.get('yaw',0)),math.sin(o.get('yaw',0));points=[]
    for j in range(n):
        i=indices[j*count//n];x=(i%meta['width']+.5)*r;y=(i//meta['width']+.5)*r
        points.append([round(o['x']+c*x-s*y,3),round(o['y']+s*x+c*y,3)])
    return dict(resolution=r,frame=meta.get('frame','map'),cells=points)


def estimate_ground_z(points):
    """Conservative low-height mode estimate; no plane fit or external deps.

    Require a substantial, narrow low mode. Sloped/noisy surfaces without a
    dominant horizontal floor fall back to the legacy projection interval.
    """
    if len(points)<100:return None
    zs=sorted(p[2] for p in points if math.isfinite(p[2]))
    if len(zs)<100 or zs[-1]-zs[0]<.8:return None
    low=zs[len(zs)//100];upper=low+min(.7,(zs[-1]-low)*.4)
    bins={}
    for z in zs:
        if low<=z<=upper:
            key=math.floor(z/.05);bins[key]=bins.get(key,0)+1
    if not bins:return None
    peak=max(bins,key=lambda k:(bins[k]+bins.get(k+1,0),-k))
    members=[z for z in zs if peak*.05<=z<(peak+2)*.05]
    if len(members)<max(30,len(zs)*.08):return None
    return round(members[len(members)//2],3)


def filter_live_obstacles(points, transform, ground_z=None, max_range=3.5, max_points=3000, full_points=None):
    """Transform sensor XYZ to map; range is horizontal distance from sensor.

    transform is (3x3 rotation, XYZ translation). Return (metadata, raw LE XYZ).
    Height limits are map coordinates; sample uniformly in input order.
    Optional full_points receives every valid XYZ before display sampling.
    """
    rotation, translation = transform
    if max_points < 0 or max_range < .20:
        raise ValueError('Invalid live cloud limits')
    z_min, z_max = ((round(ground_z + .15, 10), round(ground_z + 1.45, 10))
                    if ground_z is not None and math.isfinite(ground_z) else (-1.08, .20))
    selected = []
    for point in points:
        if len(point) != 3 or not all(math.isfinite(v) for v in point):
            continue
        xyz = tuple(sum(rotation[k][j] * point[j] for j in range(3)) + translation[k] for k in range(3))
        distance = math.hypot(xyz[0] - translation[0], xyz[1] - translation[1])
        if all(math.isfinite(v) for v in xyz) and .20 <= distance <= max_range and z_min <= xyz[2] <= z_max:
            selected.append(xyz)
    if full_points is not None:full_points.extend(selected)
    n = min(len(selected), max_points)
    data = b''.join(struct.pack('<fff', *selected[i * len(selected) // n]) for i in range(n))
    return dict(count=n, frame='map', z_min=z_min, z_max=z_max,
                encoding='float32-le-xyz', stride=12), data
