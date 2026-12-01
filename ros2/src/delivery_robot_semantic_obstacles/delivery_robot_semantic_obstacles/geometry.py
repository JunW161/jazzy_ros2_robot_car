"""Pure geometry for conservative wall/object classification from 2D LiDAR.

Never treats count alone as a wall. A wall needs length, straightness and
agreement with occupied cells of the user's static map. UNKNOWN gets +5cm.
"""
from __future__ import annotations
import math
from dataclasses import dataclass

@dataclass
class Cluster:
    xy: list[tuple[float, float]]
    start: int
    finish: int


def clusters_from_scan(ranges, angle_min, angle_increment, min_range, max_range):
    clusters=[]; active=[]; start=0; previous=None
    def flush():
        nonlocal active
        if len(active)>=3: clusters.append(Cluster(active,start,start+len(active)-1))
        active=[]
    for i,value in enumerate(ranges):
        valid=math.isfinite(value) and max(min_range,0.07)<=value<=min(max_range,3.5)
        if not valid:
            flush();previous=None;continue
        angle=angle_min+i*angle_increment
        p=(value*math.cos(angle),value*math.sin(angle))
        # 6 Hz LD14P points at range can be sparse; do not bridge large gaps.
        if previous is not None:
            threshold=min(0.20,0.055+0.035*value)
            if math.dist(p,previous)>threshold:flush()
        if not active:start=i
        active.append(p); previous=p
    flush()
    return clusters


def segment_features(points):
    n=len(points)
    if n<3:return (0.0,0.0)
    cx=sum(p[0] for p in points)/n;cy=sum(p[1] for p in points)/n
    sxx=sum((p[0]-cx)**2 for p in points)/n
    syy=sum((p[1]-cy)**2 for p in points)/n
    sxy=sum((p[0]-cx)*(p[1]-cy) for p in points)/n
    tr=sxx+syy;root=math.sqrt(max(0.0,(sxx-syy)**2+4*sxy*sxy))
    biggest=(tr+root)/2;smallest=(tr-root)/2
    linearity=biggest/max(1e-12,biggest+smallest)
    length=math.dist(points[0],points[-1])
    return length,linearity


def close_to_static_occupied(x,y,grid, radius_m=0.10):
    """Occupied map lookup with origin rotation; unknown cells are not a wall."""
    width=grid['width'];height=grid['height'];res=grid['resolution']
    ox,oy,theta=grid['origin'];c=math.cos(theta);s=math.sin(theta)
    dx=x-ox;dy=y-oy
    gx=(c*dx+s*dy)/res;gy=(-s*dx+c*dy)/res
    ix=int(math.floor(gx));iy=int(math.floor(gy))
    radius=int(math.ceil(radius_m/res))
    data=grid['data']
    for row in range(max(0,iy-radius),min(height,iy+radius+1)):
        for col in range(max(0,ix-radius),min(width,ix+radius+1)):
            if (col+0.5-gx)**2+(row+0.5-gy)**2 <= (radius_m/res+0.8)**2:
                if data[row*width+col]>=65:return True
    return False



def static_wall_line_support(points, grid, *, map_radius=0.075, span=0.90):
    """Confirm short straight scan fragments belong to a LONG static-map wall.

    Test extrapolations along the observed tangent in both directions;
    isolated occupied boxes and unsupported scan fragments cannot pass.
    True-wall detection is map-verified, not a LiDAR point-count shortcut.
    """
    if grid is None or len(points) < 5 or span < 0.8:
        return False
    x0,y0=points[0]; x1,y1=points[-1]
    dx=x1-x0;dy=y1-y0
    length=math.hypot(dx,dy)
    if length < 0.12:
        return False
    ux,uy=dx/length,dy/length
    mx=sum(p[0] for p in points)/len(points)
    my=sum(p[1] for p in points)/len(points)
    # Require continuous STATIC occupied map support on BOTH half-rays.
    for side in (-1,1):
        checks=0;hits=0
        for step in range(1,10):
            distance=step*span/18.0
            checks+=1
            if close_to_static_occupied(mx+side*ux*distance,
                                        my+side*uy*distance,grid,map_radius):
                hits+=1
        if hits<8:
            return False
    return True

def classify_cluster(points, grid, *, min_wall_len=0.80, min_linearity=0.965, wall_match_radius=0.10):
    """Fail-safe: without map corroboration this is OBJECT/UNKNOWN."""
    length,straightness=segment_features(points)
    if grid is None or len(points)<5 or straightness<min_linearity:
        return 'OBJECT'
    agreement=sum(close_to_static_occupied(x,y,grid,wall_match_radius) for x,y in points)/len(points)
    if agreement < 0.80:
        return 'OBJECT'
    if length >= min_wall_len and len(points)>=8:
        return 'WALL'
    # A short corner/occluded segment may still be a wall if the UNCHANGED
    # static map shows a long continuous line in both directions. This prevents
    # semantic object Keepout from fattening a known mapped wall by +5cm.
    if length>=0.12 and straightness>=0.985 and static_wall_line_support(points,grid):
        return 'WALL'
    return 'OBJECT'


def mark_expanded_points(mask, grid, points, clearance=0.05):
    """Object-only dynamic mask, discretized to cells (conservative 5cm)."""
    w=grid['width'];h=grid['height'];r=grid['resolution'];ox,oy,angle=grid['origin']
    c=math.cos(angle);s=math.sin(angle)
    # Expand center by 5cm + a half cell for conservative grid rasterization.
    cells=int(math.ceil((clearance+0.5*r)/r))
    for x,y in points:
        dx=x-ox;dy=y-oy
        gx=(c*dx+s*dy)/r;gy=(-s*dx+c*dy)/r
        ix=int(math.floor(gx));iy=int(math.floor(gy))
        for row in range(max(0,iy-cells),min(h,iy+cells+1)):
            for col in range(max(0,ix-cells),min(w,ix+cells+1)):
                if (col+0.5-gx)**2+(row+0.5-gy)**2 <= ((clearance+0.8*r)/r)**2:
                    mask[row*w+col]=100
    return mask


def yaw_from_quaternion(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def transform_points(points,tx,ty,yaw):
    c=math.cos(yaw);s=math.sin(yaw)
    return [(tx+c*x-s*y,ty+s*x+c*y) for x,y in points]
