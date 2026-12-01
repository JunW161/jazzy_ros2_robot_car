"""Conservative *map-only* footprint diagnostics for Web Nav2 preflight.

This does not replace planner's actual costmap collision checker. No ROS imports,
no map modifications, no command publishing. All coordinates in metres.
"""
from __future__ import annotations
import math


def _yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def _index(grid, x, y):
    info=grid.info
    res=float(info.resolution)
    if not 0<res<1 or not 0<int(info.width)*int(info.height)<=5000000:
        return None
    a=_yaw(info.origin.orientation)
    dx,dy=x-info.origin.position.x,y-info.origin.position.y
    u=math.cos(a)*dx+math.sin(a)*dy
    v=-math.sin(a)*dx+math.cos(a)*dy
    ix,iy=math.floor(u/res),math.floor(v/res)
    if ix<0 or iy<0 or ix>=info.width or iy>=info.height:
        return None
    return ix,iy


def analyze(grid, x, y, theta, *, length=0.14, width=0.14, padding=0.01):
    """Sample 20x20 cm footprint at <=half-cell spacing; count UNIQUE obstructed cells.

    Only blocked occupancy >=99 or unknown (<0) or outside-map are unsafe;
    inflation is checked separately by Nav2 and may reject a map-free pose.
    'blocked_samples' counts multiple points in one cell and is NOT 'number of cells'.
    """
    if not all(math.isfinite(float(v)) for v in (x,y,theta,length,width,padding)):
        return {'checked':False,'blocked':False,'reason':'nonfinite_pose'}
    if grid.header.frame_id.lstrip('/') != 'map':
        return {'checked':False,'blocked':False,'reason':'map_frame_mismatch'}
    if len(grid.data)!=int(grid.info.width)*int(grid.info.height):
        return {'checked':False,'blocked':False,'reason':'bad_map_data'}
    res=float(grid.info.resolution)
    if not 0<res<1:
        return {'checked':False,'blocked':False,'reason':'bad_resolution'}
    hx,hy=length/2+padding,width/2+padding
    nx=max(3,math.ceil(4*hx/res)+1)
    ny=max(3,math.ceil(4*hy/res)+1)
    cs,ss=math.cos(theta),math.sin(theta)
    center_idx=_index(grid,x,y)
    center_val=int(grid.data[center_idx[1]*grid.info.width+center_idx[0]]) if center_idx else None
    bad={'occupied':set(),'unknown':set(),'outside':set()}
    exemplars=[]
    samples=0
    for i in range(nx):
        bx=-hx+2*hx*i/(nx-1)
        for j in range(ny):
            by=-hy+2*hy*j/(ny-1)
            wx=x+cs*bx-ss*by; wy=y+ss*bx+cs*by
            idx=_index(grid,wx,wy)
            if idx is None:
                key=('outside',round(wx,4),round(wy,4))
                kind='outside'
            else:
                val=int(grid.data[idx[1]*grid.info.width+idx[0]])
                kind='unknown' if val<0 else 'occupied' if val>=99 else None
                key=idx
            if kind:
                samples+=1
                bad[kind].add(key)
                if len(exemplars)<10:
                    exemplars.append({'kind':kind,'cell':list(key) if kind!='outside' else None,
                                      'body_x':round(bx,3),'body_y':round(by,3),
                                      'map_x':round(wx,3),'map_y':round(wy,3)})
    return {'checked':True,'blocked':bool(samples),
            'blocked_samples':samples,'occupied_cells':len(bad['occupied']),
            'unknown_cells':len(bad['unknown']),'outside_samples':len(bad['outside']),
            'center_occupancy':center_val,'examples':exemplars,
            'footprint_length':length,'footprint_width':width,'padding':padding,
            'resolution':res}
