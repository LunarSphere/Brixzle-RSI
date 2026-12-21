"""Independent review API. Nominal transforms in original allround coordinates, mm."""
from pathlib import Path
import sys
import numpy as np
import math
from functools import lru_cache
import trimesh
import g6_design as D
import g6_station as S

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/ "gripper-support" /"gripper-comparison-4-5-6"/"benchmark"))
from cases import cases,interval

@lru_cache(None)
def meshes(p=D.Params()):
    return {key:[(n,D.to_mesh(s).apply_translation([D.offset_x(p),0,-p.pin_z])) for n,s,_ in parts]
            for key,parts in D.assembly(p).items()}

def placed(p, left_deg, right_deg, sink):
    for body,parts in meshes(p).items():
        angle = dict(frame=0, P=left_deg, M=-right_deg)[body]
        T = trimesh.transformations.rotation_matrix(math.radians(angle),(1,0,0))
        T[2,3] = p.zp - sink
        for name,m in parts:
            yield body, name, m.copy().apply_transform(T)

def poses():
    p = D.Params()
    for phase,angle,sink in [('carry',0,0),('release',p.open_deg,3.5),('withdrawn',p.open_deg,-35)]:
        yield phase, [m for _,_,m in placed(p,angle,angle,sink)]


def audit(p):
    """Manifold boolean intersections at all discrete poses, keeping intended contact separate."""
    import manifold3d as mf
    def make(m):
        out = mf.Manifold(mf.Mesh(m.vertices.astype('float32'),m.faces.astype('uint32')))
        if out.status() != mf.Error.NoError:
            raise ValueError(str(out.status()))
        return out
    brick = make(trimesh.load(HERE.parent/'22-allround/fable_allround-A.stl'))
    lower = [brick.translate([x,0,-11]) for x in (-58,58)]
    other = [brick.translate([x,y,0]) for x,y in [(-116,0),(116,0),(0,-56),(0,56)]]
    shapes = [(k,n,make(m)) for k,val in meshes(p).items() for n,m in val]
    out = []
    def collision(a,b):
        return max(0,(a^b).volume())
    for sink in (0,2,3.5,5,6):
        for a,b in [(x,x) for x in range(0,31,3)]+[(0,30),(30,0),(15,30)]:
            moving=[(k,n,m.rotate([dict(frame=0,P=a,M=-b)[k],0,0]).translate([0,0,p.zp-sink])) for k,n,m in shapes]
            own=[(f'{k}{n}-{j}{m}',collision(x,y)) for i,(k,n,x) in enumerate(moving) for j,m,y in moving[i+1:] if k!=j]
            hit=lambda items: sum(collision(x,y) for k,n,x in moving for y in items)
            out.append(dict(sink=sink,P=a,M=b,own_mm3=sum(v for _,v in own),own_pairs={k:v for k,v in own if v>.00001},brick_mm3=hit([brick]),lower_mm3=hit(lower),end_mm3=hit(other[:2]),side_mm3=hit(other[2:])))
    return out
if __name__ == '__main__':
    import json
    rows=audit(D.Params())
    print(*rows[::2],sep='\n')


@lru_cache(None)
def ratings():
    p=D.Params()
    b=D.balance(p)
    s=S.StationParams()
    floor=S.nest(s)[1]
    tip=D._r(p.finger_in,D.WING_EDGE[1]-D.seat_drop(p)-p.zp+p.finger_in-28,p.open_deg)
    station=S.lever(s)
    return dict(open_moment=b['opening_g_mm'],stop_moment=b['opening_at_stop_g_mm'],
                close_moment=b['lock_g_mm'],tip_y=tip[0],station_push=station['push_g'],
                guard_gap=D.drone_clearance(p,0.),floor=floor)


def trial(row):
    """Necessary geometric and load checks only. Missing dynamics stay null."""
    b=ratings()
    p=D.Params()
    s=S.StationParams()
    c=lambda k: abs(math.sin(math.radians(row[k])))
    tol=abs(row['tolerance_mm'])
    # Guard circular rim projected at yaw. Tilt raises one rim above its opposite.
    projected=max(abs(row['pick_x_mm']),abs(row['pick_y_mm']))+S.MOTOR_XY*c('pick_yaw_deg')
    depth_edge=70*(c('pick_roll_deg')+c('pick_pitch_deg'))
    slope=math.tan(math.radians(s.slope))
    entry_gap=min(s.capture+2+s.gap,(35+(s.capture+5)*slope+row['pick_z_mm']-30-depth_edge)/slope)
    capture=bool(projected+tol<entry_gap and slope>row['mu'])
    # Invert the lever on the descending side. Friction on the raised stub opposes the lift.
    # Nominal closed geometry. Station does not imply successful movement over the lip.
    lever=p.push_y-row['mu']*abs(p.push_z)-tol
    pivot=40/9.81
    closing=lever*b['station_push']-b['open_moment']-pivot
    # Conservative one-side estimate for gravity lock under worst transverse acceleration.
    # Extra lateral load across the COM at 31 mm below the wing, supported ±28 mm.
    q=row['accel_m_s2']/9.81+c('place_roll_deg')
    fraction=max(0,1-q*31/28)
    arm=(b['close_moment']*fraction-12.327*(p.zp-59)*q-b['open_moment']-pivot)
    thrust_required=(.0397+sum(v[0] for v in D.body_props(p).values())*.001+D.brick_body().mass_g*.001)*math.hypot(row['accel_m_s2'],9.81)
    # This estimates the basin of attraction only. It cannot certify dynamic seating.
    x=abs(row['place_x_mm'])+28*c('place_yaw_deg')+31*c('place_pitch_deg')
    y=abs(row['place_y_mm'])+58*c('place_yaw_deg')+31*c('place_roll_deg')
    basin=bool(x+tol<29 and y+tol<28)
    free=bool(min(b['open_moment'],b['stop_moment'])>pivot and b['tip_y']>28+tol)
    marks=[(capture,'rim'),(closing>0,'rocker'),(arm>0,'load'),(thrust_required<1.177,'thrust'),
           (basin,'wing basin'),(free,'free angle')]
    reason=next((tag for allow,tag in marks if not allow),'unresolved contact')
    return dict(capture=capture,station_g_mm=round(closing,3),carry_g_mm=round(arm,3),
                thrust_required_N=round(thrust_required,5),basin=basin,opening=free,
                pickup=None,transport=None,seat=None,release=None,withdraw=None,cycle=None,failure=reason)
