"""A two-crest keyway fork. CAD frame = allround STL, mm. Originals remain read-only."""
from pathlib import Path
from functools import cache
import sys
import math
import json
import time
import zipfile
import numpy as np
import cadquery as cq
import trimesh
from shapely.geometry import box, Polygon, Point
from shapely.ops import unary_union
from shapely import affinity

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE.parent/'gripper-allround-2'))
sys.path.insert(0, str(HERE.parent/'gripper-allround'))
import g2_make_3mf as M
import design as D
import station as S
from brixzle.families import builders as B

PEAKS = (-8.,50.)
Z = 94.
XC = 2.
SHIFT = 6.4
SLACK = 4.
TIP = 24.4
KEY = 22.6
SLOPE = math.tan(math.radians(40))
GRADES = {'light':(1.4,1.8,2.4,4.8,1.6,2,'10%'),
          'balanced':(1.8,2.,2.8,5.6,1.8,3,'15%'),
          'reinforced':(2.4,2.4,3.2,6.4,2.,4,'25%')}
FINAL = 'balanced'

def extr(poly,t):
    return D._extrude(poly,t)

@cache
def stock():
    return B.solid(D.FAMILY,D.BRICK,D.FAMILY.parts[0])

@cache
def brick():
    tools=[cq.Workplane('XY').box(7.2,12,50).translate((x-SHIFT,y*(KEY+6),52)).val()
           for x in PEAKS for y in [-1,1]]
    return stock().cut(*tools).clean()

def tip_z(y,w):
    return 61.23472 - w/2 + (y-28)*SLOPE

def yoke_parts(w,h):
    # Planar XY printed as y,z. Constant-slope seat. No sacrificial bridges.
    out=[box(-32,75,32,78.8)]
    for s in [1,-1]:
        def flip(poly):
            return affinity.scale(poly,s,1,origin=(0,0))
        def bottom(y):
            return tip_z(y,w)-h
        out.extend(flip(i) for i in [
            Polygon([(29.4,75.1),(32,75.1),(32,bottom(32)),(29.4,bottom(29.4))]),
            Polygon([(TIP,bottom(TIP)),(32,bottom(32)),(32,bottom(32)+h),(TIP,bottom(TIP)+h)]),
            Polygon([(25,75.1),(30,70.1),(30,75.1)]),
            Polygon([(29.5,tip_z(29.5,w)+2.1),(28.3,tip_z(28.3,w)),(29.5,tip_z(29.5,w))]),
            Polygon([(1.7,75.1),(1.7,72.4),(17,75.1)]),
        ])
    return out

@cache
def airborne(grade=FINAL):
    if grade not in GRADES:
        raise ValueError('choose light, balanced or reinforced')
    w,h,t,depth,p,_,_=GRADES[grade]
    yoke=unary_union(yoke_parts(w,h)).difference(box(-t/2-.15,76.8,t/2+.15,80))
    spine=unary_union([box(-11,75,53,75+depth),box(XC-4.8,76,XC+4.8,Z-5),
                       box(XC-3.75,Z-6,XC+3.75,Z-5+p-.05),
                       Polygon([(XC-9,79),(XC+10,79),(XC+4.8,84),(XC-4.8,84)])])
    for x in PEAKS:
        spine=spine.difference(box(x-w/2-.15,74,x+w/2+.15,77.0))
    plate=cq.Workplane('XY').box(10,37,p).translate((XC,0,Z-5+p/2))
    for y in [-15,15]:
        plate=plate.union(cq.Workplane('XY',origin=(XC,y,Z-5+p-.1)).circle(2.8).extrude(3.8-p))
        plate=plate.cut(cq.Workplane('XY',origin=(XC,y,Z-6)).circle(1.15).extrude(6))
    plate=plate.cut(cq.Workplane('XY').box(7.8,t+.3,6).translate((XC,0,Z-3)))
    return {'fork':(extr(yoke,w),2),'spine':(extr(spine,t),1),'mount':(plate.val(),1)}

def air_parts(grade=FINAL):
    a=airborne(grade)
    return [a['mount'][0],a['spine'][0].rotate((0,0,0),(1,0,0),90),
            *[a['fork'][0].rotate((0,0,0),(1,1,1),120).translate((x,0,0)) for x in PEAKS]]

@cache
def nest():
    pieces,z0=S.nest(S.StationParams())
    return S._hull(pieces[0]).fuse(*[S._hull(p) for p in pieces[1:]]).clean(),z0

def guides():
    # X guides bound the slide between -SHIFT and 0. Y guides also carry the landing struts.
    for sign in [-1,1]:
        for mid in [-35.4,35.4]:
            yield 'stop',sign,XC+(-SHIFT if sign<0 else 0),mid,8
            yield 'saddle',sign,0,XC-SHIFT/2+mid,14

def rib_shapes(name):
    r=70.3
    floor=nest()[1]
    z=Z-SLACK+4.7
    top=z+29
    shapes=[box(r,floor,r+10,top),
            Polygon([(r,top),(r+23,top+39),(r+28,top+39),(r+10,top-6),(r,top-4)])]
    if name=='saddle':
        shapes.append(Polygon([(65,z),(r+1,z),(r+1,z-10),(65,z-2.5)]))
    return shapes

def feet():
    yield box(-58,-11,58,11)
    for name,sign,base,mid,t in guides():
        a,b=sorted([base+sign*70.3,base+sign*80.3])
        if name=='stop':
            yield box(a,mid-t/2,b,mid+t/2)
        else:
            yield box(mid-t/2,a,mid+t/2,b)

@cache
def station():
    pads=list(feet())
    frame=box(-88,-84,86,84).difference(box(-68,-67,66,67))
    poly=unary_union([frame,box(-72,-14,72,14),*[p.buffer(3,join_style=2) for p in pads]])
    base=extr(poly,4).translate((0,0,nest()[1]))
    for p in pads:
        base=base.cut(extr(p.buffer(.22,join_style=2),3).translate((0,0,nest()[1]+1.5)))
    return {'frame':(base,1),'nest':(nest()[0],1),'stop':(extr(unary_union(rib_shapes('stop')),8),4),
            'saddle':(extr(unary_union(rib_shapes('saddle')),14),4)}

def station_parts():
    a=station()
    out=[a[n][0] for n in ('frame','nest')]
    for name,sign,base,mid,t in guides():
        rib=a[name][0].rotate((0,0,0),(1,0,0),90)
        angle=(0 if sign>0 else 180)+(90 if name=='saddle' else 0)
        out.append(rib.rotate((0,0,0),(0,0,1),angle).translate((base,mid,0) if name=='stop' else (mid,base,0)))
    return out

def lay(s):
    mesh=D.to_mesh(s)
    lo,hi=mesh.bounds
    mesh.apply_translation([-(lo[0]+hi[0])/2,-(lo[1]+hi[1])/2,-lo[2]])
    return mesh

def create(grade,path,air_only=False):
    w,h,t,depth,p,loops,density=GRADES[grade]
    air=airborne(grade)
    objects=air.copy()
    plates=[('01 Airborne PLA',[('fork',128,85,0),('fork',128,122,0),('spine',128,159,0),('mount',186,126,0)])]
    if not air_only:
        gauge=box(-21,-7,21,7).difference(box(-13,0,-5.8,8)).difference(box(0,-1,7.8,t-.7)).difference(Point(15,0).buffer(1.15,32))
        objects.update(station())
        objects.update({'keyway-brick':(brick(),1),'fit-gauge':(extr(gauge,p),1)})
        plates.extend([('02 Keyway brick PLA',[('keyway-brick',128,128,0)]),
                       ('03 Receiver PLA',[('frame',128,104,0),('nest',128,215,0)]),
                       ('04 Guide stops PLA',[('stop',52+i*50,128,0) for i in range(4)]),
                       ('05 Landing saddles PLA',[('saddle',52+i*50,128,0) for i in range(4)]),
                       ('06 Coupon PLA',[('fit-gauge',128,128,0)])])
    ps={}
    for name,(s,k) in objects.items():
        m=lay(s)
        assert len(s.Solids())==1 and m.is_volume, (name,len(s.Solids()),m.is_volume)
        config=dict(sparse_infill_density='12%',sparse_infill_pattern='gyroid',wall_loops='2',brim_type='no_brim')
        if name in air or name=='fit-gauge':
            config.update(wall_loops=str(loops),sparse_infill_density=density,outer_wall_speed='60',inner_wall_speed='90')
        if name=='keyway-brick':
            config.update(wall_loops='3',enable_support='1',support_type='tree(auto)',brim_type='outer_only',brim_width='5')
        if name=='nest':
            config.update(wall_loops='3')
        ps[name]=(m,k,config)
        if not air_only:
            folder='gripper' if name in air else 'brick' if name=='keyway-brick' else 'station' if name!='fit-gauge' else 'print/stls'
            f=HERE/folder/f'{name}-x{k}'
            s.exportStep(str(f)+'.step')
            D.to_mesh(s).export(str(f)+'.stl')
            m.export(HERE/'print/stls'/f'{name}-x{k}.stl')
    M.write(path,ps,plates)
    profile=json.loads((M.HERE/'bambu-x2d-settings.json').read_text())
    profile.update(wall_generator='arachne',brim_type='no_brim')
    with zipfile.ZipFile(path) as z:
        data={f:z.read(f) for f in z.namelist()}
    data['3D/3dmodel.model']=data['3D/3dmodel.model'].replace(b'Weight-locked tongs and pickup base',b'G4 Keyway fork and receiver')
    data['Metadata/project_settings.config']=json.dumps(profile,indent=2)
    with zipfile.ZipFile(path,'w',zipfile.ZIP_DEFLATED) as z:
        for f,b in data.items():
            z.writestr(f,b)
    if not air_only:
        (HERE/'bambu-x2d-settings.json').write_text(data['Metadata/project_settings.config'])
    return {n:dict(quantity=k,cad_g=s.Volume()*.00124,bounds_mm=ps[n][0].extents.tolist()) for n,(s,k) in objects.items()}

if __name__=='__main__':
    start=time.monotonic()
    if len(sys.argv)>1:
        target=Path(sys.argv[1])
        target.mkdir(parents=True,exist_ok=False)
        grades={g:create(g,target/f'{g}.3mf',True) for g in GRADES}
        (target/'cad.json').write_text(json.dumps(grades,indent=2))
        print(grades)
    else:
        stats=create(FINAL,HERE/'print/gripper4.3mf')
        print(stats)
        (HERE/'results/cad.json').write_text(json.dumps(stats,indent=2))
    print('CAD + project seconds',time.monotonic()-start)
