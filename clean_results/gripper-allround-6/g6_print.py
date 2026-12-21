"""X2D production geometry. Prints use the repository's original Bambu Studio project writer."""
import sys
import json
import time
from pathlib import Path
import argparse
import zipfile
import cadquery as cq
from shapely.geometry import box,Point
import g6_design as D
import g6_station as S

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/ "gripper-support" /'gripper-allround'))
import make_3mf as M

VARIANTS={'lightweight':(1.6,2,12),'balanced':(2.,3,18),'reinforced':(2.4,4,30)}

def build(style, ground=True, export=None):
    thickness,walls,fill=VARIANTS[style]
    p=D.Params(arm_t=thickness)
    group={}
    def put(name,m,k,loops,density,folder):
        m.apply_translation([-m.bounds[:,0].mean(),-m.bounds[:,1].mean(),-m.bounds[0,2]])
        if not m.is_volume:
            raise ValueError(name)
        conf={'wall_loops':str(loops),'sparse_infill_density':str(density)+'%',
              'sparse_infill_pattern':'gyroid' if density<100 else 'zig-zag',
              'enable_support':'0','brim_type':'no_brim'}
        group[name]=(m,k,conf)
        if export:
            m.export(export/'print'/'stls'/f'{name}-x{k}.stl')
            m.export(export/folder/f'{name}-x{k}.stl')
    put('arm',D.sheet(D.arm_profile(p),p.arm_t),4,walls,fill,'gripper')
    put('hub',D.sheet(D.hub_profile(p),p.arm_t),2,walls,fill,'gripper')
    put('spine',D.sheet(D.spine_profile(p,D.offset_x(p)),3.2),1,walls,fill,'gripper')
    put('plate',D.to_mesh(D.plate_solid(p)),1,walls,fill,'gripper')
    def arrange(title,names):
        return (title,M.pack([(n,M.outline(group[n][0])) for n in names]))
    plates=[arrange('1 Airborne PLA',[n for n,(_,k,_) in group.items() for _ in range(k)])]
    if export:
        for n,(solid,k) in D.printed_parts(p).items():
            solid.exportStep(str(export/'gripper'/f'{n}-x{k}.step'))
    if ground:
        s=S.StationParams()
        station=S.printed_parts(p,s)
        station['base']=(S.base_plate(p,s),1)
        for n,(solid,k) in station.items():
            rocker=n=='see-saw'
            put(n,D.to_mesh(solid),k,3 if n!='base' else 2,100 if rocker else 12,'station')
            if export:
                solid.exportStep(str(export/'station'/f'{n}-x{k}.step'))
        coupon=box(0,0,46,9)
        for x,diam in zip((5,14,23,32,41),(2.05,2.1,2.2,2.25,2.3)):
            coupon=coupon.difference(Point(x,4.5).buffer(diam/2))
        coupon=coupon.difference(box(0,0,2,2))
        put('pin-gauge',D.sheet(coupon,p.arm_t),1,3,20,'gripper')
        if export:
            D._extrude(coupon,p.arm_t).exportStep(str(export/'gripper'/'pin-gauge-x1.step'))
        rails=[('rib',x,128.,0) for x in (53,103,153,203)]
        plates.extend([arrange('2 Station tray PLA',['base']),('3 Station guides PLA',rails),
            ('4 Remaining guides PLA',rails),arrange('5 Rockers and nest PLA',['nest','see-saw-stand','see-saw','see-saw']),
            arrange('6 Pin gauge PLA',['pin-gauge'])])
    return group,plates


def project(style,path,final=False):
    ps,plates=build(style,ground=final,export=HERE if final else None)
    M.write(path,ps,plates)
    with zipfile.ZipFile(path) as reader:
        parts={f:reader.read(f) for f in reader.namelist()}
    parts['3D/3dmodel.model']=parts['3D/3dmodel.model'].replace(b'Weight-locked tongs and pickup base',b'G6 gravity tongs and PLA gravity rockers')
    parts['Metadata/project_settings.config']=(HERE/'bambu-x2d-settings.json').read_bytes()
    with zipfile.ZipFile(path,'w',zipfile.ZIP_DEFLATED) as output:
        for k,v in parts.items():
            output.writestr(k,v)
    return {n:dict(count=k,CAD_g_each=m.volume*D.PLA,settings=c) for n,(m,k,c) in ps.items()}


if __name__=='__main__':
    t=time.monotonic()
    parser=argparse.ArgumentParser()
    parser.add_argument('--sweep',type=Path)
    arg=parser.parse_args()
    if arg.sweep:
        arg.sweep.mkdir(parents=True,exist_ok=False)
        rows={s:project(s,arg.sweep/f'{s}.3mf') for s in VARIANTS}
        (arg.sweep/'variants.json').write_text(json.dumps(rows,indent=2,allow_nan=False))
    else:
        rows=project('lightweight',HERE/'print'/'gripper6.3mf',True)
        (HERE/'print'/'parts.json').write_text(json.dumps(rows,indent=2,allow_nan=False))
    print('Elapsed',time.monotonic()-t)
