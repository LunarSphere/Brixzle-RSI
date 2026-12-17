"""Fresh G5 MuJoCo trials. Preserve the grasp through the change of scene."""
import argparse
from dataclasses import replace
import gzip
import json
import time
from pathlib import Path

import numpy as np
from g5_sim import Sim, Drone, Flight, D, HERE, cases, LAYOUTS, body_pose, F, B0


def cycle(s,t,row,scale=1.,record=False):
    start=time.perf_counter()
    trace1=[] if record else None
    trace2=[] if record else None
    for sim in [s,t]:
        sim.m.geom_friction[:,0]=row['mu']
        sim.scale=scale*(1+row['tolerance_mm']/7.52)
    s.bias=row['pick_z_mm']
    s.tilt0=row['pick_roll_deg'],row['pick_pitch_deg']
    f=Flight(gate=0.,tries=1)
    p=s.pickup(dx=row['pick_x_mm'],dy=row['pick_y_mm'],yaw=row['pick_yaw_deg'],frames=trace1,t_max=7.)
    result=dict(input=row,stiffness=scale,pickup=p,complete=False)
    if p['ok']:
        tr=s.transit(row['accel_m_s2'],trace1)
        result['transit']=tr
        if tr['ok']:
            t.tilt0=(row['place_roll_deg'],row['place_pitch_deg'])
            result['arrived_attitude_deg']=s.pose()[1].as_euler('xyz',degrees=True).tolist()
            # The bounded attitude controller tracks tilt until destination contact.
            q=t.place(dx=row['place_x_mm'],dy=row['place_y_mm'],yaw=row['place_yaw_deg'],
                      fl=f,frames=trace2,prior=s,height=25+row['place_z_mm'],t_max=6.)
            result['place']=q
            shifts=[]
            for j,b in enumerate(t.placed):
                shifts.append(float(np.linalg.norm(body_pose(t.d,t.info,j)[0]-F.seat_pose(B0,b)[0])))
            result['max_support_displacement_mm']=max(shifts,default=0.)
            result['complete']=bool(q['outcome']=='seated' and q['away_mm']>100 and
                                    min(q.get('arms_deg',[0]))>20 and max(shifts,default=0.)<2)
    result['wall_s']=round(time.perf_counter()-start,3)
    return result,[trace1,trace2]


def run(out,n,selection):
    out.mkdir(exist_ok=False)
    start=time.perf_counter()
    mass=json.loads((HERE/'results'/'mass-budget.json').read_text())
    scales=dict(mass['cad_scales'],carbon=sum(mass['rods_g'].values())/D.mass_table(D.Params())['parts']['carbon'])
    settings=tuple(scales.items())
    samples=list(cases())
    s=Sim(where='station',scales=settings)
    print('station',time.perf_counter()-start, 's, installed g', s.mg*1000-s.drone.mass_g,flush=True)
    for layout in selection:
        t=Sim(where=layout,scales=settings)
        inputs=[row for row in samples if row['layout']==layout]
        zero=dict(inputs[0],i=-1,mu=.35,tolerance_mm=0.,accel_m_s2=1.5)
        zero.update({k:0. for k in zero if k.startswith(('pick_','place_'))})
        jobs=[(zero,1.)]+[(r,1.) for r in inputs[33:33+n]]
        if layout=='stack':
            jobs+=[(zero,x) for x in [0.,.5,2.]]
        for row,scale in jobs:
            name=f"{layout}-{row['i']}-{scale}"
            result,frames=cycle(s,t,row,scale,True)
            result['setup_elapsed_s']=round(time.perf_counter()-start,3)
            with gzip.open(out/(name+'.json.gz'),'wt') as stream:
                json.dump(dict(result=result,frames=frames),stream,allow_nan=False)
            print(name,result,flush=True)
        del t


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('out',type=Path)
    parser.add_argument('--n',type=int,default=2)
    parser.add_argument('--layouts',nargs='+',default=['stack','foundation','overhang1','overhang2','overhang3'])
    a=parser.parse_args()
    run(a.out,a.n,a.layouts)
