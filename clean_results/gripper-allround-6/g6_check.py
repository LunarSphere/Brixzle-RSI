"""Write mechanical calculations, 3D clearances and diagnostic screens, never mechanical pass rates."""
from collections import Counter
from dataclasses import asdict
from datetime import datetime,timezone
import math
import json
from pathlib import Path
from time import monotonic
import sys
import numpy as np
import g6_design as D
import g6_station as S
from g6_review import HERE,cases,trial,ratings,audit


def engineering():
    p=D.Params()
    s=S.StationParams()
    m=D.mass_table(p)
    b=D.balance(p)
    side={}
    props=D.body_props(p)
    for k,(mass,c,I) in props.items():
        side[k]=dict(mass_g=mass,com_mm=c.tolist(),inertia_kg_m2=(I*1e-9).tolist())
    g=sum(q[0] for q in props.values())
    table=[]
    for pair,sign in [('P',1),('M',-1)]:
        m0,c,_=props[pair]
        for deg in range(0,31,3):
            y,z=D._r(c[1]*sign,c[2]-p.pin_z,deg)
            table.append(dict(side=pair,deg=deg,open_g_mm=-m0*y,energy_mJ=(c[2]-p.pin_z-z)*m0*.00981))
    nominal_g=g+m['brick']
    p_load=nominal_g+2.7
    l=b['lock_g_mm']*2/m['brick']
    friction=40/9.81
    high=max(x['open_g_mm'] for x in table)
    low=min(x['open_g_mm'] for x in table)
    def beam(t,F):
        # Straight, end-loaded beam estimate. mm, N, MPa.
        h=2.1
        L=34.
        return dict(force_N=F,root_MPa=6*F*L/(t*h*h),deflection_mm=4*F*L**3/(2300*t*h**3))
    return dict(params=asdict(p),label="predicted, quasi-static 2D and CAD mass properties, printed mass from X2D",cad=m,
                slice_each_g=D.sliced_masses(),sliced_assembled_g=g,brick_g=m['brick'],payload_g=nominal_g,
                lighthouse_payload_g=p_load,headroom_g=40-p_load,no_deck_headroom_g=40-nominal_g,
                hover_N=(p_load+37)*.00981,hover_thrust_ratio=1.177/((p_load+37)*.00981),
                total_com_mm=D.combined_com(p).tolist(),axis_x_mm=D.offset_x(p),stations=D.stations(p),
                rods_mm=D.rods(p),rod_g={n:l*math.pi*D.CARBON for n,l in D.rods(p)},bodies=side,
                moments=table,lock_g_mm=b['lock_g_mm'],lever_mm=l,assumed_drag_g_mm=friction,
                min_lock_g=2*(high+friction)/l,min_residual_share_per_pair=(high+friction)/(l*m['brick']),
                open_low_net_g_mm=low-friction,bind_preload_N=low*.00981/(.3*1),
                reset_net_mJ_40uNm=sum(r['energy_mJ'] for r in table if r['deg']==30)-2*.04*math.radians(30),
                rough_accel_limit=9.81*(b['lock_g_mm']-high-friction)/(b['lock_g_mm']*31/28+12.327*(p.zp-59)),
                beam={str(t):[beam(t,F) for F in [.06,.12,.242,.48]] for t in [1.6,2.,2.4]},
                rocker=S.lever(s),ratings=ratings(),opening_clearance_mm=ratings()['tip_y']-28,
                guards_mm={str(i):D.drone_clearance(p,i) for i in [0,15,30]})


def main():
    t=monotonic()
    path=HERE.parents[1]/'runs'/f'gripper6-checks-{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}'
    path.mkdir()
    def save(name,doc):
        doc['elapsed_cumulative_s']=monotonic()-t
        f=path/name
        f.write_text(json.dumps(doc,indent=1,allow_nan=False))
        (HERE/'results'/name).write_bytes(f.read_bytes())
    save('mass-budget.json',engineering())
    prep=[trial(r) for r in cases()]
    maps={}
    for radius in (0,5,10,16,20,25,30,35,40):
        rows=[]
        for i in range(24):
            row=next(cases(seed=65000+i,n=1))
            for phase in ['pick_','place_']:
                row[phase+'x_mm']=radius*math.cos(i*math.pi/12)
                row[phase+'y_mm']=radius*math.sin(i*math.pi/12)
            rows.append(trial(row))
        maps[radius]=rows
    save('screen.json',dict(label="predicted, quasi-static 2D. Gates only, no rates.",seed=249617,
                             screen=Counter(v['failure'] for v in prep),rows=prep,radial=maps))
    sys.path.insert(0,str(HERE.parents[1]/'runs'/'gripper-review-249'/'deps'))
    rows=audit(D.Params())
    save('clearances.json',dict(label='Manifold3D intersections, mm3, centred, nominal carrier',rows=rows))
    print(path,monotonic()-t)

if __name__=='__main__':
    main()
