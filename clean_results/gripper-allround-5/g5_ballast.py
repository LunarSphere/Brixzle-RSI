"""Secondary dock experiment. Reuse existing pockets with an extra nut in the outer hole."""
import argparse
import json
from pathlib import Path
import time

import mujoco
from g5_sim import Sim, D, HERE, cases
from cases import interval


def run(out):
    out.mkdir(exist_ok=False)
    start=time.perf_counter()
    mass=json.loads((HERE/'results'/'mass-budget.json').read_text())
    scales=dict(mass['cad_scales'],carbon=sum(mass['rods_g'].values())/D.mass_table(D.Params())['parts']['carbon'])
    s=Sim(where='station',scales=tuple(scales.items()))
    results=[]
    choose=[row for row in cases() if 50<=row['i']<70]
    for k in 'PM':
        b=s.m.body('lever'+k)
        m=s.m.body_mass[b.id]
        dm=.00073
        d=.0441-b.ipos[0]
        moment=m*dm/(m+dm)*d*d
        s.m.body_mass[b.id]+=dm
        s.m.body_inertia[b.id,1:]+=moment
        b.ipos[0]+=dm*d/(m+dm)
    mujoco.mj_setConst(s.m,s.d)
    for row in choose:
        s.scale=1+row['tolerance_mm']/7.52
        s.m.geom_friction[:,0]=row['mu']
        s.bias=row['pick_z_mm']
        s.tilt0=row['pick_roll_deg'],row['pick_pitch_deg']
        result=s.pickup(dx=row['pick_x_mm'],dy=row['pick_y_mm'],yaw=row['pick_yaw_deg'],t_max=7)
        results.append(dict(row=row,result=result))
        if len(results)%10==0:
            print(len(results),sum(d['result']['ok'] for d in results),round(time.perf_counter()-start,2),flush=True)
    ok=sum(d['result']['ok'] for d in results)
    summary=dict(n=len(results),ok=ok,ci=interval(ok,len(results)),first=sum(d['result']['ok'] and not d['result']['back_offs'] for d in results))
    (out/'ballast.json').write_text(json.dumps(dict(seed=249617,summary=summary,rows=results,seconds=time.perf_counter()-start),allow_nan=False)+'\n')
    print(summary)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('out',type=Path)
    run(parser.parse_args().out)
