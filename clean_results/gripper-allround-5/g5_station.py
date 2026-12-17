"""Station-only holdout and left/right imbalance. No attachment and no true-pose retry."""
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
    print('Seconds to setup',time.perf_counter()-start,flush=True)
    base=[s.m.body('lever'+k).ipos[0] for k in 'PM']
    for skew,rows in [(0.,choose),(.20,choose[:10]),(-.20,choose[:10])]:
        # Equivalent mismatch in gravity moments, moving the ballast centroid.
        for arm,k,sign in zip('PM',base,[1,-1]):
            s.m.body('lever'+arm).ipos[0]=k*(1+sign*skew)
        mujoco.mj_setConst(s.m,s.d)
        for row in rows:
            s.scale=1+row['tolerance_mm']/7.52
            s.m.geom_friction[:,0]=row['mu']
            s.bias=row['pick_z_mm']
            s.tilt0=row['pick_roll_deg'],row['pick_pitch_deg']
            result=s.pickup(dx=row['pick_x_mm'],dy=row['pick_y_mm'],yaw=row['pick_yaw_deg'],t_max=7)
            results.append(dict(row=row,skew=skew,result=result))
            if len(results)%10==0:
                print(len(results),round(time.perf_counter()-start,2),flush=True)
    summary={}
    for skew,n in ((0.,100),(.2,10),(-.2,10)):
        data=[d['result'] for d in results if d['skew']==skew]
        ok=sum(d['ok'] for d in data)
        summary[str(skew)]=dict(n=n,ok=ok,ci=interval(ok,n),first=sum(d['ok'] and not d['back_offs'] for d in data))
    (out/'station.json').write_text(json.dumps(dict(seed=249617,summary=summary,rows=results,seconds=time.perf_counter()-start),allow_nan=False)+'\n')
    print(summary)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('out',type=Path)
    run(parser.parse_args().out)
