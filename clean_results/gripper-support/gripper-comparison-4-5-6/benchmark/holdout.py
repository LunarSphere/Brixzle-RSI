"""Blind active-support spot checks. Freeze the controllers before running."""
from datetime import datetime, timezone
from functools import lru_cache
import hashlib
import json
import math
import sys
import time
from .cases import cases, interval
from .geometry import folder, RUNS


def grade(picked, carried, error_mm, angle, height, shifted):
    if not picked:
        return 'pickup'
    if not carried:
        return 'carry'
    if math.hypot(*error_mm)>1.5 or angle>2:
        return 'seat'
    if height<100:
        return 'withdrawal'
    if shifted>2:
        return 'disturbed'
    return 'clear'


@lru_cache(maxsize=1)
def fork(layout):
    import g4_sim as s
    s.DT=.002
    return s.rig(layout,active=True)


@lru_cache(maxsize=2)
def spring(layout):
    import g5_cycles as s
    budget = json.loads((s.HERE/'results/mass-budget.json').read_text())
    scales = dict(budget['cad_scales'],carbon=sum(budget['rods_g'].values())/s.D.mass_table(s.D.Params())['parts']['carbon'])
    return s.Sim(where=layout,scales=tuple(scales.items()))


def check(n, row):
    key = row['layout']
    if n == 4:
        import g4_review as r
        rig = fork(key)
        out = r.sim.run(rig,row,r.SETTINGS)
        end = out['log'].get('withdraw',{})
        err = [end.get('seat_mm',0)]
        height = end.get('carrier_mm',[0,0,0])[2]-rig[3][2]+rig[2][2]
        result = grade(out['pickup'],out['transport'],err,end.get('angle_deg',0),height,out['motion_mm'] or 0)
    elif n == 5:
        import g5_cycles as s
        out,_ = s.cycle(spring('station'),spring(key),row)
        place = out.get('place',{})
        result = grade(out['pickup']['ok'],out.get('transit',{}).get('ok',False),
                       place.get('err_mm',[]), place.get('angle_deg',0),place.get('away_mm',0),
                       out.get('max_support_displacement_mm',0))
    elif n == 6:
        import g6_sim as g
        out = g.cycle(row)
        result = grade(out['pickup'],out['transport'],out['err_mm'],out['angle_deg'],
                       out['away_mm'],out.get('structure_shift_mm',0))
    else:
        raise ValueError(n)
    return result, out


def boundary(row):
    changed = dict(row)
    for p in ('pick_', 'place_'):
        a = math.atan2(row[p+'y_mm'],row[p+'x_mm'])
        changed[p+'x_mm'] = 16*math.cos(a)
        changed[p+'y_mm'] = 16*math.sin(a)
        changed[p+'z_mm'] = 16*(-1 if row['i']==0 else 1)
        for k in ['roll_deg','pitch_deg','yaw_deg']:
            changed[p+k] = math.copysign(5.,row[p+k])
    return changed


def main(n, samples=2, seed=892306, edge=False):
    kind='boundary' if edge else 'holdout'
    if edge:
        seed=419320
    start=time.monotonic()
    path=RUNS/f"gripper-review-{kind}-{n}-{datetime.now(timezone.utc):%Y%m%dT%H%M%S%fZ}"
    path.mkdir(parents=True)
    sys.path.insert(0,str(folder(n)))
    print(path,flush=True)
    names={4:['sim','cad','review'],5:['cycles','sim','design'],6:['sim','design','station']}[n]
    sources = {f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in
               (folder(n)/f'g{n}_{s}.py' for s in names)}
    trials = []
    with (path/'records.jsonl').open('x') as f:
        for row in cases(seed, samples):
            if edge:
                row=boundary(row)
            result, detail = check(n,row)
            trials.append(dict(inputs=row, result=result, native=detail))
            print(json.dumps(trials[-1],allow_nan=False),file=f,flush=True)
            print(row['layout'],row['i'],result,round(time.monotonic()-start,2),flush=True)
    ok = sum(t['result']=='clear' for t in trials)
    doc=dict(gripper=n,kind=kind,seed=seed,n_layout=samples,label='simulated, uncalibrated contact',
             ok=ok,n=len(trials),wilson95=interval(ok,len(trials)),source_sha256=sources,
             seconds=time.monotonic()-start,trials=trials)
    (path/f'g{n}-{kind}.json').write_text(json.dumps(doc,allow_nan=False,indent=1))


if __name__=='__main__':
    main(int(sys.argv[1]),edge='--edge' in sys.argv)
