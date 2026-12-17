"""Optional trajectory replays and out-of-sample active-support checks."""
import time
import json
import sys
from pathlib import Path
from g4_evaluate import cases
import g4_review as R
S=R.sim
H=R.C.HERE

def dump(path,content):
    path.write_text(json.dumps(content,allow_nan=False,indent=1))
    if path.parent != H/'results':
        (H/'results'/path.name).write_text(path.read_text())

def scale_before_start(data,factor):
    if not 0. < factor < 2.:
        raise ValueError('factor must be positive and under two')
    m,info,_,_,j,_=data
    k=info['bodies'][j]
    m.body_mass[k]*=factor
    m.body_inertia[k]*=factor
    S.mujoco.mj_setConst(m,S.mujoco.MjData(m))

def probes(out):
    rows=list(cases(944033,3))
    data=S.rig('overhang3')
    ans=[]
    for idx,delta in [(14,{}),(14,{'settle':2.45,'yaw_gain':0.}),
                      (14,{'shake':.035}),(14,{'shake':.065}),
                      (13,{'retreat':4.}),(13,{'retreat':9.5}),
                      (13,{'release':.002}),(13,{'release':.006}),
                      (13,{'thrust_factor':.75}),(13,{'brick_factor':1.05})]:
        row=rows[idx]
        t=time.monotonic()
        opts=R.SETTINGS|delta
        if 'brick_factor' in opts:
            scale_before_start(data,opts.pop('brick_factor'))
        a=S.run(data,row,opts)
        ans.append(dict(row=row,delta=delta,results=a,seconds=time.monotonic()-t))
        print(idx,delta,a['cycle'],a['log'].get('settle',{}).get('seat_mm'),flush=True)
        dump(out/'sensitivity.json',ans)

def clips(out):
    rig=S.rig('overhang1')
    rows=list(cases())
    for num,idx in enumerate([200,206]):
        frames=[]
        row=rows[idx]
        a=S.run(rig,row,R.SETTINGS,frames)
        print(row['layout'],row['i'],a['cycle'],flush=True)
        dump(out/f'replay{num}.json',dict(input=row,outcome=a,frames=frames,stride_s=.05))

def active(out):
    results=[]
    rows=list(cases(944033,3))
    for ix in (6,14):
        row=rows[ix]
        rig=S.rig(row['layout'],True)
        t=time.monotonic()
        a=S.run(rig,row,R.SETTINGS)
        results.append(dict(row=row,results=a,seconds=time.monotonic()-t))
        print(row['layout'],a['cycle'],a['motion_mm'],time.monotonic()-t,flush=True)
        dump(out/'active.json',results)

if __name__=='__main__':
    S.DT=.002
    out=Path(sys.argv[1])
    out.mkdir(parents=True,exist_ok=False)
    for name in sys.argv[2:]:
        {'clips':clips,'probes':probes,'active':active}[name](out)
