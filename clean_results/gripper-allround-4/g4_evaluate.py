"""First-attempt dynamic outcomes, chronological trace clips, and confidence intervals."""
import sys
import time
import json
import multiprocessing
from pathlib import Path
import numpy as np
import g4_review as R
from g4_review import sim
HERE=R.C.HERE
sys.path.insert(0,str(HERE.parent/'gripper-comparison-4-5-6/benchmark'))
from cases import cases, interval, LAYOUTS
METRICS=('pickup','transport','seat','release','withdraw','cycle')

def run_half(args):
    rows,path,index=args
    current=''
    t=time.monotonic()
    sim.DT=.002
    with (path/f'worker-{index}.jsonl').open('x') as out:
        for i,row in enumerate(rows):
            if current!=row['layout']:
                current=row['layout']
                rig=sim.rig(current)
            before=time.monotonic()
            ans=sim.run(rig,row,R.SETTINGS)
            result=dict(input=row,**R.classify(ans),seconds=time.monotonic()-before,log=ans['log'])
            print(json.dumps(result,allow_nan=False),file=out,flush=True)
            if i%10==0:
                print(index,i,current,round(time.monotonic()-t),flush=True)

def summary(path):
    rows=sorted([json.loads(line) for p in path.glob('worker-*.jsonl') for line in p.open()],key=lambda r:(r['input']['i'],r['input']['layout']))
    report={}
    for name in (*LAYOUTS,'all'):
        group=[r for r in rows if r['input']['layout']==name or name=='all']
        if group:
            n=len(group)
            data={}
            for k in METRICS:
                count=sum(row[k] for row in group)
                data[k]=dict(k=count,n=n,wilson95=interval(count,n))
            report[name]=data
            print(name, n, [data[k]['k'] for k in METRICS])
    (path/'rates.json').write_text(json.dumps(report,indent=2))
    (path/'trials.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))

if __name__=='__main__':
    path=Path(sys.argv[1])
    if len(sys.argv)>2 and sys.argv[2]=='summary':
        summary(path)
    else:
        path.mkdir(parents=True,exist_ok=False)
        t=time.monotonic()
        rows=list(cases())
        with multiprocessing.get_context('spawn').Pool(2) as pool:
            pool.map(run_half,[(rows[i::2],path,i) for i in (0,1)])
        summary(path)
        (path/'parameters.json').write_text(json.dumps(dict(wall_s=time.monotonic()-t,control=R.SETTINGS,dt=.002,seed=249617,rig='MuJoCo parked lower courses',label='simulated, uncalibrated contact',workers=2),indent=2))
