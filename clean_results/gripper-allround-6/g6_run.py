"""Seeded MuJoCo holdout and perturbations. Run directories are append-only."""
from pathlib import Path
import json
import argparse
import time
import gzip
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from datetime import datetime,timezone

import g6_sim as G
from g6_review import cases,interval,HERE

STAGES=['pickup','transport','seat','release','withdraw','cycle']


def totals(rows):
    def stage(name,group):
        k=sum(int(r[name]) for r in group)
        return dict(ok=k,n=len(group),wilson95=interval(k,len(group)))
    out={}
    for layout in ['all',*sorted({r['inputs']['layout'] for r in rows})]:
        group=[r for r in rows if layout=='all' or r['inputs']['layout']==layout]
        out[layout]={name:stage(name,group) for name in STAGES}
        out[layout]['failures']=Counter(r['failure'] for r in group if r['failure'])
    return out


def run(job):
    row,folder,params=job
    frames=[]
    t=time.monotonic()
    result=G.cycle(row,frames,**params)
    elapsed=time.monotonic()-t
    name=f"{row['layout']}-{row['i']:03d}"
    with gzip.open(folder/f'{name}.json.gz','wt') as f:
        json.dump(frames,f,allow_nan=False,separators=(',',':'))
    return dict(inputs=row,elapsed_s=round(elapsed,3),trace=name,**result)


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--seed',type=int,default=249617)
    ap.add_argument('--n',type=int,default=8)
    ap.add_argument('--workers',type=int,choices=[1,2],default=2)
    ap.add_argument('--mode',choices=['holdout','tune','sensitivity'],default='holdout')
    args=ap.parse_args()
    t=time.monotonic()
    out=HERE.parents[1]/'runs'/f'gripper6-{args.mode}-{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}'
    out.mkdir()
    print(out,flush=True)
    if args.mode=='holdout':
        sample=[r for r in cases(seed=args.seed) if r['i']<args.n]
    else:
        sample=list(cases(seed=args.seed,n=args.n))
    jobs=[]
    for row in sample:
        options={}
        if args.mode=='sensitivity':
            opts=[dict(hinge=40e-6),dict(hinge=100e-6),dict(drone=G.Drone(att=(.2,.004),thrust_N=.94)),dict(dt=.001)]
            options=opts[row['i']%len(opts)]
            row['variant']=str(options)
        jobs.append((row,out,options))
    rows=[]
    with ProcessPoolExecutor(args.workers) as ex:
        with (out/'rows.jsonl').open('w') as logfile:
            for r in ex.map(run,jobs):
                print(r['trace'],r['failure'] or 'ok',r['elapsed_s'],flush=True)
                logfile.write(json.dumps(r,allow_nan=False)+'\n')
                logfile.flush()
                rows.append(r)
    report=dict(label="simulated, uncalibrated contact",config=vars(args),run=out.name,
                body_g={k:v[0] for k,v in G.D.body_props(G.D.Params()).items()},
                elapsed_s=round(time.monotonic()-t,2),summary=totals(rows),rows=rows)
    (out/'result.json').write_text(json.dumps(report,indent=1,allow_nan=False))
