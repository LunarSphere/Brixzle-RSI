"""Small matched pickup screen and independent stack-only confirmation."""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
import gzip
import json
import sys
import time
from unittest.mock import patch

from cycle7 import R, MOTION, SEED, trial, level, directory, save, pickup

CANDIDATES = {
    'under': replace(MOTION, land=.094, bias=.001, approach_s=2.3, offset=-4,
                     slide=.015, pre=.018, slide_s=1.35),
    'level': replace(MOTION, land=.092, bias=0., approach_s=2.4, offset=-5,
                     slide=.015, pre=.018, slide_s=1.35),
    'long': replace(MOTION, land=.092, bias=.002, approach_s=2.55, offset=-5,
                    slide=.015, pre=.019, slide_s=1.3),
    'soft': replace(MOTION, offset=-6., bias=.002, slide=.013, slide_s=1.5),
    'return': MOTION
}


def draws(seed, n):
    with patch.dict(R.SEEDS, confirm=seed):
        for name, row in R.jobs('confirm',n):
            if name == 'g4-ramp' and row['layout'] == 'stack':
                yield row


def jobs(stage):
    if stage == 'screen':
        for row in draws(SEED-1,16):
            for key in ('under','level','long','soft'):
                yield key, dict(row, phase='pickup')
    elif stage in ('return','extended'):
        for row in draws(SEED,100):
            if row['i'] in {0,2,3,4,7,12,18,21,26,28,45,58}:
                yield 'soft', (dict(row,extended=True) if stage=='extended' else row)
    elif stage == 'rings':
        for radius in (0,5,10,16):
            for i,q in enumerate(pickup.radial(radius, 16 if radius else 1)):
                yield CHOICE, dict(level(**q), radius=radius, i=i, phase='pickup')
    elif stage in ('confirm','initial','repeat','unguarded'):
        for row in draws(SEED+{'confirm':2,'unguarded':1,'repeat':1}.get(stage,0),100):
            if stage=='initial':
                yield 'soft',dict(row,original=True)
            else:
                yield CHOICE,dict(row,unguarded=stage=='unguarded')
    else:
        raise ValueError(stage)


def work(job):
    key, row = job
    r = trial(row, motion=CANDIDATES[key], yaw_scale=.001,
              proof=(key=='return' and not row.get('unguarded')),
              reverse=9. if row.get('extended') else 6.4,
              reverse_force=0. if row.get('original') or row.get('extended') else .014)
    return dict(r, preset=key)


def stats(rows):
    n = len(rows)
    counts = Counter(r['outcome'] for r in rows)
    return dict(n=n, outcomes=dict(counts), lifts=sum(r['pickup']['ok'] for r in rows),
                wilson95=R.interval(counts['pass'],n),
                forbidden=sum(bool(r['forbidden']) for r in rows),
                proof_rejections=sum(bool(r['backout']) for r in rows),
                nonpositive_bounds=sum(r['air_gap_mm']<=0 for r in rows),
                min_air_gap_mm=min(r['air_gap_mm'] for r in rows),
                max_drift_mm=max(r['pickup']['drift'] for r in rows))


def run(stage):
    t = time.monotonic()
    out = directory(stage)
    rows = []
    with ProcessPoolExecutor(7) as pool, gzip.open(out/'rows.jsonl.gz','xt') as f:
        for row in pool.map(work, jobs(stage)):
            rows.append(row)
            print(json.dumps(row,allow_nan=False),file=f)
            if len(rows)%20 == 0:
                print(len(rows), Counter(r['outcome'] for r in rows), flush=True)
    def group(row):
        return row['inputs'].get('radius', row['preset'])
    result = dict(label='simulated, uncalibrated contact', stage=stage,
                  seed={'screen':SEED-1,'confirm':SEED+2,'initial':SEED,'repeat':SEED+1,'unguarded':SEED+1,'return':SEED,'extended':SEED}.get(stage),
                  seconds=time.monotonic()-t, workers=7,
                  groups={str(k):stats([r for r in rows if group(r)==k]) for k in sorted(set(map(group,rows)))})
    save(out/'summary.json',result)
    print(result, flush=True)


CHOICE = 'return'
if __name__ == '__main__':
    run(sys.argv[1])
