"""Post-hoc control. Apply only the settling motion to G4 ramp."""
from concurrent.futures import ProcessPoolExecutor
import gzip
import json
import time

from cycles4b import DT, SEEDS, jobs, summarize, trial
from study4b import directory, save


def panel():
    for job in jobs('confirm'):
        if job[0]=='g4-ramp':
            yield job


def run_one(job):
    return dict(trial(job,settle_motion=True), name='ramp-settle')


if __name__=='__main__':
    t = time.monotonic()
    out = directory('control')
    rows = []
    with ProcessPoolExecutor(4) as pool, gzip.open(out/'rows.jsonl.gz','wt') as stream:
        for row in pool.map(run_one,panel(),chunksize=5):
            rows.append(row)
            print(json.dumps(row,allow_nan=False),file=stream)
            if len(rows)%100==0:
                stream.flush()
                print(len(rows),round(time.monotonic()-t,1),flush=True)
    summary = dict(label='simulated, uncalibrated contact', stage='post-hoc control', seed=SEEDS['confirm'],
                   dt=DT,workers=4,seconds=time.monotonic()-t,groups=summarize(rows))
    save(out/'summary.json',summary)
    print(summary['groups']['ramp-settle/cycle/all'])
