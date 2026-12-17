"""Expanded held-out body-axis check for the stock-brick candidate, fixed settings."""
from concurrent.futures import ProcessPoolExecutor
from datetime import datetime, timezone
import json
import sys
import time
from unittest.mock import patch

import mujoco

from .cases import cases, interval, LAYOUTS
from .geometry import folder, RUNS
from .holdout import check
from .score import classify, digest
from .tilt import Driver


def rates(rows):
    values = []
    for t in rows:
        d = t['native']
        final, first, strict = classify(6,t)
        values.append(dict(first_pick=d['pickup'] and d['tries']==1, pick=d['pickup'],
                           carry=d['transport'], release=d['release'], away=d['withdraw'],
                           final=final, strict=strict, first_final=first, first_strict=first and strict))
    n = len(values)
    stats = {}
    for key in values[0]:
        k = sum(x[key] for x in values)
        stats[key] = dict(ok=k,n=n,wilson95=interval(k,n))
    return stats


def trial(row):
    sys.path.insert(0, str(folder(6)))
    driver = Driver()
    with patch.object(mujoco,'mj_step',driver.advance):
        result, native = check(6,row)
    assert 0 < driver.peak <= 1.178
    return dict(inputs=row,result=result,native=native,peak_N=driver.peak,max_tilt_deg=driver.max_tilt)


def main(extended=False):
    stamp = datetime.now(timezone.utc)
    out = RUNS/f"gripper-review-qualify-{stamp:%Y%m%dT%H%M%S%fZ}"
    out.mkdir(parents=True)
    print(out,flush=True)
    seed, workers, n = (610250, 4, 80) if extended else (610249, 3, 20)
    start = time.monotonic()
    rows = []
    with ProcessPoolExecutor(workers) as pool,(out/'rows.jsonl').open('x') as stream:
        for t in pool.map(trial,cases(seed,n)):
            rows.append(t)
            print(json.dumps(t,allow_nan=False), file=stream, flush=True)
            if len(rows) % n == 0:
                print(len(rows),rates(rows[-n:])['strict'],time.monotonic()-start,flush=True)
    data = dict(label='simulated, uncalibrated contact',seed=seed,workers=workers,n_per_layout=n,
                sim_sha256=digest(folder(6)/'g6_sim.py'),elapsed_s=time.monotonic()-start,
                summary={k:rates([r for r in rows if r['inputs']['layout']==k]) for k in LAYOUTS},
                all=rates(rows),trials=rows)
    (out/'g6-qualify.json').write_text(json.dumps(data,indent=1,allow_nan=False))


if __name__=='__main__':
    main(extended="--extended" in sys.argv)
