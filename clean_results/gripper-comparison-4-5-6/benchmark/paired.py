"""Preselect first four inputs per layout of the gravity check for a matched rerun."""
from datetime import datetime, timezone
import json
import sys
import time
from unittest.mock import patch

import mujoco

from .cases import cases
from .holdout import check
from .geometry import RUNS, folder
from .tilt import Driver


def panel():
    return (r for r in cases(610249,20) if r['i'] < 4)


def main(n):
    if n not in (4,5):
        raise ValueError(n)
    sys.path.insert(0,str(folder(n)))
    out = RUNS/f"gripper-review-paired-{n}-{datetime.now(timezone.utc):%Y%m%dT%H%M%S%fZ}"
    out.mkdir(parents=True)
    print(out,flush=True)
    t = time.monotonic()
    rows = []
    settings = {'bias':.004,'slide':.022,'pre':.018,'c':1.,'land':.11,'shake':.035} if n==4 else {'transit':'sine'}
    with (out/'rows.jsonl').open('x') as f:
        for x in panel():
            d = Driver()
            if n == 4:
                import g4_review as r
                change = patch.dict(r.SETTINGS,settings)
            else:
                from g5_ease import transit
                from g5_sim import Sim
                change = patch.object(Sim,'transit',transit)
            with change, patch.object(mujoco,'mj_step',d.advance):
                result,native = check(n,x)
            assert 0 < d.peak <= 1.178
            rows.append(dict(inputs=x,result=result,native=native,peak_N=d.peak,max_tilt_deg=d.max_tilt))
            print(json.dumps(rows[-1],allow_nan=False),file=f,flush=True)
            print(x['layout'],x['i'],result, round(time.monotonic()-t,1),flush=True)
    doc = dict(label='simulated, uncalibrated contact',seed=610249,subset='0..3 out of 20 per layout',
               settings=settings,elapsed_s=time.monotonic()-t,trials=rows)
    (out/f'g{n}-paired.json').write_text(json.dumps(doc,indent=1,allow_nan=False))


if __name__=='__main__':
    main(int(sys.argv[1]))
