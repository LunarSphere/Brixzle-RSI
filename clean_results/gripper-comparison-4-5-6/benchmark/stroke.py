"""Paired adverse cases. Detect direct contact between hardware and previous courses."""
from datetime import datetime, timezone
import json
import sys
import time
from unittest.mock import patch
from concurrent.futures import ProcessPoolExecutor
import mujoco
import numpy as np
from .cases import LAYOUTS
from .geometry import folder, RUNS
from .score import read
from .tilt import Driver


def worst():
    trials = read('results/g6-qualify20.json')['trials']
    for layout in LAYOUTS[1:]:
        rows = [t for t in trials if t['inputs']['layout']==layout]
        yield from sorted(rows, key=lambda t:-t['native']['max_early_sink_mm'])[:2]


def replay(row):
    sys.path.insert(0,str(folder(6)))
    import g6_sim as sim
    step = sim.Sim._step
    results = []
    for stroke in (.0035, .00175):
        driver = Driver()
        peaks = {}
        def watch(s, frames, i, phase):
            step(s, frames, i, phase)
            if phase not in ('approach','settle','unload','withdraw'):
                return
            d,m = s.d,s.m
            own = {s.b,m.body('M').id,m.body('P').id}
            support = set(s.info['bodies'][:s.j])
            wrench = np.zeros(6)
            direct = np.zeros(3)
            for j in range(d.ncon):
                c = d.contact[j]
                a,b = m.geom_bodyid[c.geom]
                if a in own and b in support or b in own and a in support:
                    mujoco.mj_contactForce(m,d,j,wrench)
                    direct += (1 if b in support else -1) * (c.frame.reshape(3,3).T @ wrench[:3])
            peaks[phase] = max(peaks.get(phase,0.),float(np.linalg.norm(direct)))

        with patch.object(mujoco,'mj_step',driver.advance),patch.object(sim.Sim,'_step',watch):
            r = sim.cycle(row['inputs'],stroke=stroke)
        if stroke == .0035:
            assert r['max_early_sink_mm'] == row['native']['max_early_sink_mm']
        results.append(dict(stroke_mm=stroke*1000,direct_peak_N=peaks,native=r))
    return dict(inputs=row['inputs'],variants=results)


def run():
    out=RUNS/f"gripper-review-stroke-{datetime.now(timezone.utc):%Y%m%dT%H%M%S%fZ}"
    out.mkdir(parents=True)
    t=time.monotonic()
    print(out,flush=True)
    with ProcessPoolExecutor(2) as pool:
        rows = list(pool.map(replay, worst()))
    data=dict(label='simulated, uncalibrated contact',seed=610249,elapsed_s=time.monotonic()-t,trials=rows)
    (out/'g6-stroke.json').write_text(json.dumps(data,indent=1,allow_nan=False))


if __name__=='__main__':
    run()
