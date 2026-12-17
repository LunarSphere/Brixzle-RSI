"""Paired body-axis sensitivity. Keep the submitted design and controller untouched."""
import argparse
import json
import math
from pathlib import Path
import sys
import time
from unittest.mock import patch

import mujoco
import numpy as np


def commands(accel, dt):
    """Equal nominal displacement to +/-accel for 300 ms each, same peak."""
    if accel <= 0 or not 0 < dt < .01:
        raise ValueError("Positive acceleration and sub-10ms timestep required")
    count = round(.30 * math.sqrt(2*math.pi) / dt)
    yield from [0.] * round(.25/dt)
    for i in range(count):
        yield accel * math.sin(2*math.pi*i/count)
    yield from [0.] * round(.5/dt)


def transit(self, accel, frames=None):
    dt = self.m.opt.timestep
    start = self.d.qpos[self.q:self.q+3].copy()
    target = start.copy()
    velocity = np.zeros(3)
    worst = worst_deg = 0.
    for i, a in enumerate(commands(accel,dt)):
        acceleration = np.array([.8*a,.6*a,0.])
        velocity += acceleration*dt
        target += velocity*dt
        self.control(target,velocity,self.mg+self.mb,acc=acceleration*(self.mg+self.mb)/self.mg)
        self._step(frames,i,'accelerate' if a>0 else 'brake' if a<0 else 'hold')
        off, angle = self.hangs()
        worst = max(worst,off)
        worst_deg = max(worst_deg,angle)
    return dict(ok=bool(worst<6), peak_error_mm=round(worst,3),peak_angle_deg=round(worst_deg,3),
                travel_mm=np.round((self.d.qpos[self.q:self.q+3]-start)*1000,2).tolist())


def run(out):
    root = Path(__file__).resolve().parent.parent / 'gripper-comparison-4-5-6'
    sys.path.insert(0,str(root))
    from benchmark.tilt import Driver
    from benchmark.holdout import check
    from benchmark.cases import cases
    from g5_sim import Sim
    out.mkdir(exist_ok=False)
    seed = 390175
    start = time.monotonic()
    trials = []
    for row in cases(seed,1):
        nominal = dict(row,mu=.35,accel_m_s2=1.,tolerance_mm=0.)
        nominal.update({k:0. for k in nominal if k.startswith(('pick_', 'place_'))})
        for name,x in [('nominal',nominal),('disc',row)]:
            driver = Driver()
            with patch.object(mujoco,'mj_step',driver.advance), patch.object(Sim,'transit',transit):
                result,native = check(5,x)
            assert 0 < driver.peak <= 1.178
            trials.append(dict(test=name,inputs=x,result=result,native=native,peak_N=driver.peak,
                               max_tilt_deg=driver.max_tilt))
            print(x['layout'],name,result,native.get('transit'),round(time.monotonic()-start,1),flush=True)
            with (out/'records.jsonl').open('a') as f:
                print(json.dumps(trials[-1],allow_nan=False),file=f)
    output = dict(label='simulated, uncalibrated contact',seed=seed,elapsed_s=time.monotonic()-start,
                  profile='one sine wave, 0.752 s, peak acceleration and target travel matched to step',
                  trials=trials)
    (out/'eased-axis.json').write_text(json.dumps(output,indent=1,allow_nan=False))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('out',type=Path)
    run(parser.parse_args().out)
