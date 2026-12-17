"""G6 opening event diagnostic. Pre-unload can precede actual hook clearance."""
from datetime import datetime, timezone
import json
import math
import sys
import time
from unittest.mock import patch
import mujoco
import numpy as np
from scipy.optimize import brentq
from .cases import cases
from .geometry import RUNS, folder
from .tilt import Driver


def aperture(deg):
    # Inner upper toe at y=24, z=61.25-1.8-76+(24-28) relative to pin.
    a = math.radians(deg)
    return 24*math.cos(a)+20.55*math.sin(a)


def sample(row,settle):
    import g6_sim as sim
    events = {}
    step = sim.Sim._step
    driver = Driver()

    def instrument(s, frames, i, phase):
        step(s, frames, i, phase)
        if phase in ('approach','settle','unload','withdraw'):
            angles = np.degrees(s.d.qpos[s.arms])
            for name,a in [('first',max(angles)), ('both',min(angles))]:
                if name not in events and aperture(a)>=28:
                    delta, theta = s.seat_error()
                    events[name] = dict(phase=phase,time_s=float(s.d.time),angles=angles.tolist(),
                                        error_mm=delta.tolist(),angle_deg=float(theta),
                                        seated=bool(math.hypot(*delta)<=1.5 and theta<=2))

    with patch.object(mujoco,'mj_step',driver.advance),patch.object(sim.Sim,'_step',instrument):
        native = sim.cycle(row,settle=settle)
    return dict(settle=settle,inputs=row,events=events,native=native)


def run():
    sys.path.insert(0,str(folder(6)))
    out=RUNS/f"gripper-review-events-{datetime.now(timezone.utc):%Y%m%dT%H%M%S%fZ}"
    out.mkdir(parents=True)
    t=time.monotonic()
    print(out,flush=True)
    trials=[]
    seed=110619
    for row in cases(seed,3):
        for wait in (.42,1.10):
            result=sample(row,wait)
            trials.append(result)
            print(row['layout'],wait,result['native']['cycle'],result['events'].get('first',{}).get('seated'),flush=True)
    data=dict(label='simulated, uncalibrated contact',seed=seed,elapsed_s=time.monotonic()-t,
              centerline_angle_deg=brentq(lambda a:aperture(a)-28,0,30),trials=trials)
    (out/'g6-events.json').write_text(json.dumps(data,indent=1,allow_nan=False))


if __name__=='__main__':
    run()
