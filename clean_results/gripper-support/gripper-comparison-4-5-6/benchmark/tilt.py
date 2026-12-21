"""Controller sensitivity. Constrain all thrust to current body Z through the carrier COM."""
from datetime import datetime, timezone
import json
import math
import sys
import time
from unittest.mock import patch

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from .holdout import check
from .geometry import RUNS, folder
from .cases import cases


def apply(f, torque, rotation, gain):
    # Shortest rotation of +Z into the commanded force. Torque contains
    # the zero-tilt stabilizer and angular rate damping in world axes.
    norm = np.linalg.norm(f)
    h = math.hypot(*f[:2])
    tilt = math.atan2(h, f[2])
    angle = np.array([-f[1], f[0], 0.]) * (tilt / max(h, 1e-12))
    limits = np.array([.006, .006, .0015])
    return rotation.as_matrix()[:,2]*norm, np.clip(torque+gain*angle,-limits,limits)


class Driver:
    def __init__(self):
        self.step = mujoco.mj_step
        self.max_tilt = 0.
        self.peak = 0.

    def advance(self, model, data):
        b = model.body('drone').id
        a = model.jnt_qposadr[model.joint('drone').id]
        v = model.jnt_dofadr[model.joint('drone').id]
        r = Rotation.from_quat(np.roll(data.qpos[a+3:a+7], -1))
        z = r.as_matrix()[:,2]
        theta = math.acos(np.clip(z[2], -1, 1))
        self.max_tilt = max(self.max_tilt, math.degrees(theta))
        # Same roll/pitch controller as the independent braking test.
        # Preserve the native yaw demand. Remove separate roll/pitch targets,
        # since the desired tilt is now determined by the acceleration request.
        wrench = data.xfrc_applied[b]
        baseline = -.20*np.array([-z[1], z[0], 0.])*theta/max(math.sin(theta), 1e-10)
        baseline -= .004*r.apply(data.qvel[v+3:v+6])
        baseline[2] = wrench[5]
        wrench[:3],wrench[3:] = apply(wrench[:3], baseline, r, .20)
        self.peak = max(self.peak, float(np.linalg.norm(wrench[:3])))
        self.step(model, data)


def main(n):
    folder_out = RUNS/f"gripper-review-tilt-{n}-{datetime.now(timezone.utc):%Y%m%dT%H%M%S%fZ}"
    folder_out.mkdir(parents=True)
    sys.path.insert(0, str(folder(n)))
    t = time.monotonic()
    rows = []
    seed = 390175
    print(folder_out,flush=True)
    for row in cases(seed, 1):
        nominal = dict(row, mu=.35, accel_m_s2=1., tolerance_mm=0.)
        for key in nominal:
            if key.startswith(('pick_', 'place_')):
                nominal[key] = 0.
        for name, x in [('nominal',nominal),('disc',row)]:
            driver = Driver()
            with patch.object(mujoco,'mj_step',driver.advance):
                result, native = check(n, x)
            assert 0 < driver.peak <= 1.178
            rows.append(dict(test=name, inputs=x, result=result, native=native,
                             peak_N=driver.peak,max_tilt_deg=driver.max_tilt))
            print(x['layout'], name, result, round(driver.max_tilt,2), round(time.monotonic()-t,1),flush=True)
            with (folder_out/'rows.jsonl').open('a') as f:
                print(json.dumps(rows[-1], allow_nan=False), file=f)
    output = dict(label='simulated, uncalibrated contact',seed=seed,elapsed_s=time.monotonic()-t,trials=rows)
    (folder_out/f'g{n}-tilt.json').write_text(json.dumps(output,indent=1,allow_nan=False))


if __name__=='__main__':
    main(int(sys.argv[1]))
