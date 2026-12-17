"""Observe post-solve interface loads in a held-out example per layout, plus a jam."""
from datetime import datetime, timezone
from pathlib import Path
import json
from time import monotonic
from unittest.mock import patch

import mujoco
import numpy as np
import g6_sim as sim

HERE = Path(__file__).resolve().parent


def force_on(first, second, world, ids):
    """A positive MuJoCo normal points from geom1 to geom2."""
    return (int(second in ids) - int(first in ids)) * np.asarray(world)


def reactions(row):
    base = sim.Sim._step
    data = {}

    def read_step(s, frames, i, phase):
        base(s, frames, i, phase)
        if phase not in ('transport', 'settle', 'unload', 'withdraw'):
            return
        d, m = s.d, s.m
        group = {s.b, m.body('M').id, m.body('P').id}
        v = np.zeros(6)
        brick, prior = np.zeros(3), np.zeros(3)
        for j in range(d.ncon):
            c = d.contact[j]
            a, b = m.geom_bodyid[c.geom]
            ids = {a, b}
            if not ids.intersection(group):
                continue
            mujoco.mj_contactForce(m, d, j, v)
            force = force_on(a, b, np.asarray(c.frame).reshape(3,3).T @ v[:3], group)
            if s.brick in ids:
                brick -= force
            elif ids.difference(group):
                prior -= force
        data.setdefault(phase, []).append(np.r_[brick, prior])

    with patch.object(sim.Sim, '_step', read_step):
        result = sim.cycle(row['inputs'])
    assert result['failure'] == row['failure']
    blocks = {}
    for phase, samples in data.items():
        f = np.stack(samples)
        blocks[phase] = dict(steps=len(samples), mean_Z_N=f[:,2].mean(),
                             min_Z_N=f[:,2].min(), max_Z_N=f[:,2].max(),
                             peak_XY_N=np.linalg.norm(f[:,:2],axis=1).max(),
                             peak_other_N=np.linalg.norm(f[:,3:],axis=1).max())
    return dict(trace=row['trace'], failure=row['failure'], blocks=blocks)


if __name__ == '__main__':
    t = monotonic()
    records = json.loads((HERE/'results'/'holdout.json').read_text())['rows']
    path = HERE.parents[1]/'runs'/f'gripper6-loads-{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}'
    path.mkdir()
    sample = ('foundation-000','stack-000','overhang1-007','overhang2-008',
              'overhang3-003','overhang2-001')
    reports = [reactions(r) for r in records if r['trace'] in sample]
    doc = dict(label='simulated, uncalibrated contact. Net carrier force on brick. Other is direct carrier force on rest of world.',
               elapsed_s=monotonic()-t,run=path.name,records=reports)
    result = json.dumps(doc,indent=1,allow_nan=False)
    (path/'reactions.json').write_text(result)
    (HERE/'results'/'reactions.json').write_text(result)
