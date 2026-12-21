"""Paired G4 and G4B tests. SI internally, saved poses in mm and degrees."""
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from functools import lru_cache
import gzip
import json
import math
import random
import sys
import time
from unittest.mock import patch

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from study4b import C, S, FUNNEL, HERE, collision, directory, save
from build4b import CHOICE, fork
import pickup
from study import REVISED, perturb
from struts import reference_carrier
from benchmark.cases import cases, interval, RADII
from benchmark.tilt import Driver

DT = .002
SEEDS = {'pilot': 484191, 'tune': 484191, 'confirm': 484195, 'maps': 484193}
NAMES = ('g4-flat', 'g4-ramp', '4b')
LAYOUTS = tuple(S.G1.PLACES)


def jobs(stage, n=100):
    seed = SEEDS[stage]
    if stage == 'maps':
        for phase in ('pickup','release'):
            for radius in RADII:
                for i, offset in enumerate(pickup.radial(radius, 16 if radius else 1)):
                    for name in NAMES:
                        yield name, dict(stage=stage, layout='stack', i=i, phase=phase, radius=radius,
                                         mu=.35, tolerance_mm=0., accel_m_s2=1., tracking=.4,
                                         unload=4., duration=1., **{
                                             ('pick_' if phase=='pickup' else 'place_')+a+'_mm':x
                                             for a,x in offset.items()})
        return
    rng = random.Random(seed+1)
    for row in cases(seed, n):
        if row['layout'] == 'foundation':
            continue
        row.update(stage=stage, phase='cycle', tracking=rng.uniform(.15,.65), unload=rng.uniform(3,5),
                   duration=rng.uniform(.85,1.15), jitter=rng.randrange(10**9))
        variants = {'pilot': ('g4-ramp','4b','steep','gravity','dither'),
                    'tune': ('light','preload','coast'), 'confirm': NAMES}
        for name in variants[stage]:
            yield name, row


def motion(name, row):
    opt = pickup.Motion(local=True) if name=='g4-flat' else REVISED
    if name in ('gravity','steep'):
        opt = replace(opt, slope=.40, slide=0 if name=='gravity' else opt.slide)
    if name == 'light':
        opt = replace(opt, slide=.012, pre=.024, slide_s=.96)
    if name == 'preload':
        opt = replace(opt, slide=.013, pre=.050, slide_s=.90)
    if name == 'coast':
        opt = replace(opt, slide=.009, pre=.038, slide_s=1.1)
    return perturb(opt,row['jitter']) if 'jitter' in row else opt


@lru_cache(maxsize=3)
def rig(modified, layout, slope):
    S.DT = DT
    parts = pickup.ramp_parts(slope)
    with patch.object(S,'receiver',lambda: parts), patch.object(S,'carrier',reference_carrier):
        if modified:
            mass = json.loads((HERE/'audit.json').read_text())
            mesh = C.trimesh.load(HERE/'brick/keyway-brick-x1.stl')
            mesh.density = mass['brick_g']/mesh.volume
            pieces = collision(FUNNEL, S.P, 'A')
            body = S.SimBodies(pieces, 'exact', mesh.mass, mesh.volume, mesh.center_mass.tolist(),
                               mesh.moment_inertia.tolist(),mesh)
            S.air_inertia.cache_clear()
            with fork(CHOICE) as grade, patch.object(C,'air_parts',lambda: air_parts(grade)), \
                    patch.object(S,'AIR',mass['plates'][0]['g']), patch.object(S,'wings',lambda: pieces), \
                    patch.object(S,'bundle',lambda: body):
                data = S.rig(layout)
            S.air_inertia.cache_clear()
        else:
            data = S.rig(layout)
    m,info,start,end,_,_ = data
    ids = np.array([i for i in range(m.ngeom) if m.geom(i).name.startswith('fork_')])
    return (m,info,start,ids,m.geom_pos[ids].copy()), end, m.body_mass[info['bodies'][0]]*1000


air_parts = C.air_parts


class Trace(Driver):
    def __init__(self, frames):
        super().__init__()
        self.frames = frames
        self.phase = 'pickup'
        self.steps = 0

    def advance(self, model, data):
        super().advance(model, data)
        self.data = data
        if self.frames is not None and self.steps % 20 == 0:
            self.frames.append((self.phase, data.qpos.tolist()))
        self.steps += 1


def finish(model, driver, end, row, grams, shake=False):
    """Continue from the actual lift state with the same body-axis driver."""
    d = driver.data
    body = model.body('drone').id
    p = d.qpos[7:10]
    vel = d.qvel[6:9]
    weight = model.body_mass[body]*9.81
    load = grams*.00981
    aim = end + S.ZERO
    error = np.array([row.get(f'place_{k}_mm',0.) for k in 'xyz'])
    heading = Rotation.from_euler('z', row.get('place_yaw_deg',0.),degrees=True)
    # A transient lateral disturbance sets the requested approach lean.
    tilt = np.deg2rad([row.get('place_pitch_deg',0.), -row.get('place_roll_deg',0.)])
    log = {}

    def move(phase, seconds, goal, loaded, soft=False):
        driver.phase = phase
        origin = p.copy()
        delta = goal*.001-origin
        steps = round(seconds/DT)
        for i in range(steps):
            u = (i+.5)/steps
            a = delta*((6-12*u)/seconds**2)
            v = delta*((6*u-6*u*u)/seconds)
            force = 12*(origin+delta*(3*u*u-2*u**3)-p) + (v-vel) + a*(weight+loaded*load)/9.81
            if soft:
                force[:] = -vel
                force[2] -= .09
                if shake and .9 < i*DT < 1.65:
                    force[1] += .04*math.sin(8*math.pi*(i*DT-.9))
            force[2] = min(1.177,max(0.,force[2]+weight+loaded*load))
            if phase == 'approach' and i >= steps-35:
                force[:2] += tilt*force[2]
            force[:2] = np.clip(force[:2],-.25*force[2],.25*force[2])
            force *= min(1.,1.177/max(np.linalg.norm(force),1e-10))
            r = Rotation.from_quat(np.roll(d.qpos[10:14],-1))
            wrench = d.xfrc_applied[body]
            wrench[:3] = force
            wrench[5] = pickup.heading(r,d.qvel[9:12],heading,.08 if soft or not loaded else 1.)
            driver.advance(model,d)
        dist = np.linalg.norm(d.qpos[:3]*1000-end)
        angle = math.degrees(2*math.acos(min(1,abs(d.qpos[3]))))
        hang = np.linalg.norm((d.qpos[:3]-p)*1000+S.matrix(d.qpos[10:14])@S.ZERO)
        log[phase] = dict(seat_mm=float(dist), angle_deg=angle, hang_mm=float(hang),
                          carrier_mm=(p*1000-aim).tolist(), brick_mm=(d.qpos[:3]*1000-end).tolist())
        return dist <= 1.5 and angle <= 2

    stop = aim+error+[0,0,190]
    move('carry',math.sqrt(6*.236/row['accel_m_s2']),stop,1)
    move('brake',.22,stop,1)
    if log['brake']['hang_mm'] >= 6:
        return 'transport loss',log
    move('approach',1.5,aim+error+[0,0,48],1)
    seated = move('settle',1.8*row['duration'],p*1000,1,True)
    move('unload',.32*row['duration'],p*1000-[0,0,row['unload']],0)
    move('reverse',.36*row['duration'],p*1000-[C.SHIFT,0,0],0)
    clean = move('withdraw',1.,p*1000+[0,0,132],0)
    if not seated:
        return 'unseated before unload',log
    if log['withdraw']['hang_mm'] <= 30:
        return 're-lift',log
    if p[2]*1000 <= aim[2]+100:
        return 'short withdrawal',log
    return ('pass' if clean else 'seat disturbed'),log


def trial(job, frames=None, *, settle_motion=False):
    name, row = job
    variant = 'preload' if name=='4b' and row.get('stage') in ('confirm','maps') else name
    opt = motion(variant,row)
    pickup_rig, end, grams = rig(name not in NAMES[:2],row['layout'],opt.slope)
    sample = {k: row.get(f'pick_{k}_mm',0.) for k in 'xyz'}
    sample.update({k: row.get(f'pick_{k}_deg',0.) for k in ('yaw','roll','pitch')})
    sample.update(mu=row['mu'], tol=row['tolerance_mm'], tracking=row['tracking'], heading_deg=sample['yaw'])
    driver = Trace(frames)
    if row['phase']=='release':
        # Independent map. Begin loaded and level over the start station,
        # with no preceding approach, conditioning or filtering on pickup.
        model, info, start, ids, loc = pickup_rig
        model.geom_pos[ids] = loc
        model.geom_friction[:,0] = .35
        driver.data = d = mujoco.MjData(model)
        S.activate(model,d,info,0,start+[0,0,190],[1,0,0,0])
        d.qpos[7:10] = (start+S.ZERO+[0,0,190])*.001
        d.qpos[10:14] = [1,0,0,0]
        mujoco.mj_forward(model,d)
        result = None
    else:
        with patch.object(pickup,'Driver',lambda: driver), patch.object(S,'BRICK',grams):
            result = pickup.exercise(pickup_rig,sample,opt)
    log = {}
    if result and not result['ok']:
        status = 'blocked descent' if result['approach'][2] > 0 else 'failed engagement'
    elif row['phase']=='pickup':
        status = 'pass'
    else:
        status, log = finish(pickup_rig[0],driver,end,row,grams,settle_motion or variant in ('dither','light','preload','coast'))
    return dict(name=name, inputs=row, config=asdict(opt), outcome=status, pickup=result, log=log,
                peak_N=float(driver.peak), tilt_deg=float(driver.max_tilt))


def summarize(rows):
    groups = defaultdict(list)
    for row in rows:
        p = row['inputs']
        for key in [p['layout'],'all']:
            groups['/'.join([row['name'],p['phase'],key])].append(row)
    ans = {}
    for key, group in groups.items():
        counts = Counter(r['outcome'] for r in group)
        n = len(group)
        ok = counts['pass']
        ans[key] = dict(n=n, ok=ok, outcomes=dict(counts),
                        lifted=sum(bool(r['pickup'] and r['pickup']['ok']) for r in group),
                        released=sum(r['log'].get('withdraw',{}).get('hang_mm',0)>30 for r in group))
        if group[0]['inputs']['phase']=='cycle':
            ans[key]['wilson95'] = interval(ok,n)
    return ans


def run(stage,n,workers):
    out = directory(stage)
    start = time.monotonic()
    rows = []
    with ProcessPoolExecutor(workers) as pool, gzip.open(out/'rows.jsonl.gz','wt') as stream:
        for row in pool.map(trial,jobs(stage,n),chunksize=6):
            rows.append(row)
            print(json.dumps(row,allow_nan=False),file=stream)
            if len(rows)%60==0:
                print(len(rows), round(time.monotonic()-start,2),flush=True)
                stream.flush()
    summary = dict(label='simulated, uncalibrated contact', stage=stage, seed=SEEDS[stage], dt=DT,
                   workers=workers, seconds=time.monotonic()-start, groups=summarize(rows))
    save(out/'summary.json',summary)
    print({k:v for k,v in summary['groups'].items() if k.endswith('/all')})


if __name__ == '__main__':
    run(sys.argv[1],int(sys.argv[2]),int(sys.argv[3]))
