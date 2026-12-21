"""Free-body pickup from one level tabletop and transfer onto a full stack."""
from collections import Counter
from functools import cache
from itertools import product
import json
import math
import time
from unittest.mock import patch

import numpy as np
import mujoco

import g7 as G
from g7 import C, S, HERE, directory, save
import cycles4b as R
from struts import reference_carrier
import pickup

SEED = 707249
MOTION = pickup.Motion(local=True, offset=-3.5, bias=.0015, land=.086, pre=.016,
                       approach_s=2.4, slide=.016, slide_s=1.25)
AUDIT = HERE/'audit.json'


def level(x=0., y=0.):
    return dict(layout='stack', phase='cycle', pick_x_mm=x, pick_y_mm=y, mu=.35,
                tolerance_mm=0., accel_m_s2=1., tracking=.4, unload=4., duration=1.)


def carrier(asset, world):
    reference_carrier(asset, world)
    body = world.find("./body[@name='drone']")
    # Cover the frame bounds. G4 already supplies guard cylinders and spoke
    # strips. Include the entire swept propeller area inside those discs.
    S.ET.SubElement(body, 'geom', type='box', name='frame', size='.041 .041 .0087',
                    pos='0 0 .0074')
    for key, centre, half in [('neck', [2,0,89], [5,1.2,10]), ('mount', [2,0,101], [5,18.5,2.5])]:
        S.ET.SubElement(body,'geom',type='box',name=key,size=S._numbers(np.array(half)*.001),
                        pos=S._numbers((centre-G.ZERO)*.001))
    for sign, x in product((-1,1), C.PEAKS):
        for j, shape in enumerate(G.skids(x != G.X)):
            key = f'guide_{x}_{sign}_{j}'
            vertices = S.prism(shape, G.WEB)[:,[0,2,1]] + [x,sign*G.Y,0]
            S._mesh(asset, key, vertices-S.ZERO)
            S.ET.SubElement(body,'geom',type='mesh',mesh=key,name=key)


@cache
def rig():
    params = json.loads(AUDIT.read_text()) if AUDIT.exists() else None
    if (HERE/'brick/flat-key-x1.stl').exists():
        mesh = C.trimesh.load(HERE/'brick/flat-key-x1.stl')
        mesh.density = params['brick_g']/mesh.volume if params else .00124
        brick = S.SimBodies(G.collision(S.P,'A'), 'exact', mesh.mass, mesh.volume,
                            mesh.center_mass.tolist(), mesh.moment_inertia.tolist(), mesh)
        grams = params['plates'][0]['g'] if params else sum(q.Volume() for q in G.air_parts())*.00126
    else:
        brick = G.body()
        grams = sum(q.Volume() for q in G.air_parts())*.00126
    table = np.array(list(product((-150.,150.), (-110.,110.), (G.FLOOR-12,G.FLOOR))))
    S.air_inertia.cache_clear()
    with patch.object(S,'ZERO',G.ZERO), patch.object(S,'DT',R.DT), patch.object(S,'receiver',lambda: [table]), \
            patch.object(S,'carrier',carrier), patch.object(S,'wings',lambda: brick.collision), \
            patch.object(S,'bundle',lambda: brick), patch.object(S,'AIR',grams), \
            patch.object(C,'air_parts',G.air_parts), patch.object(C,'yoke_parts',G.forks), \
            patch.object(C,'FINAL','g7'), patch.dict(C.GRADES,{'g7':G.GRADE}):
        m,info,start,end,_,_ = S.rig('stack')
    S.air_inertia.cache_clear()
    ids = np.array([i for i in range(m.ngeom) if m.geom(i).name.startswith('fork_')])
    return (m,info,start,ids,m.geom_pos[ids].copy()), end, brick.mass_g


def recovery(t):
    return -.06,-.06,.04*math.sin(8*math.pi*t)


class Audit(R.Trace):
    def __init__(self, frames):
        super().__init__(frames)
        self.forbidden = Counter()
        self.air_gap = math.inf
        self.world_gap = math.inf
        self.contacts = Counter()
        self.reverse_force = 0.
        self.backout = None
        self.proof = None
        self.proof_start = -1
        self.enforce = True
        model, info, start, *_ = rig()[0]
        self.start = start
        self.drone = model.body('drone').id
        self.brick = info['bodies'][0]
        self.names = [model.geom(i).name for i in range(model.ngeom)]
        self.parts = {i for i,n in enumerate(self.names) if n.startswith(('fork_', 'guide_'))}
        self.top = np.array(list(product((-58.,58.),(-28.,28.),(G.FLOOR,63.24))))
        self.air = np.array(list(product((-70.,70.),(-70.,70.),(-15.4,16.1))))

    def abort_step(self, model, data, push, vertical, lateral=0.):
        # Unpowered bench surrogate. Continue the same two moving bodies.
        w = data.xfrc_applied[self.drone]
        w[:3] = [push, lateral, model.body_mass[self.drone]*9.81+vertical]
        w[:3] -= data.qvel[6:9]
        w[5] = np.clip(-.0018*data.qvel[11],-.0015,.0015)
        self.step_and_audit(model,data)

    def advance(self, model, data):
        if self.steps == self.proof_start:
            self.initial_z = data.qpos[9]
        if self.proof_start >= 0 and self.steps == self.proof_start + int(.24/R.DT):
            self.proof = 1000*(data.qpos[9]-self.initial_z)
            if self.enforce and not 1.7 <= self.proof <= 6.:
                self.backout = dict(reason='short' if self.proof < 1.7 else 'long')
                if self.proof < 1.7:
                    self.phase = 'backout'
                    for _ in range(round(.3/R.DT)):
                        self.abort_step(model,data,0.,-.035)
                    for i in range(round(1.08/R.DT)):
                        self.abort_step(model,data,*recovery(i*R.DT))
                self.phase = 'retreat'
                self.retreat_z = data.qpos[9]
        if self.phase == 'retreat':
            # Substitute an empty withdrawal for the entire 1.35 s lift.
            self.abort_step(model,data,0.,.085)
            self.backout.update(withdrawal_mm=float(1000*(data.qpos[9]-self.retreat_z)),
                                brick_z_mm=float(data.qpos[2]*1000),
                                brick_offset_mm=float(np.linalg.norm(data.qpos[:2]*1000-self.start[:2])))
            return
        if self.phase == 'reverse' and self.reverse_force:
            # Slide gently against the mechanical stops. A steady downward
            # load keeps the toes under the lip while reversing the pickup.
            for _ in range(3):
                w = data.xfrc_applied[self.drone]
                w[:3] = [-self.reverse_force, 0., model.body_mass[self.drone]*9.81-.015]
                w[:3] -= data.qvel[6:9]
                w[5] = np.clip(-.0018*data.qvel[11],-.0015,.0015)
                self.step_and_audit(model, data)
            return
        self.step_and_audit(model, data)

    def step_and_audit(self, model, data):
        super().advance(model, data)
        ids = model.geom_bodyid
        for a,b in data.contact.geom:
            if ids[b] == self.drone:
                a,b = b,a
            if ids[a] != self.drone:
                continue
            source = self.names[a] or 'airframe'
            dest = 'brick' if ids[b] == self.brick else self.names[b]
            if a not in self.parts or ids[b] != self.brick:
                self.forbidden[f'{self.phase}/{source}/{dest}'] += 1
            else:
                self.contacts[source.split('_')[0]] += 1
        # Use the pre-integration transforms, consistent with mj_step contacts.
        z = data.xpos[:,2]*1000
        low = z[self.drone] + min(self.air @ data.xmat[self.drone,6:])
        high = z[self.brick] + max(self.top @ data.xmat[self.brick,6:])
        # During braking the load and carrier lean together. Their vertical
        # ranges can overlap even with space between them along carrier Z.
        self.world_gap = min(self.world_gap,low-max(high,63.24))
        axis = data.xmat[self.drone,2::3]
        rel = (data.xpos[self.brick]-data.xpos[self.drone])*1000
        extent = max(self.top @ (data.xmat[self.brick].reshape(3,3).T @ axis))
        body_gap = -15.4 - (rel @ axis + extent)
        self.air_gap = min(self.air_gap, low-63.24, max(low-high,body_gap))


def trial(row, frames=None, motion=MOTION, yaw_scale=.001, reverse=6.4, reverse_force=.014, proof=True):
    if not 5 <= reverse <= 11 or not 0 <= yaw_scale <= 1:
        raise ValueError('reverse travel or yaw gain outside study bounds')
    driver = Audit(frames)
    if not 0 <= reverse_force <= .03:
        raise ValueError('invalid reverse effort')
    driver.reverse_force = reverse_force
    if 'jitter' in row:
        motion = R.perturb(motion, row['jitter'])
    exercise = pickup.exercise

    def damp_yaw(rot, rates, target, scale):
        # Let opposed skids set heading. Preserve rate damping when compliant.
        torque = .12*scale*(target*rot.inv()).as_rotvec()[2]-.0018*rot.apply(rates)[2]
        return np.clip(torque,-.0015,.0015)

    def engage(model, sample, opt):
        driver.proof_start = sum(int(t/R.DT) for t in (opt.free_s,opt.approach_s-opt.free_s,opt.slide_s))
        driver.enforce = proof
        with patch.object(pickup,'heading',damp_yaw):
            return exercise(model, dict(sample, yaw_scale=yaw_scale, slide_gain=0.), opt)

    finish = R.finish

    def release(*args):
        # Change only the reverse position demand, never the slot geometry.
        with patch.object(C,'SHIFT',reverse):
            return finish(*args)

    with (patch.object(R,'finish',release), patch.object(pickup,'exercise',engage),
          patch.object(S,'ZERO',G.ZERO), patch.object(R,'rig',lambda *_: rig()),
          patch.object(R,'Trace',lambda _: driver), patch.object(R,'motion',lambda *_: motion)):
        r = R.trial(('g7', row), frames, settle_motion=True)
    r.update(reverse_demand_mm=None if reverse_force else reverse, reverse_force_N=reverse_force, world_gap_mm=round(float(driver.world_gap),4),
             yaw_scale=yaw_scale, forbidden=dict(driver.forbidden), air_gap_mm=round(float(driver.air_gap),4),
             contacts=dict(driver.contacts))
    r.update(proof_mm=float(driver.proof), backout=driver.backout)
    if driver.backout:
        r['outcome'] = 'proof rejection'
        if driver.backout['withdrawal_mm'] < 80 or abs(driver.backout['brick_z_mm']) > 1:
            r['outcome'] = 'failed retreat'
    if driver.forbidden:
        r['outcome'] = 'forbidden contact'
    return r


if __name__ == '__main__':
    out = directory('pilot')
    t = time.monotonic()
    for x,y in [(0,0), (-4,0), (4,0), (0,4), (0,-8), (-8,0), (8,0), (0,16)]:
        r = trial(level(x,y))
        p = r['pickup']
        print(x,y,r['outcome'],p['approach'],p['slide'],p['drift'],r['air_gap_mm'],r['forbidden'],flush=True)
        save(out/f'{x}_{y}.json', r)
    print(time.monotonic()-t)
