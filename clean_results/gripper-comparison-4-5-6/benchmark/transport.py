"""Independent conditional carry test. Free brick and carrier. Only the carrier gets thrust."""
import argparse
from datetime import datetime, timezone
import importlib
import json
import math
import random
import sys
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation as R
from brixzle.engine.sim.scene import build_scene, _mesh, _numbers, activate, Physics
from brixzle.families.fable_allround.family import FAMILY
from .cases import interval
from .geometry import folder, HERE, RUNS

DT = .001
AT = np.array([0.,0.,400.])


def inputs(seed, n):
    rng = random.Random(seed)
    for _ in range(n):
        yield dict(a=rng.uniform(.5,2), bearing=rng.uniform(-math.pi,math.pi),
                   roll=rng.uniform(-5,5), pitch=rng.uniform(-5,5), yaw=rng.uniform(-5,5),
                   mu=rng.uniform(.2,.5), pivot_Nm=rng.uniform(1e-6,4e-5),
                   spring=2**rng.uniform(-1,1), thrust_N=rng.uniform(.82,1)*1.177)


def command(row,t,profile='step'):
    phi = row['bearing']
    sign = 1 if .2 <= t < .55 else -1 if .55 <= t < .9 else 0
    if profile == 'eased':
        # Equal ideal distance a*0.35^2 and peak a for a sine-shaped command.
        length = .35 * math.sqrt(2*math.pi)
        sign = math.sin(2*math.pi*(t-.2)/length) if .2 < t < .2+length else 0
    return sign*row['a']*np.array([math.cos(phi), math.sin(phi)])


def inertia(el, mass, c, I):
    ET.SubElement(el,'inertial',mass=str(mass*.001),pos=_numbers(.001*c),
                  fullinertia=_numbers(I[[0,1,2,0,0,1],[0,1,2,1,2,2]]*1e-9))


def properties(d,p,n):
    if n!=5:
        return d.body_props(p)
    doc=json.loads((folder(n)/'results/mass-budget.json').read_text())
    scales=dict(doc['cad_scales'],carbon=sum(doc['rods_g'].values())/d.mass_table(p)['parts']['carbon'])
    return d.body_props(p,tuple(scales.items()))


def airframe(asset,world,d,p,n,scale):
    """Only contact pieces near the workpiece are needed in free air."""
    body = ET.SubElement(world,'body',name='drone')
    ET.SubElement(body,'freejoint',name='drone')
    fm, center, J = properties(d,p,n)['frame']
    fm *= scale
    fixed = 39.7 + (.2*scale if n==1 else 0.)
    c = center * fm/(fixed+fm)
    I = np.diag([25000.,28000.,49000.])+J*scale
    for mass,v in ((fixed,-c),(fm,center-c)):
        I += mass*(np.eye(3)*(v@v)-np.outer(v,v))
    inertia(body, fixed+fm, c, I)
    for side,sgn in [('P',1),('M',-1)]:
        jaw = ET.SubElement(body,'body',name=side,pos=_numbers([0,0,.001*p.pin_z]))
        m,cc,j = properties(d,p,n)[side]
        inertia(jaw,m*scale,cc-[0,0,p.pin_z],j*scale)
        ET.SubElement(jaw,'joint',name=side,type='hinge',axis=f'{sgn} 0 0',
                      range=f'0 {math.radians(p.open_deg)}',limited='true',damping='1e-6',frictionloss='1e-5')
        polys = d.G.arm_pieces(p)[:3] if n==5 else d.arm_pieces(p)
        for a,x in enumerate(d.stations(p)[side]):
            for i,poly in enumerate(polys):
                pts = [[x-d.offset_x(p)+s*p.arm_t/2,sgn*y,z] for s in [-1,1]
                       for y,z in list(poly.exterior.coords)[:-1]]
                key = f'{side}_{a}_{i}'
                _mesh(asset,key,pts)
                ET.SubElement(jaw,'geom',type='mesh',mesh=key,contype='2',conaffinity='1')


def scene(n, mass):
    sys.path.insert(0,str(folder(n)))
    if n == 4:
        d = importlib.import_module('g4_sim')
        bundle, extra, offset = d.bundle(), d.carrier, d.ZERO
        p = None
    else:
        d = importlib.import_module('design' if n==1 else f'g{n}_design')
        p = d.Params()
        bundle = d.brick_body()
        offset = np.array([d.offset_x(p),0,p.zp-p.pin_z])
        cad = sum(q[0] for q in properties(d,p,n).values()) + (.2 if n==1 else 0)
        def extra(asset,world):
            airframe(asset,world,d,p,n,mass/cad if mass else 1.)
    m,_,info = build_scene(FAMILY,FAMILY.defaults,{'A':bundle},[],1,
                           Physics(timestep=DT,contact_timeconst=.004,iterations=50),
                           visual=False,extra=extra)
    q = m.jnt_qposadr[m.joint('drone').id]
    assert q == 7 and m.jnt_dofadr[m.joint('drone').id] == 6
    return m, info, offset, d, p


def trial(n, setup, row, profile='step', frames=None):
    m,info,offset,d,p = setup
    x = mujoco.MjData(m)
    m.geom_friction[:,0] = row['mu']
    m.dof_frictionloss[12:] = row['pivot_Nm']
    b = m.body('drone').id
    init = R.from_euler('xyz',[row[k] for k in ('roll','pitch','yaw')],degrees=True)
    quat = np.roll(init.as_quat(),1)
    x.qpos[7:10] = .001*(AT+init.apply(offset))
    x.qpos[10:14] = quat
    activate(m,x,info,0,AT,quat)
    mass = m.body_mass.sum()
    worst = angle = pitch = 0.
    contact = 0
    peak = 0.
    # Bounded, body-axis thrust only, plus bounded attitude torque.
    duration = 1250 if profile=='step' else 1428
    for i in range(duration):
        t = i*DT
        a = command(row,t,profile)
        target = R.from_rotvec(np.array([-a[1],a[0],0.]) * (math.atan(np.linalg.norm(a)/9.81)/max(1e-8,np.linalg.norm(a))))
        rot = R.from_quat(np.roll(x.qpos[10:14],-1))
        axis = rot.as_matrix()[:,2]
        thrust = np.clip((mass*9.81 + 1.25*((400+offset[2])*.001-x.qpos[9])-.5*x.qvel[8])/max(axis[2],.8),0,row['thrust_N'])
        torque = .20*(target*rot.inv()).as_rotvec()-.004*rot.apply(x.qvel[9:12])
        x.xfrc_applied[b,:3] = axis*thrust
        lim = np.array([.006,.006,.0015])
        x.xfrc_applied[b,3:] = np.clip(torque,-lim,lim)
        if n == 5:
            for j in [0,1]:
                x.qfrc_applied[12+j] = .001*d.flex(p,math.degrees(x.qpos[14+j]))['torque_Nmm']*row['spring']
        if frames is not None and i%10==0:
            frames.append(x.qpos.tolist())
        if i%5 == 0:
            delta = rot.inv().apply(x.qpos[:3]-x.qpos[7:10])*1000+offset
            err = np.linalg.norm(delta)
            worst = max(worst,err)
            angle = max(angle,math.degrees((rot.inv()*R.from_quat(np.roll(x.qpos[3:7],-1))).magnitude()))
            pitch = max(pitch,math.degrees(math.acos(np.clip(axis[2],-1,1))))
            contact += int(x.ncon>0)
            peak = max(peak,float(thrust))
            if err>20:
                break
        mujoco.mj_step(m,x)
    distance = float(np.linalg.norm(x.qpos[7:9]-.001*init.apply(offset)[:2]))
    return dict(ok=bool(worst<6 and angle<8 and i==duration-1 and contact>0),peak_mm=worst,
                relative_angle_deg=angle, tilt_deg=pitch, peak_N=peak, carrier_m=distance,
                final_speed_m_s=float(np.linalg.norm(x.qvel[6:9])), samples_in_contact=contact, steps=i+1)


def run(gripper, count, seed, mass, profile):
    t = time.monotonic()
    path = RUNS / f"gripper-review-carry-{gripper}-{datetime.now(timezone.utc):%Y%m%dT%H%M%S%fZ}"
    path.mkdir(parents=True)
    print(path,flush=True)
    setup = scene(gripper,mass)
    m = setup[0]
    rows = []
    frames = []
    for r in inputs(seed,count):
        rows.append(dict(inputs=r,**trial(gripper,setup,r,profile,frames if not rows else None)))
        if len(rows)==1:
            print(rows[0],flush=True)
    ok = sum(r['ok'] for r in rows)
    res = dict(label='simulated, uncalibrated contact',seed=seed, count=count,
               gripper=gripper,mass_override=mass, profile=profile, mass_kg=m.body_mass.tolist(),
               inertia_kg_m2=m.body_inertia.tolist(), ok=ok,wilson95=interval(ok,count),
               elapsed_s=time.monotonic()-t)
    print(res,flush=True)
    (path/f'g{gripper}-trace.json').write_text(json.dumps(dict(offset=setup[2].tolist(),frames=frames),allow_nan=False))
    (path/f'g{gripper}-{profile}.json').write_text(json.dumps(dict(**res,rows=rows),indent=1,allow_nan=False))


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('gripper',type=int,choices=(1,4,5,6))
    parser.add_argument('--count',type=int,default=100)
    parser.add_argument('--seed',type=int,default=508912)
    parser.add_argument('--mass',type=float,default=None)
    parser.add_argument('--profile',choices=('eased','step'),default='step')
    args = parser.parse_args()
    if args.count < 1 or (args.mass is not None and not 0 < args.mass < 40):
        parser.error('Invalid sample count or mass')
    run(**vars(args))
