"""G4 station-only experiment. Retains g4_sim's free bodies and the review body-Z controller."""
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from functools import lru_cache
import json
import math
from pathlib import Path
import random
import sys
import time
from unittest.mock import patch

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
from g4_tilt import S, Driver
from benchmark.cases import interval, RADII

@dataclass(frozen=True)
class Motion:
    land: float=.110
    bias: float=.004
    slide: float=.022
    pre: float=.018
    c: float=1.
    free_s: float=.60
    approach_s: float=2.60
    slide_s: float=.52
    offset: float=0.
    local: bool=False
    slope: float=0.


def radial(r,n):
    if r<0 or n<1:
        raise ValueError("positive count and nonnegative radius required")
    for i in range(n):
        theta=2*math.pi*i/n
        yield dict(x=r*math.cos(theta),y=r*math.sin(theta))


def samples(seed,n,radius=16):
    rng=random.Random(seed)
    for i in range(n):
        theta=rng.uniform(-math.pi, math.pi)
        r=radius*math.sqrt(rng.random())
        yield dict(x=r*math.cos(theta),y=r*math.sin(theta),z=rng.uniform(-16,16),
                   yaw=rng.uniform(-5,5),pitch=rng.uniform(-5,5),roll=rng.uniform(-5,5),
                   mu=rng.uniform(.2,.5),tol=rng.uniform(-.15,.15))


def replay():
    path=HERE.parent/'results/tilt-dither-check.jsonl'
    for line in path.read_text().splitlines():
        r=json.loads(line)
        p=r['row']
        yield dict(x=p['pick_x_mm'],y=p['pick_y_mm'],z=p['pick_z_mm'],roll=p['pick_roll_deg'],
                   pitch=p['pick_pitch_deg'],yaw=p['pick_yaw_deg'],mu=p['mu'],tol=p['tolerance_mm']),r['result']


def ramp_parts(slope):
    if not 0<=slope<=.5:
        raise ValueError('invalid slope')
    parts=list(S.receiver())
    j=len(parts)
    for name,sign,base,mid,t in reversed(list(S.C.guides())):
        if name=='saddle':
            old=parts[j-1]
            v=old.copy()
            v[:,2]-=slope*(v[:,0]-mid)
            parts[j-1]=v
        j-=len(S.C.rib_shapes(name))
    return parts


@lru_cache(maxsize=6)
def load(dt=.002,slope=0.,reference=False,adjustment=0.):
    S.DT=dt
    if reference:
        from struts import rail_parts, reference_carrier
        parts=rail_parts(slope,adjustment)
        create=reference_carrier
    else:
        parts=ramp_parts(slope)
        create=S.carrier
    with patch.object(S,'receiver',lambda: parts), patch.object(S,'carrier',create):
        m,info,start,end,j,placed=S.rig('foundation')
    assert j==0 and m.nq==14
    ids=np.array([i for i in range(m.ngeom) if m.geom(i).name.startswith('fork_')])
    return m,info,start,ids,m.geom_pos[ids].copy()


def tracking(motion,p,relative_mm,phase,gain):
    # Finite position feedback left on during guide contact, in addition to commanded forces.
    target_x=motion.offset-S.C.SHIFT if phase in ('enter','approach') else 0.
    if phase in ('slide','take_up'):
        gain=p.get('slide_gain',gain)
    estimated=np.array([target_x+p['x'],p['y']])
    return (estimated-relative_mm)*(.001*gain)


def heading(r, rates, target, scale):
    torque=.12*(target*r.inv()).as_rotvec()-.003*r.apply(rates)
    return np.clip(torque[2]*scale,-.0015,.0015)


def exercise(rig,p,motion,trace=False):
    m,info,start,ids,loc=rig
    dt=m.opt.timestep
    m.geom_pos[ids,:2]=loc[:,:2]+np.sign(loc[:,:2])*p.get('tol',0.)*.001
    m.geom_friction[:,0]=p.get('mu',.35)
    d=mujoco.MjData(m)
    S.activate(m,d,info,0,start+[0,0,.2],[1,0,0,0])
    b=m.body('drone').id
    home=start+S.ZERO
    xyz=d.qpos[7:10]
    xyz[:]=(home+[-S.C.SHIFT,0,88]+[p.get('x',0.)+motion.offset,p.get('y',0.),p.get('z',0.)])*.001
    d.qpos[10:14]=np.roll(Rotation.from_euler('xyz',[p.get(k,0.) for k in ('roll','pitch','yaw')],degrees=True).as_quat(),1)
    mujoco.mj_forward(m,d)
    driver=Driver()
    weight=m.body_mass[b]*9.81
    target_heading=Rotation.from_euler('z',p['heading_deg'],degrees=True) if 'heading_deg' in p else Rotation.identity()
    yaw_scale=p.get('yaw_scale',1.)
    result={}
    history=[]
    min_height=100.
    drift=0.
    def record():
        rot=Rotation.from_quat(np.roll(d.qpos[10:14],-1))
        return [*np.round(1000*xyz-home,4).tolist(),*np.round(rot.as_euler('xyz',degrees=True),4).tolist()]
    def move(key,duration,command):
        nonlocal min_height,drift
        steps=int(duration/dt)
        origin=xyz.copy()
        if command is None:
            target=home+[0.,0.,190.]
            if motion.local:
                target[:2]=origin[:2]*1000
            delta=target*.001-origin
        for i in range(steps):
            if command is None:
                f=(i+.5)/steps
                v=delta*(6*f-6*f*f)/duration
                a=delta*(6-12*f)/duration**2
                pos=origin+delta*(3*f*f-2*f**3)
                fg=weight+S.BRICK*.00981
                force=(pos-xyz)*12+(v-d.qvel[6:9])*motion.c+a*fg/9.81
            else:
                fg=weight
                force=np.array([command[0],0.,command[1]])-motion.c*d.qvel[6:9]
            if p.get('tracking',0) and command is not None:
                force[:2]+=tracking(motion,p,xyz[:2]*1000-home[:2],key,p['tracking'])
            force[2]=np.clip(force[2]+fg,0.,1.177)
            force[:2]=np.clip(force[:2],-.25*force[2],.25*force[2])
            norm=np.linalg.norm(force)
            if norm>1.177:
                force*=1.177/norm
            r=Rotation.from_quat(np.roll(d.qpos[10:14],-1))
            d.xfrc_applied[b,:3]=force
            d.xfrc_applied[b,5]=heading(r,d.qvel[9:12],target_heading,yaw_scale)
            driver.advance(m,d)
            if i%5==0:
                min_height=min(min_height,xyz[2]*1000-home[2])
                if key in ('enter','approach','slide'):
                    drift=max(drift,math.hypot(*(d.qpos[:2]*1000-start[:2])))
                if trace:
                    history.append([round(d.time,4),key,*record(),*np.round(1000*d.qpos[:3]-start,4).tolist()])
        result[key]=record()
    opt=motion
    move('enter',opt.free_s,(0.,-opt.land))
    move('approach',opt.approach_s-opt.free_s,(-opt.bias,-opt.land))
    move('slide',opt.slide_s,(opt.slide,-opt.pre))
    move('take_up',.24,(0.,.066))
    move('lift',1.35,None)
    hang=float(np.linalg.norm((d.qpos[:3]-xyz)*1000+S.matrix(d.qpos[10:14])@S.ZERO))
    height=float(d.qpos[2]*1000)
    ok=hang<6 and height>160
    result.update(ok=ok,hang=round(hang,4),brick_height=round(height,4),min_z=round(float(min_height),4),
                  tilt=round(driver.max_tilt,4),peak_N=round(driver.peak,4),drift=round(drift,4))
    if trace:
        result['trace']=history
    return result


def work(job):
    label,index,p,motion,dt=job
    return dict(label=label,index=index,inputs=p,config=asdict(motion),dt=dt,result=exercise(load(dt,motion.slope,p.get('reference',False),p.get('adjustment',0.)),p,motion))


def batch(jobs,name,workers=4):
    start=time.monotonic()
    directory=HERE.parents[2]/'runs'/f'g4-pick-{name}-{datetime.now(timezone.utc):%Y%m%dT%H%M%S%fZ}'
    directory.mkdir(parents=True)
    print(directory,flush=True)
    counts={}
    with ProcessPoolExecutor(workers) as pool,(directory/'rows.jsonl').open('x') as f:
        for row in pool.map(work,jobs,chunksize=3):
            n=counts.setdefault(row['label'],[0,0])
            n[0]+=int(row['result']['ok'])
            n[1]+=1
            print(json.dumps(row,allow_nan=False),file=f,flush=True)
    print(counts,flush=True)
    summary=dict(label='simulated, uncalibrated contact',workers=workers,elapsed_s=time.monotonic()-start,
                 counts={k:dict(ok=a,n=b,wilson95=interval(a,b)) for k,(a,b) in counts.items()})
    (directory/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False))
    return directory


def baseline():
    for r in RADII:
        for i,p in enumerate(radial(r,16 if r else 1)):
            yield f'r{r}',i,p,Motion(),.002
    for i,(p,_) in enumerate(replay()):
        yield 'replay',i,p,Motion(),.002
        yield 'no_xy',i,dict(p,x=0,y=0),Motion(),.002
        yield 'xy_only',i,dict(x=p['x'],y=p['y']),Motion(),.002


if __name__=='__main__':
    batch(baseline(),'baseline')
