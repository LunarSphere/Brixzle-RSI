# From clean_results/gripper-allround-2/g2_sim.py @ 8b2ee42.
# G6 CAD inertia and gravity paddles, one continuous station + transport + stack world, no reset.
"""MuJoCo tests of the weight-locked tongs on allround (#249): pickup, carrying and placement.

The repo's own drop scene (bricks, base, friction, seat judgement: engine/sim), plus a Crazyflie 2.1
Brushless flown by a position controller with crazyflow's gains, and the gripper with its CAD masses.
Simulated, uncalibrated contact. Not simulated: rotor wash, battery sag, estimator noise within a run, the
motors (the controller applies force and torque directly, within thrust, 14 deg tilt and torque limits), the play in the hinges.
"""
from dataclasses import asdict, dataclass
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.signal import lfilter
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation as R

from brixzle.engine.sim import trials as T
from brixzle.engine.sim.scene import _mesh, _numbers, activate, body_pose, build_scene
from brixzle.families.interface import Placement
import g6_design as D
import g6_station as S
MM, G0 = 1e-3, 9.81
F, B0 = D.FAMILY, D.BRICK
PLACES = {"foundation": 0, "stack": 1, "overhang1": "plus_anchored", "overhang2": "plus_cantilever", "overhang3": "plus_cantilever3"}


@dataclass(frozen=True)
class Drone:
    mass_g: float = 39.7            # 37 g with guards (datasheet Rev 3) and the 2.7 g Lighthouse deck
    inertia: tuple = (25e-6, 28e-6, 49e-6)          # kg m^2, crazyflow cf21B_500
    kp: tuple = (.4, .4, 1.25)      # N/m, crazyflow's Mellinger gains: a soft drone, which contact can push aside
    kd: tuple = (.2, .2, .5)        # N s/m
    thrust_N: float = 1.177         # 4 x 30 gf (datasheet)
    tilt: float = .25               # largest sideways force, as a share of the thrust (14 deg)
    torque: tuple = (6e-3, 6e-3, 1.5e-3)            # N m, roll and pitch, yaw (guesses; yaw below the 2 mN m predicted)
    att: tuple = (.02, 8e-4)        # N m/rad, N m s/rad (guesses)
    noise_mm: tuple = (0., 0.)      # std of a slowly wandering position error the drone cannot see: (x and y each, z)
    noise_s: float = .5             # its correlation time (guess)


def position_noise(drone, seed, n, dt):
    """(n, 3) mm: a seeded, first-order wandering error of the drone's own position estimate."""
    std = np.array([drone.noise_mm[0], drone.noise_mm[0], drone.noise_mm[1]], float)
    if not std.any():
        return np.zeros((n, 3))
    rng = np.random.default_rng(seed); a = math.exp(-dt/drone.noise_s); w = rng.standard_normal((n, 3))
    w[1:] *= math.sqrt(1 - a*a)
    return lfilter([1.], [1., -a], w, axis=0)*std


class Sim:
    def __init__(self, p=D.Params(), where="stack", friction=.35, drone=Drone(), station=None, dt=1e-3, looks=False):
        self.looks = looks                                # add the CAD and Crazyflie meshes for pictures
        self.p, self.drone, self.where, self.cfg = p, drone, where, T.TrialConfig()
        self.xc = D.offset_x(p); self.props = D.body_props(p)
        ph = T.Physics(timestep=dt, friction=friction, contact_timeconst=.004, iterations=50)
        lay = T.edge_layout if PLACES[where] in T.EDGE_CASES else T.rig_layout
        self.placed, self.target, base = lay(F.lattice(B0), PLACES[where])
        bases = [base]
        self.st = station or S.StationParams()
        self.parts = S.pieces(p, self.st)
        self.origin = np.array([F.seat_pose(B0,self.target)[0][0]+420., 0., 0.])
        static = [q + self.origin for v in self.parts.values() for q in v]
        kinds = [F.part_for(b.course, b.direction) for b in (*self.placed, self.target)]
        self.m, _, self.info = build_scene(F, B0, {F.parts[0]: D.brick_body()}, bases, len(kinds), ph, visual=True,
                                           body_parts=kinds, static=static, extra=self._bodies, sleep=True)
        m = self.m; self.d = mujoco.MjData(m); self.j = len(self.placed)
        self.b = m.body("drone").id; jn = m.joint("drone").id; self.q, self.v = m.jnt_qposadr[jn], m.jnt_dofadr[jn]
        self.arms = [m.jnt_qposadr[m.joint(a).id] for a in "PM"]
        own = {self.b, m.body("P").id, m.body("M").id}
        for i in range(m.ngeom):                          # the gripper's parts are held apart by their stops, not by contact
            if m.geom_bodyid[i] in own:
                m.geom_contype[i], m.geom_conaffinity[i] = 2, 1
            elif m.geom_contype[i]:
                m.geom_contype[i], m.geom_conaffinity[i] = 1, 3
        self.brick = self.info["bodies"][self.j]; self.mg = sum(m.body_mass[i] for i in own); self.mb = m.body_mass[self.brick]

    def _bodies(self, asset, world):
        p, dr = self.p, self.drone; n = _numbers; st = D.stations(p)
        d = ET.SubElement(world, "body", name="drone", pos="0 0 1.5"); ET.SubElement(d, "freejoint", name="drone")
        fm, fc, fI = self.props["frame"]; M = dr.mass_g + fm; c = fm*fc/M
        I = np.diag(dr.inertia)*1e9
        for a, q, J in ((dr.mass_g, np.zeros(3), np.zeros((3, 3))), (fm, fc, fI)):
            e = q - c; I = I + J + a*((e @ e)*np.eye(3) - np.outer(e, e))
        inert = lambda el, M, c, I: ET.SubElement(el, "inertial", mass=str(M*1e-3), pos=n(c*MM),
                                                  fullinertia=n([x*1e-9 for x in (I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2])]))
        inert(d, M, c, I)
        def hull(el, name, pts, rgba):
            _mesh(asset, name, pts); ET.SubElement(el, "geom", name=name, type="mesh", mesh=name, rgba=rgba, mass="0", group="3", contype="1", conaffinity="1")
        for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
            ET.SubElement(d, "geom", name=f"ring{i}", type="cylinder", size=n([.0344, .0038]), pos=n([sx*.0354, sy*.0354, .0117]), mass="0", group="3", rgba=".1 .1 .1 .4")
            ET.SubElement(d, "geom", name=f"foot{i}", type="capsule", size=n([.0012]), fromto=n([sx*.0354, sy*.0354, -.01414, sx*.0354, sy*.0354, 0]), mass="0", group="3", rgba=".1 .1 .1 1")
        for i, (ax, side, mid) in enumerate((a, k, j) for a in (0, 1) for k in (1, -1) for j in (1, -1)):
            at = lambda r, z: np.array([side*r, mid*S.MOTOR_XY, z] if ax == 0 else [mid*S.MOTOR_XY, side*r, z])*MM
            for k, (u, v) in enumerate(zip(S.STRUT, S.STRUT[1:])):
                ET.SubElement(d, "geom", name=f"strut{i}_{k}", type="capsule", size=n([.001]), fromto=n([*at(*u), *at(*v)]), mass="0", group="3", rgba=".1 .1 .1 1")
        ext = lambda poly, x, t: np.array([(x + k*t/2 - self.xc, y, z + p.pin_z) for y, z in poly.exterior.coords[:-1] for k in (1, -1)])
        for i, x in enumerate(st["hub"]):
            hull(d, f"hub{i}", ext(D.hub_profile(p).convex_hull, x, p.arm_t), ".9 .6 .2 1")
        x0, _, x1, _ = D.spine_profile(p, self.xc).bounds
        ET.SubElement(d, "geom", name="spine", type="box", size=n([(x1-x0)/2*MM, .002, .00275]), pos=n([((x0+x1)/2-self.xc)*MM, 0, (p.pin_z+10.75)*MM]), mass="0", group="3", rgba=".9 .6 .2 1")
        L = D.rods(p)[0][1]/2; mid = sum(D.PEAKS)/2 - self.xc
        ET.SubElement(d, "geom", name="pin", type="capsule", size=n([.001]), fromto=n([(mid-L)*MM, 0, p.pin_z*MM, (mid+L)*MM, 0, p.pin_z*MM]), mass="0", group="3", rgba=".2 .2 .2 1")
        for side, s in (("P", 1), ("M", -1)):
            b = ET.SubElement(d, "body", name=side, pos=n([0, 0, p.pin_z*MM]))
            m, c, I = self.props[side]; inert(b, m, c - [0, 0, p.pin_z], I)
            ET.SubElement(b, "joint", name=side, type="hinge", axis=n([s, 0, 0]), range=n([0, math.radians(p.open_deg)]), limited="true",
                          damping="1e-6", frictionloss=str(self.hinge_friction))
            for i, x in enumerate(st[side]):
                for k, poly in enumerate(D.arm_pieces(p)):
                    pts = np.array([(x + w*p.arm_t/2 - self.xc, s*y, z) for y, z in poly.exterior.coords[:-1] for w in (1, -1)])
                    hull(b, f"{side}{i}_{k}", pts, ".85 .25 .25 1")
            ty,tz = s*p.tie_y*MM,p.tie_z*MM
            ET.SubElement(b,"geom",name="tie"+side,type="capsule",size=".001",
                          fromto=n([(st[side][0]-self.xc)*MM,ty,tz,(st[side][1]-self.xc)*MM,ty,tz]),
                          mass="0",group="3",contype="1",conaffinity="1")
            end = (p.stub_x - self.xc)*MM; y, z = -s*p.push_y*MM, p.push_z*MM
            ET.SubElement(b, "geom", name=f"stub{side}", type="capsule", size=n([.001]), fromto=n([end - (dict(D.rods(p))["stub "+side]-1)*MM, y, z, end - .001, y, z]), mass="0", group="3", rgba=".2 .2 .2 1")
        if self.looks:
            import trimesh
            def see(el, name, mesh, rgba, shift=(0, 0, 0)):
                _mesh(asset, f"see_{name}", mesh.vertices + shift, mesh.faces)
                ET.SubElement(el, "geom", type="mesh", mesh=f"see_{name}", rgba=rgba, mass="0", group="2", contype="0", conaffinity="0")
            for k, c in (("frame", ".2 .22 .26 1"), ("guards", ".12 .12 .13 1"), ("props", ".55 .85 .2 1")):
                q = trimesh.load(D.REF/f"cf21B_{k}.stl"); q.apply_scale(1000 if q.extents.max() < 1 else 1); see(d, k, q, c)
            rods = {"pin": ".1 .1 .1 1", "tie": ".1 .1 .1 1", "stub": ".1 .1 .1 1", "nut": ".75 .76 .78 1"}
            for body, items in D.assembly(p, 0.).items():
                el = d if body == "frame" else next(b for b in d.findall("body") if b.get("name") == body)
                for k, q, _ in items:
                    col = rods.get(k.rstrip("01"), ".96 .62 .16 1" if body == "frame" else ".86 .22 .2 1")
                    see(el, f"{body}_{k}", D.to_mesh(q), col, (0, 0, 0) if body == "frame" else (0, 0, -p.pin_z))
        if self.st:
            s = self.st; f, v, w = s.lever_x; lv = S.lever(s); L = (w + 8 - f)/2
            for side, y in (("P", -s.lever_y), ("M", s.lever_y)):
                b = ET.SubElement(world, "body", name=f"lever{side}", pos=n([(v + self.origin[0])*MM, (y+self.origin[1])*MM, (s.lever_top - 1.5)*MM]))
                J = lv["J_g_mm2"]*1e-9; ET.SubElement(b, "inertial", mass=str(lv["mass_g"]*1e-3), pos=n([lv["com_mm"]*MM, 0, 0]), diaginertia=n([J/5, J, J]))
                ET.SubElement(b, "joint", name=f"lever{side}", type="hinge", axis="0 1 0", range=n([-.5, 0]), limited="true", damping="2e-6", frictionloss="5e-6")
                ET.SubElement(b, "geom", name=f"lever{side}", type="box", size=n([L*MM, s.lever_w/2*MM, .0015]), pos=n([(f - v + L)*MM, 0, 0]), mass="0", rgba=".3 .7 .4 1", group="3", contype="1", conaffinity="1")

    hinge_friction = 5e-6           # N m a pair: PLA on a 1 mm radius pin under the arms' weight and more (guess)

    # --- state -------------------------------------------------------------------------------
    def to_drone(self, down=0.):
        """Drone origin seen from the brick (mm) when the fingers carry it."""
        return np.array([self.xc, 0., self.p.zp - self.p.pin_z + down])

    def set_drone(self, pos_mm, rot=R.identity(), arm_deg=0.):
        d = self.d; d.qpos[self.q:self.q+3] = np.asarray(pos_mm)*MM; d.qpos[self.q+3:self.q+7] = np.roll(rot.as_quat(), 1)
        d.qpos[self.arms] = math.radians(arm_deg); mujoco.mj_forward(self.m, d)

    def pose(self):
        return self.d.qpos[self.q:self.q+3]/MM, R.from_quat(np.roll(self.d.qpos[self.q+3:self.q+7], -1))

    def hangs(self):
        """How far the brick is from where the fingers carry it, in the drone's frame: (mm, deg)."""
        pos, r = self.pose(); bp, bq = body_pose(self.d, self.info, self.j); br = R.from_quat(np.roll(bq, -1))
        e = r.inv().apply(bp - pos) + self.to_drone(); return float(np.linalg.norm(e)), float(math.degrees((r.inv()*br).magnitude()))

    err = np.zeros(3)              # mm, the drone's position error right now

    def control(self, tgt, vel, mass, yaw=0., acc=(0., 0., 0.), tilt=None):
        d, c = self.d, self.drone; pos = d.qpos[self.q:self.q+3] + self.err*MM; v = d.qvel[self.v:self.v+3]
        f = np.array(c.kp)*(tgt - pos) + np.array(c.kd)*(np.asarray(vel) - v) + self.mg*np.asarray(acc); f[2] += mass*G0
        f[2] = np.clip(f[2], 0, c.thrust_N); f[:2] = np.clip(f[:2], -c.tilt*f[2], c.tilt*f[2])
        if np.linalg.norm(f)>c.thrust_N:
            f *= c.thrust_N/np.linalg.norm(f)
        r = self.pose()[1]; e = (R.from_euler("z", yaw)*(tilt or R.identity())*r.inv()).as_rotvec(); w = r.apply(d.qvel[self.v+3:self.v+6])
        self.max_force=max(self.max_force,float(np.linalg.norm(f))); d.xfrc_applied[self.b, :3] = f; d.xfrc_applied[self.b, 3:] = np.clip(c.att[0]*e - c.att[1]*w, -np.array(c.torque), c.torque) * min(1.,f[2]/.2)

    def _step(self, frames, i, phase):
        mujoco.mj_step(self.m, self.d)
        if frames is not None and i % max(1, round(.033/self.m.opt.timestep)) == 0:
            frames.append((phase, self.frame()))

    def seat_error(self):
        ref = (0, self.placed[0]) if self.placed else None
        return T.pose_error(F, B0, self.d, self.info, self.j, self.target, ref)

    def frame(self):
        q=self.d.qpos
        return dict(drone=q[self.q:self.q+7].tolist(),arms=q[self.arms].tolist(),
                    bricks=[q[j:j+7].tolist() for j in self.info['qpos']],
                    levers=[float(q[self.m.jnt_qposadr[self.m.joint('lever'+a).id]]) for a in 'PM'])


def cycle(row,frames=None,dt=.002,p=D.Params(),drone=Drone(att=(.2,.004)),hinge=5e-6,
          settle=.42,unload=.65,creep=.25,stroke=.0035):
    """One continuous contact world. Setpoints depend only on drone pose, rate and time."""
    ex=lambda k: row['pick_'+k]
    ey=lambda k: row['place_'+k]
    s=Sim(p,where=row['layout'],friction=row['mu'],drone=drone,dt=dt)
    m,d=s.m,s.d
    # Quantify a machining/assembly error as the angular offset of the stop slot.
    for a in "PM":
        j=m.joint(a).id
        m.jnt_range[j]+=row["tolerance_mm"]/math.hypot(p.tie_y,p.tie_z)
    for a in 'PM':
        m.dof_frictionloss[m.jnt_dofadr[m.joint(a).id]]=hinge
    for j,pl in enumerate(s.placed):
        activate(m,d,s.info,j,*F.seat_pose(B0,pl))
    activate(m,d,s.info,s.j,s.origin+[0,0,.2],[1,0,0,0])
    land=s.origin+s.to_drone(s.st.down)
    start=land+[ex('x_mm'),ex('y_mm'),130+ex('z_mm')]
    yp=math.radians(ex('yaw_deg'))
    tilt=R.from_euler('xy',[ex('roll_deg'),ex('pitch_deg')],degrees=True)
    s.set_drone(start,R.from_euler('z',yp)*tilt,p.open_deg)
    target=np.array(F.seat_pose(B0,s.target)[0])+s.to_drone()
    approach=(target+[ey('x_mm'),ey('y_mm'),180+ey('z_mm')])*MM
    ya=math.radians(ey('yaw_deg'))
    final=R.from_euler('xy',[ey('roll_deg'),ey('pitch_deg')],degrees=True)
    phase='arrival'
    s.max_force=0
    t0=still=0.
    tgt=start*MM
    out=dict(pickup=False,transport=False,seat=False,release=False,withdraw=False,cycle=False,
             failure='engagement',tries=1)
    max_sink=0.
    max_premature=0.
    one_end_deg=0.
    max_arm=0.
    worst=0.
    for i in range(int(19/dt)):
        age=i*dt-t0
        v=np.zeros(3)
        u=np.zeros(3)
        yaw=0.
        rt=R.identity()
        M=s.mg
        pos=d.qpos[s.q:s.q+3]
        speed=d.qvel[s.v+2]
        if phase=='arrival':
            yaw,rt=yp,tilt
            v[2]=-.12
            tgt[2]=max(tgt[2]+v[2]*dt,pos[2]-.12)
            still=still+dt if abs(speed)<.02 and age>.4 else 0.
            if still>.15:
                phase,t0='station rest',i*dt
        elif phase=='station rest':
            M=.34*s.mg
            tgt=pos.copy()
            tgt[2]-=.02
            if age>.43:
                out['landing_mm']=np.round(pos*1000-land,2).tolist()
                out['engagement_deg']=np.degrees(d.qpos[s.arms]).round(2).tolist()
                phase,t0='lift',i*dt
                tgt=pos.copy()
        elif phase=='lift':
            M+=s.mb*min(1.,age/.1)
            v[2]=.16
            tgt[2]+=v[2]*dt
            if .14<age<.27 and speed>.32 and out["tries"]==1:
                # Empty response to the pickup thrust ramp. Re-enter at the same
                # horizontal estimate. No brick pose or hinge state is used.
                out['tries']=2
                out['retry_speed']=float(speed)
                out['initial_landing_mm']=out['landing_mm']
                phase,t0='retry hover',i*dt
                tgt=pos.copy()
                tgt[2]+=.04
                still=0.
                yp=0.
                tilt=R.identity()
            elif age>1.30:
                off,ang=s.hangs()
                h=body_pose(d,s.info,s.j)[0][2]
                out.update(lift_mm=round(h,2),lift_offset_mm=round(off,2),lift_angle_deg=round(ang,2),
                           station_reset_deg=np.degrees(s.frame()['levers']).round(2).tolist())
                if off>6 or ang>8 or h<100:
                    break
                out.update(pickup=True,first_pickup=out['tries']==1,failure='transport excursion')
                phase,t0='brake lift',i*dt
                tgt=pos.copy()
        elif phase=='retry hover':
            if age>.55:
                phase,t0='arrival',i*dt
                tgt=pos.copy()
        elif phase=='brake lift':
            M+=s.mb
            if age>.36:
                phase,t0='transport',i*dt
                a=tgt.copy()
                delta=approach-a
                dur=math.sqrt(5.78*np.linalg.norm(delta)/row['accel_m_s2'])
        elif phase=='transport':
            M+=s.mb
            x=min(1.,age/dur)
            blend=x**3*(10+x*(-15+6*x))
            tgt=a+delta*blend
            v=delta*(30*x*x*(1-x)**2/dur)
            acc=delta*(60*x*(1-x)*(1-2*x)/dur**2)
            u=acc*M/s.mg
            yaw=ya*blend
            rt=R.from_rotvec(final.as_rotvec()*blend)*R.from_euler('xy',[-acc[1]/G0,acc[0]/G0])
            if i%10==0:
                worst=max(worst,s.hangs()[0])
                max_arm=max(max_arm,float(np.degrees(d.qpos[s.arms]).max()))
            if age>dur+.36:
                out["gross_transport_loss"]=bool(s.hangs()[0]>40)
                out.update(max_transport_error_mm=round(worst,2),max_arm_deg=round(max_arm,1),arrival_offset_mm=np.round(pos*1000-target,2).tolist())
                if worst>9 or s.hangs()[1]>10:
                    break
                phase,t0,still='approach',i*dt,0.
                out.update(transport=True,failure='no touchdown')
        elif phase in ('approach','settle'):
            M+=s.mb
            yaw,rt=ya,final
            v[2]=-.08
            tgt[2]=max(tgt[2]+v[2]*dt,pos[2]-.12)
            still=still+dt if speed>-.02 and age>.25 else 0.
            if phase=='approach' and still>.24:
                phase,t0='settle',i*dt
                out['touch_deg']=np.degrees(d.qpos[s.arms]).round(2).tolist()
            if phase=='settle':
                w=2*math.pi*4*(i*dt-t0)
                u[:2]=math.sin(w),math.sin(.73*w)
                yaw+=math.radians(4)*math.sin(w/2)
                if i*dt-t0>settle:
                    err,ang=s.seat_error()
                    out.update(pre_unload_mm=np.round(err,2).tolist(),pre_unload_deg=round(ang,2),
                               pre_unload_arms_deg=np.degrees(d.qpos[s.arms]).round(2).tolist())
                    phase,t0='unload',i*dt
                    tgt=pos.copy()
        elif phase=='unload':
            yaw,rt=ya,final
            v[2]=-stroke/.15 if age<=.15 else 0.
            tgt[2]+=v[2]*dt
            if age>unload:
                out['open_deg']=np.degrees(d.qpos[s.arms]).round(2).tolist()
                phase,t0='withdraw',i*dt
                tgt=pos.copy()
        else:
            yaw,rt=ya,final
            v[2]=.02 if age<creep else .23
            tgt[2]+=v[2]*dt
            if age>creep+.8:
                break
        if phase in ("approach","settle"):
            max_premature=max(max_premature,float(np.degrees(d.qpos[s.arms]).max()))
            if i%4==0 and d.ncon>0:
                contacts=d.contact[:d.ncon]
                b1=m.geom_bodyid[contacts.geom1]
                b2=m.geom_bodyid[contacts.geom2]
                is_seat=np.logical_or((b1==s.brick)&(b2<=len(s.placed)),(b2==s.brick)&(b1<=len(s.placed)))
                if np.any(is_seat):
                    # Signed contact x in a world-aligned 6 mm central dead band.
                    xx=contacts.pos[is_seat,0]*1000-body_pose(d,s.info,s.j)[0][0]
                    if xx.min()>6 or xx.max()<-6:
                        one_end_deg=max(one_end_deg,float(np.degrees(d.qpos[s.arms]).max()))
        if phase in ("unload","withdraw") and d.qpos[s.arms].min()<math.radians(12):
            max_sink=max(max_sink,target[2]-1000*pos[2])
        s.control(tgt,v,M,yaw,u,rt)
        s._step(frames,i,phase)
    err,ang=s.seat_error()
    result=T.classify(F.lattice(B0),err,ang,s.cfg.tolerance,False)
    away=pos[2]*1000-target[2]
    out.update(max_pre_unload_deg=round(max_premature,2),max_one_end_deg=round(one_end_deg,2),max_early_sink_mm=round(max_sink,2),outcome=result,err_mm=np.round(err,2).tolist(),angle_deg=round(ang,2),away_mm=round(away,2),
               final_arms_deg=np.degrees(d.qpos[s.arms]).round(1).tolist(),peak_N=round(s.max_force,4),seconds=round(i*dt,3))
    if phase=='withdraw':
        base=[float(np.linalg.norm(body_pose(d,s.info,j)[0]-F.seat_pose(B0,b)[0])) for j,b in enumerate(s.placed)]
        out.update(seat=result=='seated',withdraw=bool(away>100),
                   release=bool(s.hangs()[0]>40 and min(out['final_arms_deg'])>22),
                   structure_shift_mm=round(max(base,default=0),2))
        out.update(cycle=False,failure='premature opening' if max_premature>18 else 'seat' if not out['seat'] else 'release' if not out['release'] else
                   'withdraw' if not out['withdraw'] else 'disturbed' if max(base,default=0)>2 else '')
        out['cycle']=not out['failure']
    return out


if __name__=='__main__':
    import time
    from g6_review import cases
    t=time.monotonic()
    for row in cases(n=1,radius=0):
        for key in row:
            if key.endswith(('_deg','_mm')):
                row[key]=0.
        print(row['layout'],cycle(row),time.monotonic()-t,flush=True)
