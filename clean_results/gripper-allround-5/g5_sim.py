# From clean_results/gripper-allround/sim.py @ 8b2ee42, same repository.
# Changed initialization, tail collisions, preload torques, attitude, transit, altitude and matched inputs.
"""Free bodies in the G1 contact rig. The G5 spring is an equivalent curved-angle torque."""
import json
import math
import sys
import time
from pathlib import Path
import numpy as np
import mujoco
from scipy.spatial.transform import Rotation as R
import g5_design as D
from g5_design import G, S, HERE
import sim as baseline
from sim import T, F, B0, MM, Flight, Drone, Placement, build_scene, activate, position_noise, body_pose
sys.path.insert(0, str(HERE.parent/"gripper-comparison-4-5-6"/"benchmark"))
from cases import cases, LAYOUTS

PLACES = dict(baseline.PLACES, foundation=0)


class Sim(baseline.Sim):
    def __init__(self, p=D.Params(), where="stack", friction=.35, drone=Drone(), station=None, dt=.002, looks=False, scales=()):
        self.looks = looks                                # add the CAD and Crazyflie meshes for pictures
        self.p, self.drone, self.where, self.cfg = p, drone, where, T.TrialConfig()
        self.xc = D.offset_x(p); self.props = D.body_props(p, scales)
        ph = T.Physics(timestep=dt, friction=friction, contact_timeconst=.004, iterations=50)
        static, bases = None, []
        if where == "station":
            self.st = station or S.StationParams(); self.parts = S.pieces(p, self.st)
            static = [q for v in self.parts.values() for q in v]; self.placed, self.target = [], Placement(0, 0)
            static = [q + [B0.U, 0, 0] for q in static]
        else:
            lay = T.edge_layout if PLACES[where] in T.EDGE_CASES else T.rig_layout
            self.placed, self.target, base = lay(F.lattice(B0), PLACES[where]); bases = [base]
        kinds = [F.part_for(b.course, b.direction) for b in (*self.placed, self.target)]
        self.m, _, self.info = build_scene(F, B0, {F.parts[0]: D.brick_body()}, bases, len(kinds), ph, visual=True,
                                           body_parts=kinds, static=static, extra=self._bodies)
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


        self.arm_v = [m.jnt_dofadr[m.joint(a).id] for a in "PM"]
        self.scale = 1.
        self.tol = 0.
        self.tilt0 = (0.,0.)
        self.bias = 0.
        self.log = []
        self.loss = .05

    def _bodies(self,asset,world):
        # G1 provides all guard, nest, finger and seesaw collisions. Remove counterweights.
        super()._bodies(asset,world)
        for k in "PM":
            parent = world.find(f"body[@name='drone']/body[@name='{k}']")
            for i in range(2):
                parent.remove(parent.find(f"geom[@name='{k}{i}_4']"))
                # Clip the flat tail to the new length and include its reinforced stub.
                x=G.stations(self.p)[k][i]
                q=asset.find(f"mesh[@name='{k}{i}_3']")
                pts = np.array([(x+w*self.p.arm_t/2-self.xc, (1 if k=='P' else -1)*y,z)
                                for y,z in [(0,1.6),(0,-1.6),(-12,-7.6),(-17.1,-7.6),(-17.1,1.6)]
                                for w in (1,-1)])
                q.set("vertex",baseline._numbers(pts*MM))

    def _step(self,frames,i,phase):
        for j,v in zip(self.arms,self.arm_v):
            tq = D.flex(self.p,math.degrees(self.d.qpos[j]))['torque_Nmm']
            # Small force loss opposing motion approximates slip and hysteresis.
            self.d.qfrc_applied[v] = self.scale*tq*(1-self.loss*np.tanh(self.d.qvel[v]*2))*1e-3
        if frames is not None and i%max(1,round(.04/self.m.opt.timestep))==0:
            pos,r=self.pose()
            frames.append(dict(phase=phase,drone=pos.tolist(),q=np.roll(r.as_quat(),1).tolist(),
                          a=np.degrees(self.d.qpos[self.arms]).tolist(),lever=[float(self.d.joint("lever"+k).qpos[0]) for k in "PM"] if self.where=="station" else [],
                          bricks=[list(map(np.ndarray.tolist,body_pose(self.d,self.info,n))) for n in range(self.j+1)]))
        mujoco.mj_step(self.m,self.d)

    def set_drone(self,pos_mm,rot=R.identity(),arm_deg=0.):
        super().set_drone(pos_mm,rot*R.from_euler('xy',self.tilt0,degrees=True),arm_deg)

    def transit(self,accel,frames=None):
        """Continue the pickup without resetting. One accel/brake stroke and a settling hold."""
        m,d=self.m,self.d
        dt=m.opt.timestep
        start=d.qpos[self.q:self.q+3].copy()
        tgt=start.copy()
        velocity=np.zeros(3)
        worst=0.
        for i in range(round(1.35/dt)):
            t=i*dt
            a=accel if .25<=t<.55 else -accel if .55<=t<.85 else 0.
            acceleration=np.array([.8*a,.6*a,0.])
            velocity+=acceleration*dt
            tgt+=velocity*dt
            self.control(tgt,velocity,self.mg+self.mb,acc=acceleration*(self.mg+self.mb)/self.mg)
            self._step(frames,i,'accelerate' if a>0 else 'brake' if a<0 else 'hold')
            worst=max(worst,self.hangs()[0])
        return dict(ok=bool(worst<6),peak_error_mm=round(worst,3),
                    travel_mm=np.round((d.qpos[self.q:self.q+3]-start)/MM,2).tolist())

    def place(self, dx=0., dy=0., yaw=0., z_bias=0., fl=Flight(), frames=None, height=15., t_max=20., noise_seed=0, prior=None):
        """Carry the brick to the seat and put it down. dx, dy, yaw: the drone's constant error (mm, deg);
        z_bias: the error of its altitude (mm)."""
        m, d = self.m, self.d; mujoco.mj_resetData(m, d)
        for k, b in enumerate(self.placed):
            activate(m, d, self.info, k, *F.seat_pose(B0, b))
        pos, quat = F.seat_pose(B0, self.target); rz = R.from_euler("z", yaw, degrees=True)
        c = np.asarray(pos) + [dx, dy, F.release_lift_mm(B0) + height]
        rot = rz*R.from_euler("xy",self.tilt0,degrees=True)
        if prior is None:
            activate(m, d, self.info, self.j, c, np.roll((rot*R.from_quat(np.roll(quat, -1))).as_quat(), 1))
            self.set_drone(c + rot.apply(self.to_drone()), rz)
        else:
            # Translate the entire suspended assembly into a new world frame. Preserve the
            # measured relative pose, joint state and all velocities. No angle reinitialization.
            bp,bq=body_pose(prior.d,prior.info,prior.j)
            drone,orient=prior.pose()
            v=prior.info["qvel"][prior.j]
            activate(m,d,self.info,self.j,c+self.to_drone()+bp-drone,bq,prior.d.qvel[v:v+3],prior.d.qvel[v+3:v+6])
            super().set_drone(c+self.to_drone(),orient)
            d.qpos[self.arms]=prior.d.qpos[prior.arms]
            d.qvel[self.arm_v]=prior.d.qvel[prior.arm_v]
            d.qvel[self.v:self.v+6]=prior.d.qvel[prior.v:prior.v+6]
            mujoco.mj_forward(m,d)
        o = d.qpos[self.q:self.q+3].copy()
        z_seat = (pos[2] + self.to_drone()[2])*MM; tgt = o.copy(); dt = m.opt.timestep; yr = math.radians(yaw)
        phase, t0, still, n = "hold", 0., 0., 0; out = {"held": False, "released": False}
        ring = np.array([(0, 0), (8, 0), (-8, 0), (0, 8), (0, -8), (8, 8), (-8, -8)])*MM
        noise = position_noise(self.drone, noise_seed, int(t_max/dt), dt)
        for i in range(int(t_max/dt)):
            self.err = noise[i]
            t = i*dt; vel = np.zeros(3); acc = np.zeros(3); mass = self.mg + self.mb; yw = yr
            if phase == "hold":
                if t > .4:
                    phase, t0 = "descend", t; out["held"] = self.hangs()[0] < 6
            elif phase in ("descend", "settle"):
                vel[2] = -fl.descend; tgt[2] = max(tgt[2] - fl.descend*dt, d.qpos[self.q+2] - .15)
                still = still + dt if d.qvel[self.v+2] > -.25*fl.descend and t - t0 > .25 else 0.
                if phase == "descend" and still > fl.stall:
                    phase, t0 = "settle", t
                if phase == "settle":
                    w = 2*math.pi*4*(t - t0); acc[:2] = fl.shake*math.sin(w), fl.shake*math.sin(.73*w); yw = yr + math.radians(4)*math.sin(w/2)
                    at_seat = abs((d.qpos[self.q+2] - z_seat)/MM + z_bias + self.err[2]) < fl.gate if fl.gate else True
                    if at_seat and t - t0 > .2:
                        out["before"] = np.round([*self.seat_error()[0], self.seat_error()[1]], 1).tolist()
                        phase, t0 = "unload", t; tgt = d.qpos[self.q:self.q+3].copy()
                    elif t - t0 > fl.shake_s:
                        n += 1
                        if n >= fl.tries:
                            break
                        phase, t0 = "lift", t; tgt[:2] = o[:2] + ring[n % 7]; tgt[2] = d.qpos[self.q+2]
            elif phase == "lift":
                vel[2] = .1; tgt[2] += .1*dt
                if t - t0 > .35:
                    phase, t0, still = "descend", t, 0.
            elif phase == "unload":
                mass = self.mg; vel[2] = -fl.unload; tgt[2] -= fl.unload*dt
                if t - t0 > fl.unload_s:
                    phase, t0 = "climb", t; tgt[2] = d.qpos[self.q+2]; out["released"] = True; out["arms_deg"] = np.degrees(d.qpos[self.arms]).round(1).tolist()
            else:
                mass = self.mg; vel[2] = fl.climb; tgt[2] += fl.climb*dt
                if t - t0 > 1.0:
                    break
            self.control(tgt, vel, mass, yw, acc)
            if phase in ("hold","descend"):
                # Bounded attitude tracking error through first touch, then return level.
                r=self.pose()[1]
                e=(rot*r.inv()).as_rotvec()
                w=r.apply(d.qvel[self.v+3:self.v+6])
                limits=np.array(self.drone.torque)
                d.xfrc_applied[self.b,3:]=np.clip(self.drone.att[0]*e-self.drone.att[1]*w,-limits,limits)
                if "first_contact_deg" not in out:
                    for contact in d.contact[:d.ncon]:
                        a,b=m.geom_bodyid[[contact.geom1,contact.geom2]]
                        if self.brick in (a,b) and (a==0 or b==0 or a in self.info["bodies"][:self.j] or b in self.info["bodies"][:self.j]):
                            out["first_contact_deg"]=r.as_euler("xyz",degrees=True).round(2).tolist()
                            break
            self._step(frames, i, phase)
        err, ang = self.seat_error(); lat = T.classify(F.lattice(B0), err, ang, self.cfg.tolerance, self._on_floor())
        away = float(self.pose()[0][2] - (pos[2] + self.to_drone()[2])); out["away_mm"] = round(away, 1)     # the drone must have left, not just waited
        out.update(outcome="dropped in flight" if not out["held"] else "kept (not released)" if not out["released"] else lat if away > 100 else "caught: drone did not get away",
                   err_mm=np.round(err, 2).tolist(), angle_deg=round(ang, 2), tries=min(n + 1, fl.tries), seconds=round(t, 2))
        return out

    def pickup(self, dx=0., dy=0., yaw=0., climb=.15, brick_off=(0., 0.), frames=None, t_max=25., noise_seed=0):
        """Land on the station (dx, dy, yaw off), then climb. Succeeds if the brick hangs where it should at the end."""
        m, d = self.m, self.d; mujoco.mj_resetData(m, d); pos, quat = F.seat_pose(B0, self.target); pos = np.asarray(pos, float)
        activate(m, d, self.info, self.j, pos + [brick_off[0], brick_off[1], .2 + 2*np.abs(brick_off).max()], quat)
        land = pos + self.to_drone(self.st.down); rz = R.from_euler("z", yaw, degrees=True)
        self.set_drone(land + [dx, dy, 35. + self.bias + (self.st.capture + 5)*math.tan(math.radians(self.st.slope))], rz, self.p.open_deg); o = d.qpos[self.q:self.q+3].copy(); tgt = o.copy()
        dt = m.opt.timestep; phase, t0, still, n, empty = "land", 0., 0., 0, 0; yr = math.radians(yaw); out = {}
        noise = position_noise(self.drone, noise_seed, int(t_max/dt), dt)
        for i in range(int(t_max/dt)):
            self.err = noise[i]
            t = i*dt; vel = np.zeros(3)
            if phase == "land":
                vel[2] = -.12; tgt[2] = max(tgt[2] - .12*dt, d.qpos[self.q+2] - .2); mass = self.mg
                still = still + dt if abs(d.qvel[self.v+2]) < .02 and t - t0 > .4 else 0.
                if still > .15:
                    phase, t0, still = "rest", t, 0.
            elif phase == "back off":
                mass = self.mg; vel[2] = .12; tgt[2] += .12*dt
                if t - t0 > .4:
                    phase, t0 = "land", t
            elif phase == "rest":                         # motors off: it stands on the ledges
                mass = 0.; tgt = d.qpos[self.q:self.q+3].copy(); tgt[2] -= .02
                if t - t0 > .4 and (math.degrees(np.linalg.norm(self.pose()[1].as_rotvec()[:2])) > 3):
                    # its altitude or tilt says it is caught: back off, level, try again
                    phase, t0 = "back off", t; n += 1; tgt = d.qpos[self.q:self.q+3].copy()
                    yr = math.radians((4, -4, 0)[n % 3])             # each try a little differently
                elif t - t0 > .4:
                    out["landed_mm"] = np.round(self.pose()[0] - land, 2).tolist(); out["arms_landed_deg"] = np.degrees(d.qpos[self.arms]).round(1).tolist()
                    phase, t0 = "climb", t; tgt = d.qpos[self.q:self.q+3].copy()
            else:
                mass = self.mg + self.mb*min(1., (t - t0)/.1); vel[2] = climb; tgt[2] += climb*dt
                if t - t0 > max(1.2, .18/climb):
                    break  # one lift attempt, no access to true brick pose to trigger retries
            self.control(tgt, vel, mass, yr if phase in ("land", "back off") else 0.); self._step(frames, i, phase)
        off, ang = self.hangs(); lift = float(body_pose(d, self.info, self.j)[0][2] - pos[2])       # hanging right is not enough: it must have left the station
        out.update(ok=bool(phase == "climb" and off < 6 and ang < 8 and lift > 100), lifted_mm=round(lift, 1), phase=phase, hang_off_mm=round(off, 1), hang_deg=round(ang, 1), back_offs=n, landings=empty + 1,
                                            arms_deg=np.degrees(d.qpos[self.arms]).round(1).tolist(), seconds=round(t, 2))
        return out


def pilot():
    s = Sim(where="station")
    print(s.mg,s.mb,flush=True)
    for scale in (1.,.5,2.):
        s.scale=scale
        r=s.pickup(t_max=5)
        print("pick",scale,r,flush=True)
        if r["ok"]:
            print(s.transit(1.5),flush=True)
    t = Sim(where="stack")
    for scale in (1.,0.,.5,2.):
        t.scale=scale
        print("place",scale,t.place(fl=Flight(gate=0,tries=1),t_max=4),flush=True)


if __name__=="__main__":
    pilot()
