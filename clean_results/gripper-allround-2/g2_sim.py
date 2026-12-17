# From clean_results/gripper-allround/sim.py @ c6a0d10 (gripper 1, this branch).
# Changed: pitch and roll (tilt) can be given to place() and pickup(); the drone holds that tilt. Gripper 1's own
# design.py and station.py are imported unchanged from its folder (read only).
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
G1 = Path(__file__).resolve().parents[1]/"gripper-allround"
sys.path.insert(0, str(G1))          # gripper 1's design and station: read only
import design as D  # noqa: E402
import station as S  # noqa: E402

MM, G0 = 1e-3, 9.81
F, B0 = D.FAMILY, D.BRICK
PLACES = {"stack": 1, "overhang1": "plus_anchored", "overhang2": "plus_cantilever", "overhang3": "plus_cantilever3"}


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


@dataclass(frozen=True)
class Flight:
    """What the drone does. Nothing here is flight code: it drives the sim."""
    descend: float = .08            # m/s onto the seat
    stall: float = .25              # s without sinking before it counts as touched down
    shake: float = 1.0              # m/s^2 sideways while it settles the brick, about 4 Hz
    shake_s: float = .8
    gate: float = 1.0               # mm: release only this close to the seated altitude; 0 releases at the first stall
    tries: int = 6
    unload: float = .10             # m/s, sinks with the thrust of the empty drone, which takes the weight off the fingers
    unload_s: float = .25
    unload_thrust: float = 1.       # share of the empty drone's hover thrust during the unload: below 1 the drone pushes on the brick (and the plunger) with the rest of its weight (gripper 2 only)
    climb: float = .25              # m/s
    creep: float = 0.               # m/s, the first creep_s of the climb after a release (gripper 2: lets the cam open the arms before the hooks take the weight); 0 = none
    creep_s: float = 0.
    lead: float = .15               # m, how far below the brick the drone's target may run while it descends or settles (a smaller lead pushes the brick with less force)


class Sim:
    def __init__(self, p=D.Params(), where="stack", friction=.35, drone=Drone(), station=None, dt=1e-3, looks=False):
        self.looks = looks                                # add the CAD and Crazyflie meshes for pictures
        self.p, self.drone, self.where, self.cfg = p, drone, where, T.TrialConfig()
        self.xc = D.offset_x(p); self.props = D.body_props(p)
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
            end = (p.stub_x - self.xc)*MM; y, z = -s*p.push_y*MM, p.push_z*MM
            ET.SubElement(b, "geom", name=f"stub{side}", type="capsule", size=n([.001]), fromto=n([end - .014, y, z, end - .001, y, z]), mass="0", group="3", rgba=".2 .2 .2 1")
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
        if self.where == "station":
            s = self.st; f, v, w = s.lever_x; lv = S.lever(s); L = (w + 8 - f)/2
            for side, y in (("P", -s.lever_y), ("M", s.lever_y)):
                b = ET.SubElement(world, "body", name=f"lever{side}", pos=n([(v + B0.U)*MM, y*MM, (s.lever_top - 1.5)*MM]))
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
        r = self.pose()[1]; e = (R.from_euler("z", yaw)*(tilt or R.identity())*r.inv()).as_rotvec(); w = r.apply(d.qvel[self.v+3:self.v+6])
        d.xfrc_applied[self.b, :3] = f; d.xfrc_applied[self.b, 3:] = np.clip(c.att[0]*e - c.att[1]*w, -np.array(c.torque), c.torque)

    def _step(self, frames, i, phase):
        mujoco.mj_step(self.m, self.d)
        if frames is not None and i % max(1, round(.033/self.m.opt.timestep)) == 0:
            frames.append((phase, self.d.qpos.copy()))

    def seat_error(self):
        ref = (0, self.placed[0]) if self.placed else None
        return T.pose_error(F, B0, self.d, self.info, self.j, self.target, ref)

    # --- tests -------------------------------------------------------------------------------
    def place(self, dx=0., dy=0., yaw=0., z_bias=0., fl=Flight(), frames=None, height=15., t_max=20., noise_seed=0, roll=0., pitch=0.):
        """Carry the brick to the seat and put it down. dx, dy, yaw: the drone's constant error (mm, deg);
        z_bias: the error of its altitude (mm)."""
        m, d = self.m, self.d; mujoco.mj_resetData(m, d)
        for k, b in enumerate(self.placed):
            activate(m, d, self.info, k, *F.seat_pose(B0, b))
        pos, quat = F.seat_pose(B0, self.target); rz = R.from_euler("z", yaw, degrees=True)
        tilt = R.from_euler("xy", [roll, pitch], degrees=True); rt = rz*tilt       # the drone and its brick tilted together, held there
        c = np.asarray(pos) + [dx, dy, F.release_lift_mm(B0) + height]
        activate(m, d, self.info, self.j, c, np.roll((rt*R.from_quat(np.roll(quat, -1))).as_quat(), 1))
        self.set_drone(c + rt.apply(self.to_drone()), rt); o = d.qpos[self.q:self.q+3].copy()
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
                vel[2] = -fl.descend; tgt[2] = max(tgt[2] - fl.descend*dt, d.qpos[self.q+2] - fl.lead)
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
                mass = self.mg*fl.unload_thrust; vel[2] = -fl.unload; tgt[2] -= fl.unload*dt
                if t - t0 > fl.unload_s:
                    phase, t0 = "climb", t; tgt[2] = d.qpos[self.q+2]; out["released"] = True; out["arms_deg"] = np.degrees(d.qpos[self.arms]).round(1).tolist()
            else:
                v_up = fl.creep if (fl.creep and t - t0 < fl.creep_s) else fl.climb
                mass = self.mg; vel[2] = v_up; tgt[2] += v_up*dt
                if t - t0 > 1.0:
                    break
            self.control(tgt, vel, mass, yw, acc, tilt); self._step(frames, i, phase)
        err, ang = self.seat_error(); lat = T.classify(F.lattice(B0), err, ang, self.cfg.tolerance, self._on_floor())
        away = float(self.pose()[0][2] - (pos[2] + self.to_drone()[2])); out["away_mm"] = round(away, 1)     # the drone must have left, not just waited
        out.update(outcome="dropped in flight" if not out["held"] else "kept (not released)" if not out["released"] else lat if away > 100 else "caught: drone did not get away",
                   err_mm=np.round(err, 2).tolist(), angle_deg=round(ang, 2), tries=min(n + 1, fl.tries), seconds=round(t, 2))
        return out

    def _on_floor(self):
        fl = self.info["floor"]
        return any(fl in (c.geom1, c.geom2) and self.brick in (self.m.geom_bodyid[c.geom1], self.m.geom_bodyid[c.geom2]) for c in self.d.contact[:self.d.ncon])

    def pickup(self, dx=0., dy=0., yaw=0., climb=.15, brick_off=(0., 0.), frames=None, t_max=25., noise_seed=0, roll=0., pitch=0.):
        """Land on the station (dx, dy, yaw off), then climb. Succeeds if the brick hangs where it should at the end."""
        m, d = self.m, self.d; mujoco.mj_resetData(m, d); pos, quat = F.seat_pose(B0, self.target); pos = np.asarray(pos, float)
        activate(m, d, self.info, self.j, pos + [brick_off[0], brick_off[1], .2 + 2*np.abs(brick_off).max()], quat)
        land = pos + self.to_drone(self.st.down); rz = R.from_euler("z", yaw, degrees=True); tilt = R.from_euler("xy", [roll, pitch], degrees=True)
        self.set_drone(land + [dx, dy, 35. + (self.st.capture + 5)*math.tan(math.radians(self.st.slope))], rz*tilt, self.p.open_deg); o = d.qpos[self.q:self.q+3].copy(); tgt = o.copy()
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
                if t - t0 > .4 and (abs(self.pose()[0][2] - land[2] + self.err[2]) > 1.2 or math.degrees(np.linalg.norm(self.pose()[1].as_rotvec()[:2])) > 3):
                    # its altitude or tilt says it is caught: back off, level, try again
                    phase, t0 = "back off", t; n += 1; tgt = d.qpos[self.q:self.q+3].copy()
                    yr = math.radians((4, -4, 0)[n % 3])             # each try a little differently
                elif t - t0 > .4:
                    out["landed_mm"] = np.round(self.pose()[0] - land, 2).tolist(); out["arms_landed_deg"] = np.degrees(d.qpos[self.arms]).round(1).tolist()
                    phase, t0 = "climb", t; tgt = d.qpos[self.q:self.q+3].copy()
            else:
                mass = self.mg + self.mb*min(1., (t - t0)/.1); vel[2] = climb; tgt[2] += climb*dt
                if t - t0 > max(1.2, .18/climb):
                    if (self.hangs()[0] < 6 and body_pose(d, self.info, self.j)[0][2] - pos[2] > 100) or empty >= 2:
                        break
                    empty += 1; phase, t0 = "land", t; tgt = d.qpos[self.q:self.q+3].copy(); tgt[:2] = o[:2]     # its thrust says it carries nothing: land again
                    yr = math.radians((4, -4)[empty % 2])
            self.control(tgt, vel, mass, yr if phase in ("land", "back off") else 0., tilt=tilt if phase in ("land", "back off") else None); self._step(frames, i, phase)
        off, ang = self.hangs(); lift = float(body_pose(d, self.info, self.j)[0][2] - pos[2])       # hanging right is not enough: it must have left the station
        out.update(ok=bool(phase == "climb" and off < 6 and ang < 8 and lift > 100), lifted_mm=round(lift, 1), phase=phase, hang_off_mm=round(off, 1), hang_deg=round(ang, 1), back_offs=n, landings=empty + 1,
                                            arms_deg=np.degrees(d.qpos[self.arms]).round(1).tolist(), seconds=round(t, 2))
        return out

    def carry(self, down_g, side_g, heading=0., seconds=.6):
        """Hold the drone still and turn gravity into what the brick feels in a manoeuvre: down_g along the drone's
        own down axis, side_g across it. 1, 0 is hover. Returns whether the brick still hangs."""
        m, d = self.m, self.d; mujoco.mj_resetData(m, d); m.opt.gravity[:] = 0, 0, -G0; self.err = np.zeros(3)
        for k, b in enumerate(self.placed):
            activate(m, d, self.info, k, *F.seat_pose(B0, b))
        c = np.array([0., 0., 600.]); activate(m, d, self.info, self.j, c, [1, 0, 0, 0]); self.set_drone(c + self.to_drone()); o = d.qpos[self.q:self.q+7].copy()
        a = math.radians(heading); g = np.array([side_g*math.cos(a), side_g*math.sin(a), -down_g])*G0; worst = 0.; dt = m.opt.timestep
        try:
            for i in range(int((.3 + seconds)/dt)):
                m.opt.gravity[:] = (0, 0, -G0) if i*dt < .3 else g
                r = self.pose()[1]                      # a stiff hold (a kinematic one would leave the arms weightless)
                d.xfrc_applied[self.b, :3] = 2000*(o[:3] - d.qpos[self.q:self.q+3]) - 12*d.qvel[self.v:self.v+3]
                d.xfrc_applied[self.b, 3:] = -20*r.as_rotvec() - .05*r.apply(d.qvel[self.v+3:self.v+6]); mujoco.mj_step(m, d); worst = max(worst, *np.degrees(d.qpos[self.arms]))
            off, ang = self.hangs()
        finally:
            m.opt.gravity[:] = 0, 0, -G0
        return {"ok": bool(off < 12 and ang < 15), "off_mm": round(off, 1), "swing_deg": round(ang, 1), "arm_deg": round(float(worst), 1)}


def settings(fl=Flight(), drone=Drone(), p=D.Params()):
    return {"params": asdict(p), "drone": asdict(drone), "flight": asdict(fl), "station": asdict(S.StationParams())}
