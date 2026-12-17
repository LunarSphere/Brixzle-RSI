"""Gripper 2, idea 2: a plunger that presses the seated brick, a push-push memory and a cam that drives the arms (#249).

Simulated, uncalibrated contact; the plunger, latch and cam are IDEAL here (a kinematic function of the sink, a servo on the
arm hinges), to see whether the sequence closes, holds and releases before any latch is designed.

Plunger retraction r (mm, 0 = extended). The tip touches the brick once the gripper has sunk c mm (below the carrying height, relative
to the brick), so r = max(rest, sink - c) up to the stop at B. A press to B toggles the rest position between E (0) and L (latched, `latch`).
The cam maps r to the arm angle: open (`open_deg`) up to r1, closed (0) from r2, linear between. So a press from E closes the arms while
the gripper sinks (r passes r1..r2) and the latch holds them closed at L; a press from L keeps them closed while sunk and opens them on the
way up, when r falls through r2..r1, with the cam driving them (no waiting for the nuts).
"""
from dataclasses import dataclass
import xml.etree.ElementTree as ET

import mujoco

import numpy as np

import g2_tabs as X
from g2_tabs import TabSim, Tab, Flight
from g2_sim import MM


@dataclass(frozen=True)
class Plunger:
    c: float = 1.0          # sink at which the tip touches
    B: float = 4.0          # stroke to the stop
    latch: float = 2.0      # rest position when latched
    r1: float = 0.5         # open up to here (continuous cam, used when hysteresis is False)
    r2: float = 1.5         # closed from here
    lost_motion: bool = True   # the cam is a slot with play: it closes the arms when r rises through r_close and opens them when r falls through r_open
    r_close: float = 0.5
    r_open: float = 2.5
    open_deg: float = 30.0
    T_Nm: float = 3e-3      # largest torque the cam can put on one arm
    kp: float = 5e-2        # N m per rad
    kd: float = 1e-4
    k_stop: float = 1500.   # N per m of overtravel past B
    b_stop: float = 0.      # N s per m: a damped (TPU) stop; the force is k*over + b*(downward speed of the drone), never pulling the drone down
    stop: bool = True       # the stop at B holds the drone up (a force on the drone along z)
    start_latched: bool = False
    free_closed_deg: float = -1.   # >= 0: the slot's play: once both arms are within this angle of closed (and the cam says closed) the cam puts no torque on them, so the nuts and the weight lock act alone
    drive_until: bool = False   # a real lost-motion slot: after a cam event the cam drives the arms only until they reach the target (closed within 1.5 deg, or the open stop); after that it puts no force on them
    hold_Nm: float = 0.     # with drive_until: the largest torque the (spring-loaded) cam link puts on an arm once it has reached its target; enough to hold the arms against the nuts' opening moment, soft enough that the brick can turn them while it settles
    open_after_unlatch: bool = False   # the cam's open drive sits on the exit path: it fires (on r falling through r_open) only after a press that unlatched the plunger, so a rebound at pickup cannot open the arms
    dwell_s: float = 0.     # the press gate: the latch toggles only after the plunger has been held at its stop this long (a dashpot or slow pawl in a real latch); a settle spike is shorter than the unload press
    rearm_h: float = -1.    # >= 0 (with `rearm` set it applies to the latched state only): armed again only once the press has been released by this much, measured on the sink (sink - c < B - rearm_h), so a rebound of the drone cannot toggle twice; the latch needs a lockout for that
    T_open_Nm: float = -1.  # >= 0: the largest cam torque for OPENING an arm (the press is the brick's weight 0.24 N on a 4 mm lever arm at a placement, about 1 mN m); T_Nm stays the closing cap (the landing presses with the drone's weight, about 2 mN m)
    release_toggle: bool = False   # no latch: the arms' state is the memory. A press past r_arm arms the cam; when the plunger comes back down through r_fire (the drone lifts off) the cam toggles the arms (closed <-> open)
    r_arm: float = 1.6
    r_fire: float = 1.2
    heart: bool = False   # the latch is the heart-cam track of g2_heart (a follower driven by the plunger through the rocker); no dwell, no flags: the slot's geometry decides which event can fire
    heart_track: dict = None   # overrides for g2_heart.Track
    r_drop: float = 0.   # > 0: fire when r falls this far below its peak since arming (ignores r_fire)
    toggle: tuple = None    # (a_y, a_z, b_y, b_z, k N/mm, L0 mm): an over-centre steel spring on each arm hinge (g2_toggle.Toggle); its torque is added to the arms and stores the opening energy
    toggle_margin: float = 2.   # deg: with a toggle the cam drives only until the arm is this far past the barrier on the target side; the spring finishes the swing
    toggle_margin_open: float = -1.   # deg: the same for opening only (< 0: use toggle_margin). A toggle with a small barrier (the stock spring's 4 deg) has almost no torque 2 deg past it, so the cam drives the opening further
    rearm: float = -1.      # >= 0: the push-push is armed again only once r is back within `rearm` of its new rest (extended) or below the midpoint of the latch step (latched): a bounce cannot toggle twice. < 0: armed once r < B - 1


class PlungerSim(TabSim):
    def __init__(self, plunger=Plunger(), **kw):
        self.pl = plunger; self.cam_work = 0.; self._tg = None
        if plunger.toggle:
            from g2_toggle import Toggle
            self._tg = Toggle(*plunger.toggle); ths = np.linspace(0, plunger.open_deg, 301); self._tg_barrier = float(ths[int(np.argmax(self._tg.energy(ths)))])
        self.cmd = plunger.latch > 0 and plunger.start_latched; self.last_r = 0.; self.rest = plunger.latch if plunger.start_latched else 0.; self.pressed = False; self.log = []; self.sink_max = {}; self.driving = False; self.press_t0 = None; self.armed_open = False; self.armed = False; self._hold_t0 = None; self.peak = 0.
        self.hf = None
        if plunger.heart:
            import g2_heart as H
            self.hf = H.Follower(H.Track(**(plunger.heart_track or {})))
        super().__init__(Tab(depth=0), **kw)

    def r_now(self):
        p = self.pl
        if self.hf is not None:
            import g2_heart as H
            return float(np.clip(H.r_of_s(self.hf.p[1]), 0., p.B))
        return float(np.clip(max(self.rest, self.sink_rel() - p.c), 0., p.B))

    def theta_cmd(self, r):
        p = self.pl; u = np.clip((r - p.r1)/(p.r2 - p.r1), 0., 1.); return np.radians(p.open_deg)*(1 - u)

    def _step(self, frames, i, phase):
        p, m, d = self.pl, self.m, self.d
        if self.hf is not None:
            import g2_heart as H
            self.hf.move_to(H.s_of_r(float(np.clip(self.sink_rel() - p.c, 0., p.B))))
        r = self.r_now()
        self.sink_max[phase] = max(self.sink_max.get(phase, -9.), self.sink_rel())
        if r < p.B - 1e-6:
            self.press_t0 = None
        elif self.press_t0 is None:
            self.press_t0 = d.time
        if p.heart:
            pass                                                    # the latch is the track
        elif p.release_toggle:
            if r >= p.r_arm:
                if self._hold_t0 is None:
                    self._hold_t0 = d.time
                if d.time - self._hold_t0 >= p.dwell_s - 1e-9:
                    self.armed = True                       # the press has been held at its stop for the dwell: a settle spike is shorter
            if p.r_drop > 0:
                if self.armed:
                    self.peak = max(self.peak, r)
                    if r < self.peak - p.r_drop:
                        self.cmd = not self.cmd; self.driving = True; self.armed = False; self._hold_t0 = None; self.log.append((round(d.time, 3), "closed" if self.cmd else "open", round(self.sink_rel(), 2)))
                if not self.armed and r < p.r_arm:
                    self._hold_t0 = None
                if self.armed is False:
                    self.peak = r
            elif r <= p.r_fire:
                if self.armed and r < self.last_r:          # the plunger comes back down: the cam toggles the arms
                    self.cmd = not self.cmd; self.driving = True; self.armed = False; self.log.append((round(d.time, 3), "closed" if self.cmd else "open", round(self.sink_rel(), 2)))
                self._hold_t0 = None
            self.last_r = r
            th = 0. if self.cmd else np.radians(p.open_deg)
        elif not self.pressed and r >= p.B - 1e-6 and d.time - self.press_t0 >= p.dwell_s - 1e-9:
            self.pressed = True; self.rest = 0. if self.rest > 0 else p.latch; self.armed_open = self.rest == 0.; self.log.append((round(d.time, 3), "latched" if self.rest > 0 else "extended", round(self.sink_rel(), 2)))
        elif self.pressed and (self.sink_rel() - p.c < p.B - p.rearm_h if p.rearm_h >= 0 and (p.rearm < 0 or self.rest > 0) else r < (p.B - 1.0 if p.rearm < 0 else p.rearm if self.rest <= 0 else p.B - .5*(p.B - p.latch))):
            self.pressed = False
        if p.release_toggle:
            pass
        elif p.lost_motion:
            if r > self.last_r and self.last_r < p.r_close <= r and (not p.heart or not self.cmd):
                self.cmd = True; self.driving = True
            elif r < self.last_r and self.last_r > p.r_open >= r and (self.armed_open or not p.open_after_unlatch) and (not p.heart or self.cmd):
                self.cmd = False; self.driving = True; self.armed_open = False
            self.last_r = r
            th = 0. if self.cmd else np.radians(p.open_deg)
        else:
            th = self.theta_cmd(r)
        if p.drive_until and self.driving:
            qs = [d.qpos[m.jnt_qposadr[m.joint(k).id]] for k in "PM"]
            if self._tg is not None:
                mo = p.toggle_margin if p.toggle_margin_open < 0 else p.toggle_margin_open
                done = (max(qs) < np.radians(self._tg_barrier - p.toggle_margin)) if self.cmd else (min(qs) > np.radians(self._tg_barrier + mo))
            else:
                done = (max(qs) < np.radians(1.5)) if self.cmd else (min(qs) > np.radians(p.open_deg - 1.5))
            if done:
                self.driving = False
        for j in "PM":
            a = m.jnt_dofadr[m.joint(j).id]; q = d.qpos[m.jnt_qposadr[m.joint(j).id]]
            slack = self.cmd and p.free_closed_deg >= 0 and max(d.qpos[m.jnt_qposadr[m.joint(k).id]] for k in "PM") < np.radians(p.free_closed_deg)
            lim = p.hold_Nm if (p.drive_until and not self.driving) else p.T_Nm
            cam = 0. if slack else float(np.clip(p.kp*(th - q) - p.kd*d.qvel[a], -lim, (min(lim, p.T_open_Nm) if p.T_open_Nm >= 0 else lim)))
            self.cam_work += max(0., cam*d.qvel[a])*m.opt.timestep
            d.qfrc_applied[a] = cam + (float(self._tg.torque(np.degrees(q)))*1e-3 if self._tg is not None else 0.)
        over = (self.sink_rel() - p.c - p.B)/1000.
        if p.stop and over > 0:
            d.xfrc_applied[self.b, 2] += max(0., p.k_stop*over - p.b_stop*d.qvel[self.v+2])
        TabSim.__bases__[0]._step(self, frames, i, phase)


@dataclass(frozen=True)
class Tip:
    """The plunger as a real body in the scene: a rod with a ball tip that rides in the brick's pit at x = 22, y = 0 (the pit's
    flat bottom is 8.9 mm up, 8 mm wide, and it rises about 1:1 to the peaks at x = -8 and 50)."""
    x_brick: float = 22.0
    bottom_z: float = 8.9         # the pit's lowest point in the brick frame
    radius: float = 2.0
    rod_r: float = .75
    mass_g: float = .6            # carbon rod and ball
    spring_Nm: float = 50.0       # N per m: the return spring
    preload_N: float = 0.2        # N: it holds the plunger out until the drone leans more than this on it
    latch_Nm: float = 400.0       # N per m: the latch's stop
    damping: float = .15          # N s per m


class TipSim(PlungerSim):
    """PlungerSim with the plunger modelled in MuJoCo: a slide joint, the return spring, the latch stop, the stop at B, and a ball tip that
    touches the brick, so the pit can centre the gripper."""
    def __init__(self, plunger=Plunger(stop=False), tip=Tip(), **kw):
        self.tip = tip; self._pl0 = plunger
        super().__init__(plunger, **kw)
        pb = self.m.body("plug").id                                  # like the arms: collides with the brick only, not with the gripper
        for g in range(self.m.ngeom):
            if self.m.geom_bodyid[g] == pb:
                self.m.geom_contype[g], self.m.geom_conaffinity[g] = 2, 1
        self.pj = self.m.joint("plug"); self.pq = self.m.jnt_qposadr[self.pj.id]; self.pd = self.m.jnt_dofadr[self.pj.id]

    def _bodies(self, asset, world):
        super()._bodies(asset, world)
        d = next(b for b in world.iter("body") if b.get("name") == "drone"); t = self.tip
        z_top = (t.bottom_z + t.radius + self._pl0.c) - (self.p.zp - self.p.pin_z)          # drone frame: ball centre at carrying height with the tip c above the pit floor
        pl = ET.SubElement(d, "body", name="plug", pos=f"{(t.x_brick - self.xc)*MM} 0 {z_top*MM}")
        ET.SubElement(pl, "inertial", mass=str(t.mass_g*1e-3), pos="0 0 .03", diaginertia="2e-8 2e-8 1e-9")
        ET.SubElement(pl, "joint", name="plug", type="slide", axis="0 0 1", range=f"0 {self._pl0.B*MM}", limited="true", damping=str(t.damping))
        ET.SubElement(pl, "geom", name="plug_ball", type="sphere", size=str(t.radius*MM), mass="0", group="3", rgba=".9 .9 .2 1", contype="1", conaffinity="1")
        ET.SubElement(pl, "geom", name="plug_rod", type="capsule", fromto=f"0 0 0 0 0 {(self.p.zp - self.p.pin_z - (t.bottom_z + t.radius + self._pl0.c) + 14)*MM}", size=str(t.rod_r*MM), mass="0", group="3", rgba=".2 .2 .2 1", contype="1", conaffinity="1")

    def set_drone(self, *a, **k):
        super().set_drone(*a, **k); self.d.qpos[self.pq] = self.rest*MM; mujoco.mj_forward(self.m, self.d)

    def r_now(self):
        return float(self.d.qpos[self.pq]/MM)

    def _step(self, frames, i, phase):
        t, d = self.tip, self.d
        q = d.qpos[self.pq]; rest = self.rest*MM
        d.qfrc_applied[self.pd] = -(t.preload_N + t.spring_Nm*q) if q >= rest else t.latch_Nm*(rest - q)
        super()._step(frames, i, phase)


def station_pickup(sim, dx=0., dy=0., yaw=0., roll=0., pitch=0., climb=.15, t_max=12., rest_s=.5, frames=None, creep=0., creep_s=0.):
    """Land on gripper 1's station (funnel, ledges, nest; its levers are inert here) with `sim` (a PlungerSim or TipSim built with where="station"),
    stand there with the motors off, then climb, as `Sim.pickup` does but without its "caught, back off" loop (the plunger's stop may hold
    the gripper higher than the ledges). Succeeds if the brick hangs within 6 mm and 8 deg and has gone up more than 100 mm."""
    import math
    import mujoco
    from scipy.spatial.transform import Rotation as R
    import g2_sim as G
    self = sim; m, d = self.m, self.d; mujoco.mj_resetData(m, d)
    pos, quat = G.F.seat_pose(G.B0, self.target); pos = np.asarray(pos, float)
    G.activate(m, d, self.info, self.j, pos + [0, 0, .2], quat)
    land = pos + self.to_drone(self.st.down); rz = R.from_euler("z", yaw, degrees=True); tilt = R.from_euler("xy", [roll, pitch], degrees=True)
    self.set_drone(land + [dx, dy, 35. + (self.st.capture + 5)*math.tan(math.radians(self.st.slope))], rz*tilt, self.p.open_deg)
    tgt = d.qpos[self.q:self.q+3].copy(); dt = m.opt.timestep; phase, t0, still, t, yr = "land", 0., 0., 0., math.radians(yaw); self.err = np.zeros(3); out = {}; n = 0
    for i in range(int(t_max/dt)):
        t = i*dt; vel = np.zeros(3); mass = self.mg
        if phase == "land":
            vel[2] = -.12; tgt[2] = max(tgt[2] - .12*dt, d.qpos[self.q+2] - .2)
            still = still + dt if abs(d.qvel[self.v+2]) < .02 and t - t0 > .4 else 0.
            if still > .15:
                phase, t0 = "rest", t
        elif phase == "back off":
            vel[2] = .12; tgt[2] += .12*dt
            if t - t0 > .4:
                phase, t0 = "land", t
        elif phase == "rest":
            mass = 0.; tgt = d.qpos[self.q:self.q+3].copy(); tgt[2] -= .02
            if t - t0 > rest_s and self.sink_rel() < -2. and n < 6:      # caught on the funnel, not down: back off, turn a little, try again
                n += 1; phase, t0, still = "back off", t, 0.; yr = math.radians(yaw + (4, -4, 0)[n % 3]); tgt = d.qpos[self.q:self.q+3].copy()
            elif t - t0 > rest_s:
                out["landed_sink_mm"] = round(self.sink_rel(), 2); out["arms_landed_deg"] = np.degrees(d.qpos[self.arms]).round(1).tolist(); phase, t0 = "climb", t; tgt = d.qpos[self.q:self.q+3].copy()
        else:
            v_up = creep if (creep and t - t0 < creep_s) else climb
            mass = self.mg + self.mb*min(1., (t - t0)/.1); vel[2] = v_up; tgt[2] += v_up*dt
            if t - t0 > max(1.2, .18/climb) + creep_s:
                break
        self.control(tgt, vel, mass, yr if phase in ("land", "back off") else 0., tilt=tilt if phase in ("land", "back off") else None); self._step(frames, i, phase)
    out["back_offs"] = n
    off, ang = self.hangs(); lift = float(G.body_pose(d, self.info, self.j)[0][2] - pos[2])
    out.update(ok=bool(off < 6 and ang < 8 and lift > 100), lifted_mm=round(lift, 1), hang_off_mm=round(off, 1), hang_deg=round(ang, 1), arms_deg=np.degrees(d.qpos[self.arms]).round(1).tolist(), latch_log=list(self.log), rest=self.rest)
    return out
