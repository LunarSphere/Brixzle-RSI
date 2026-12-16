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
    stop: bool = True       # the stop at B holds the drone up (a force on the drone along z)
    start_latched: bool = False


class PlungerSim(TabSim):
    def __init__(self, plunger=Plunger(), **kw):
        self.pl = plunger; self.cmd = plunger.latch > 0 and plunger.start_latched; self.last_r = 0.; self.rest = plunger.latch if plunger.start_latched else 0.; self.pressed = False; self.log = []
        super().__init__(Tab(depth=0), **kw)

    def r_now(self):
        p = self.pl; return float(np.clip(max(self.rest, self.sink_rel() - p.c), 0., p.B))

    def theta_cmd(self, r):
        p = self.pl; u = np.clip((r - p.r1)/(p.r2 - p.r1), 0., 1.); return np.radians(p.open_deg)*(1 - u)

    def _step(self, frames, i, phase):
        p, m, d = self.pl, self.m, self.d
        r = self.r_now()
        if not self.pressed and r >= p.B - 1e-6:
            self.pressed = True; self.rest = 0. if self.rest > 0 else p.latch; self.log.append((round(d.time, 3), "latched" if self.rest > 0 else "extended", round(self.sink_rel(), 2)))
        elif self.pressed and r < p.B - 1.0:
            self.pressed = False
        if p.lost_motion:
            if r > self.last_r and self.last_r < p.r_close <= r:
                self.cmd = True
            elif r < self.last_r and self.last_r > p.r_open >= r:
                self.cmd = False
            self.last_r = r
            th = 0. if self.cmd else np.radians(p.open_deg)
        else:
            th = self.theta_cmd(r)
        for j in "PM":
            a = m.jnt_dofadr[m.joint(j).id]; q = d.qpos[m.jnt_qposadr[m.joint(j).id]]
            d.qfrc_applied[a] = float(np.clip(p.kp*(th - q) - p.kd*d.qvel[a], -p.T_Nm, p.T_Nm))
        over = (self.sink_rel() - p.c - p.B)/1000.
        if p.stop and over > 0:
            d.xfrc_applied[self.b, 2] += p.k_stop*over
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
