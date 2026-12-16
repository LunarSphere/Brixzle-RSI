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
import numpy as np

import g2_tabs as X
from g2_tabs import TabSim, Tab, Flight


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
