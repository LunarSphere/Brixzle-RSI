"""A bistable (over-centre) arm for gripper 2 (#249): a steel compression spring between a post on the hub (A) and a post on the arm (B).

Predicted, quasi-static 2D. Frames, mm, N: pin frame, y along the arm, z up; the arm turns by theta (deg, 0 closed, 30 open) about the pin.
Energy U = k/2 (|A - R(theta) B| - L0)^2 with L0 longer than the shortest |AB|: the spring is squeezed most in the middle, so the arm has
two stable ends. Torque on the arm, N mm, positive opens.
"""
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class Toggle:
    a_y: float = -6.0
    a_z: float = 9.0
    b_y: float = 8.0
    b_z: float = 3.0
    k: float = .5              # N/mm
    L0: float = 20.0           # mm, free length of the spring

    def length(self, th):
        a = np.radians(th); c, s = np.cos(a), np.sin(a)
        by, bz = self.b_y*c - self.b_z*s, self.b_y*s + self.b_z*c
        return np.hypot(self.a_y - by, self.a_z - bz)

    def energy(self, th):
        return .5*self.k*(self.length(th) - self.L0)**2          # N mm

    def torque(self, th):
        h = 1e-3; th = np.asarray(th, float)
        return -(self.energy(th + h) - self.energy(th - h))/(2*math.radians(h))    # N mm per rad = N mm


def profile(t, ths=np.linspace(0, 30, 121)):
    tau = t.torque(ths); i = int(np.argmax(t.energy(ths)))
    return dict(barrier_deg=float(ths[i]), closed_hold=float(-tau[0]), closed_peak=float(-tau[:i+1].min()), open_hold=float(tau[-1]),
                open_peak=float(tau[i:].max()), min_len=float(t.length(ths).min()), max_len=float(t.length(ths).max()))


if __name__ == "__main__":
    print(profile(Toggle()))
