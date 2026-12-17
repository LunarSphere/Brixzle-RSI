"""Buildable over-centre springs for gripper 2 (#249): a search for the toggle's post positions that fit the real parts.

Predicted, quasi-static 2D (no sim). The sim's first toggle (K1, `g2_energy.CHOSEN`, A = (8, 6) mm on the hub side, B = (5, 3) mm on the arm) cannot be built:
post A lies in the swept path of the arm pair's 2 mm tie rod (the tie's centre moves on a circle of radius 8.73 mm, A is at radius 10.0 and at the angle the tie passes at 13 deg
of opening), and the spring is squeezed to 4.17 mm, which is at or below the solid length of a 0.2 mm wire spring with the rate 0.05 N/mm. This search keeps the toggle model
(`g2_toggle.Toggle`) and adds the constraints of the real parts:

- post A (fixed, on a bracket under the spine bar) clears the tie rod's swept path by its radius (0.9) plus the rod's (1.0) plus 0.3 mm;
- the spring's body (a 3 mm OD cylinder along A-B(theta), seen in the y-z plane as a 3 mm wide strip) clears the tie rod (radius 1.0) by 0.3 mm over the whole swing;
- the spring is never tighter than its solid length plus 1.0 mm, and never at its free length (it stays compressed by at least 0.4 mm);
- the spring's direction turns by at most 28 deg over the swing, so the ends stay seated on 1.6 mm posts in a 2.6 mm inner diameter;
- the spring is a 0.2 mm wire, 3.0 mm OD (mean diameter 2.8 mm) steel spring: rate k = G d^4 / (8 D^3 n) with G = 70 GPa (textbook value for stainless wire, not checked
  against a supplier), so the solid length (n + 2) d follows from k.
"""
import itertools
import math

import numpy as np

from g2_toggle import Toggle

G_STEEL, WIRE, MEAN_D = 70000.0, 0.2, 2.8      # N/mm^2, mm, mm
TIE = (8.0, 3.5)                               # the arm pair's tie rod, in the arm's frame (design.Params.tie_y, tie_z)
THS = np.linspace(0.0, 30.0, 61)


def active_coils(k):
    return G_STEEL*WIRE**4/(8*MEAN_D**3*k)


def solid_len(k):
    return (active_coils(k) + 2)*WIRE


def rot(y, z, th_deg):
    a = np.radians(th_deg); c, s = np.cos(a), np.sin(a)
    return y*c - z*s, y*s + z*c


def seg_point_dist(ay, az, by, bz, py, pz):
    """Distance from points (py, pz) to the segment A-B (arrays broadcast)."""
    dy, dz = by - ay, bz - az; L2 = dy*dy + dz*dz + 1e-12
    t = np.clip(((py - ay)*dy + (pz - az)*dz)/L2, 0, 1)
    return np.hypot(py - (ay + t*dy), pz - (az + t*dz))


BAR = (2.0, 8.0, 13.5)            # the spine bar at the springs' x: half width in y, z from 8.0 to 13.5 (g2_latch_cad.spine_solid)


def seg_rect_dist(ay, az, by, bz, ry, rz, n=25):
    """Smallest distance from the segment A-B(theta) (B an array over the swing) to an axis-aligned rectangle (ry = (y0, y1), rz = (z0, z1)), by sampling the segment."""
    t = np.linspace(0, 1, n)[:, None]; py = ay + t*(by - ay); pz = az + t*(bz - az)
    dy = np.maximum(np.maximum(ry[0] - py, py - ry[1]), 0); dz = np.maximum(np.maximum(rz[0] - pz, pz - rz[1]), 0)
    return np.hypot(dy, dz).min(axis=0)


def evaluate(ay, az, by, bz, k, L0):
    """Metrics of one candidate over the swing, or None."""
    by_t, bz_t = rot(by, bz, THS); ty, tz = rot(TIE[0], TIE[1], THS)
    length = np.hypot(ay - by_t, az - bz_t)
    if length.min() < solid_len(k) + 1.0 or length.max() > L0 - 0.4:
        return None
    if np.hypot(ay - ty, az - tz).min() < 1.0 + 0.9 + 0.3:
        return None
    if seg_point_dist(ay, az, by_t, bz_t, ty, tz).min() < 1.5 + 1.0 + 0.3:
        return None
    if seg_rect_dist(ay, az, by_t, bz_t, (-BAR[0], BAR[0]), (BAR[1], BAR[2])).min() < 1.5 + 0.4:      # the spring against the spine bar
        return None
    ang = np.degrees(np.arctan2(by_t - ay, bz_t - az)); swing = float(np.ptp(np.unwrap(np.radians(ang)))*180/np.pi)
    if swing > 28.0:
        return None
    t = Toggle(ay, az, by, bz, k, L0); E = t.energy(THS); tau = t.torque(THS); i = int(np.argmax(E))
    return dict(barrier=float(THS[i]), closed_hold=float(-tau[0]), open_hold=float(tau[-1]), min_len=float(length.min()), max_len=float(length.max()), swing=swing,
                to_open_mJ=float(E[i] - E[0]), to_close_mJ=float(E[i] - E[-1]), peak_close_torque=float(tau[i:].max()), i=i, n=len(THS))


def robust(ay, az, by, bz, k, L0, kscale=(0.7, 1.3), dL=(-0.5, 0.5)):
    """Worst case over the spring's rate and free-length tolerance: does the toggle still hold the closed end and the open end and keep its barrier between 3 and 14 deg?"""
    worst = dict(closed_hold=9e9, open_hold=9e9, bmin=99., bmax=0., closed_hold_max=0.)
    for ks, dl in itertools.product(kscale, dL):
        m = evaluate(ay, az, by, bz, k*ks, L0 + dl)
        if m is None:
            return None
        worst["closed_hold"] = min(worst["closed_hold"], m["closed_hold"]); worst["closed_hold_max"] = max(worst["closed_hold_max"], m["closed_hold"])
        worst["open_hold"] = min(worst["open_hold"], m["open_hold"]); worst["bmin"] = min(worst["bmin"], m["barrier"]); worst["bmax"] = max(worst["bmax"], m["barrier"])
    return worst


def search(k=0.05, L0s=(8.0, 10.0, 12.0)):
    out = []
    for ay, az, by, bz, L0 in itertools.product(np.arange(6, 15.1, 1.0), np.arange(1, 13.1, 1.0), np.arange(-2, 10.1, 1.0), np.arange(-6, 8.1, 1.0), L0s):
        m = evaluate(ay, az, by, bz, k, L0)
        if m is None or not (5.0 <= m["barrier"] <= 12.0 and 0.3 <= m["closed_hold"] <= 0.7 and m["open_hold"] >= 0.5):
            continue
        r = robust(ay, az, by, bz, k, L0)
        if r is None or r["closed_hold"] < 0.12 or r["closed_hold_max"] > 1.2 or r["bmin"] < 3.0 or r["bmax"] > 14.0 or r["open_hold"] < 0.3:
            continue
        out.append((r["closed_hold"], (float(ay), float(az), float(by), float(bz), k, float(L0)), m, r))
    return out


# --- the chosen design: the spring pivots on the arm pair's own tie rod ------------------------------------------------------------------------
# A first search (`search`, B free on the arm) found toggles, but a fixed post on the arm turns 56 deg against the spring (the arm turns 30 deg and the spring's own
# direction 27 deg the other way), which a post inside a coil cannot follow, and a second rod through each arm pair would add 0.6 g. So the arm end of the spring is a free
# ring on the tie rod (it turns to line up with the spring, the effective pivot is the rod's centre), whose flat seat face is SEAT mm from the rod's centre along the spring.
SEAT = 2.2                                     # mm: the ring's radius, the seat face's distance from the tie rod's centre
# The first design needed a custom 0.05 N/mm spring (McMaster made to order: $250 a pack of 10, about $1000 for the four packs needed, 2026-12-17). The chosen design now uses a stock
# Lee Spring part from its catalogue (compression-springs-lee-spring-us.pdf, row CI 008C 05: OD 0.102 in = 2.59 mm, wire 0.008 in, free length 0.5 in = 12.7 mm, rate 0.91 lbf/in,
# solid height 0.089 in = 2.27 mm). A was found by a search over A for every stock spring in the catalogue (the one that holds at the lowest force with the rate +-10% and the free length +-0.4 mm).
STOCK_TOGGLE = dict(part="CI 008C 05", od=2.59, wire=0.2, L0=12.7, k=0.91*0.175127, solid=2.27)
CHOSEN = dict(a=(19.0, 10.0), k=STOCK_TOGGLE["k"], L0=STOCK_TOGGLE["L0"], solid=STOCK_TOGGLE["solid"], od=STOCK_TOGGLE["od"])   # A, the fixed seat on a bracket under the spine bar (pin frame, P side; M is mirrored in y); rate N/mm; free length mm


def tie_pivot(ay, az, k, L0, sd=SEAT, solid=None, od=3.0):
    """Metrics of a toggle whose arm end pivots on the tie rod (predicted, quasi-static 2D), or None if a constraint fails: the spring (seat to seat) is never tighter than its
    solid length + 1.0 mm nor within 0.4 mm of its free length, its body clears the spine bar by 0.4 mm, and A (a 2 mm radius boss) clears the tie rod's path by 0.3 mm."""
    th = THS; ty, tz = rot(TIE[0], TIE[1], th)
    length = np.hypot(ay - ty, az - tz) - sd
    if length.min() < (solid_len(k) if solid is None else solid) + 1.0 or length.max() > L0 - 0.4:
        return None
    if np.hypot(ay - ty, az - tz).min() < 2.0 + 1.0 + 0.3:
        return None
    if seg_rect_dist(ay, az, ty, tz, (-BAR[0], BAR[0]), (BAR[1], BAR[2])).min() < od/2 + 0.4:
        return None
    t = Toggle(ay, az, TIE[0], TIE[1], k, L0 + sd); E = t.energy(th); tau = t.torque(th); i = int(np.argmax(E))
    ang = np.degrees(np.unwrap(np.arctan2(ty - ay, tz - az)))
    return dict(barrier=float(th[i]), closed_hold=float(-tau[0]), open_hold=float(tau[-1]), min_len=float(length.min()), max_len=float(length.max()), swing=float(np.ptp(ang)),
                to_open_mJ=float(E[i] - E[0]), to_close_mJ=float(E[i] - E[-1]))


if __name__ == "__main__":
    ay, az = CHOSEN["a"]; print("chosen", CHOSEN, {k: round(v, 3) for k, v in tie_pivot(ay, az, CHOSEN["k"], CHOSEN["L0"], solid=CHOSEN["solid"], od=CHOSEN["od"]).items()})
    res = search()
    print(len(res), "feasible")
    for h, g, m, r in sorted(res, key=lambda x: -x[0])[:12]:
        print(g, {k: round(v, 2) for k, v in m.items() if k not in ("i", "n")}, {k: round(v, 2) for k, v in r.items()})
