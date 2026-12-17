"""Gripper 2: the push-push latch as a heart-cam track, and a check that it toggles (#249).

Predicted, quasi-static 2D; nothing here is a sim result until `g2_plunger.PlungerSim` runs it (`Plunger.heart`).

The plunger (stroke r, 0 = extended) turns a rocker; the rocker's long arm carries a spring-wire follower whose tip rides in a track cut in a
fixed plate. The tip's position along the track is s = R_OUT * atan(r / A_IN) (mm of arc), across it x (the wire bends, so x is free and soft).
The track is drawn for the tip's CENTRE: walls are lines the centre may not cross; a gate is a wall that can be crossed in one direction only
(a printed floor step: the wire tip drops over it and cannot climb it). There is no bias spring: the sloped walls steer the tip.

    start E (s = 0)  --press-->  left channel, over the gate G1 at its top, to the top  --release-->  slides down the sloped top into the
    pocket P (s = S_POCKET): LATCHED.  --press-->  up the pocket wall to the sloped ceiling, which pushes the tip right over the right lobe
    --release-->  down the right channel (one-way gate G2 at its foot)  --press-->  G2's slope and the island's foot send it to the left channel: E.

Frames: x across the track (mm, right +), y = s along it (mm, up = pressed). Only the plunger's z-force moves the tip, so the tip moves
vertically and slides along any slope it meets.
"""
from dataclasses import dataclass
import math

import numpy as np

R_OUT, A_IN = 26.0, 4.0           # rocker: long arm and the plunger's lever arm (mm)


def s_of_r(r):
    return R_OUT*math.atan(r/A_IN)


def r_of_s(s):
    return A_IN*math.tan(s/R_OUT)


L_REST, B_STROKE = 2.2, 3.0       # the pocket's plunger retraction (the latched rest) and the stroke to the soft stop (mm)


@dataclass(frozen=True)
class Track:
    """Centre-space layout (mm), found by a random search over widths and slopes (see ITERATIONS.md, iteration 47): x positions left to right;
    heights above the pocket floor `sp`. Printed widths are in `printed`."""
    sp: float = s_of_r(L_REST)       # pocket floor
    s_top: float = s_of_r(B_STROKE)  # the full press
    xLo: float = -2.4                # left outer wall
    xLi: float = -1.6469             # left channel / left lobe
    xP0: float = 0.1000             # pocket's left wall
    xP1: float = 0.5630              # pocket's right wall
    xRi: float = 1.9828              # right lobe / right channel
    xRo: float = 2.6390              # right outer wall
    dp: float = 1.0774               # pocket depth (left wall height above the floor)
    gL: float = 1.9056               # rise of the sloped top over the left lobe+channel (y at xLo minus y at xP0)
    gap: float = 0.8631              # centre clearance under the ceiling at the pocket's left wall
    m: float = 0.4625                # ceiling slope (dy/dx)
    dr: float = 0.9062               # right lobe's top: rise from the pocket's right wall to the ridge at xRi
    yb1: float = 4.1275              # island foot, high end at the left channel's mouth (y)
    yb0: float = 2.2705              # island foot, low end at the right edge (y); G2 continues the line over the right channel


def build(t=Track()):
    """Wall segments (a, b, n_free): the tip may not cross from the side n_free points to. Gates are marked 'gate'."""
    yP = t.sp + t.dp
    top = lambda x: yP + (t.xP0 - x)*t.gL/(t.xP0 - t.xLo)           # sloped top line, descends to the right
    S = []
    def seg(a, b, n, kind="wall"):
        S.append((np.array(a, float), np.array(b, float), np.array(n, float)/np.hypot(*n), kind))
    big = t.s_top + 3.0
    seg((t.xLo, 0), (t.xLo, big), (1, 0)); seg((t.xRo, 0), (t.xRo, big), (-1, 0)); seg((t.xLo, 0), (t.xRo, 0), (0, 1)); seg((t.xLo, big), (t.xRo, big), (0, -1))
    # the island: foot (slanted up to the right), right edge, right lobe top, pocket right wall, pocket floor, pocket left wall, sloped top (wall over the lobe)
    seg((t.xLi, t.yb1), (t.xRi, t.yb0), (t.yb0 - t.yb1, -(t.xRi - t.xLi)))        # foot: falls to the right; free side below, so a tip pushed up under it slides left to the left channel's mouth
    seg((t.xRi, t.yb0), (t.xRi, yP + t.dr), (1, 0))                                # right edge: free side right
    seg((t.xP1, yP), (t.xRi, yP + t.dr), (-t.dr, t.xRi - t.xP1))                   # right lobe top: free side up-left
    seg((t.xP1, t.sp), (t.xP1, yP), (-1, 0))                                       # pocket right wall: free side left
    seg((t.xP0, t.sp), (t.xP1, t.sp), (0, 1))                                      # pocket floor
    seg((t.xP0, t.sp), (t.xP0, yP), (1, 0))                                        # pocket left wall: free side right
    seg((t.xLi, top(t.xLi)), (t.xP0, yP), (t.gL/(t.xP0 - t.xLo), 1))             # sloped top over the left lobe: free side up
    seg((t.xLi, t.yb1), (t.xLi, top(t.xLi)), (-1, 0))                              # left lobe's left edge: free side left
    # gates: G1 over the left channel (the sloped top's continuation), crossable upward; G2 over the right channel's foot, crossable downward
    seg((t.xLo, top(t.xLo)), (t.xLi, top(t.xLi)), (t.gL/(t.xP0 - t.xLo), 1), "gate")
    seg((t.xRi, t.yb0), (t.xRo, t.yb0 + (t.yb0 - t.yb1)*(t.xRo - t.xRi)/(t.xRi - t.xLi)), (t.yb0 - t.yb1, -(t.xRi - t.xLi)), "gate")   # G2: the foot's line over the right channel; crossed downward only
    # ceiling: from above the pocket's left wall rising right to the top
    seg((t.xP0, yP + t.gap), (t.xRo, yP + t.gap + t.m*(t.xRo - t.xP0)), (t.m, -1))   # free side below
    return S


def _cross(p, q, a, b):
    """Parameter along p->q where it crosses a->b, or None."""
    r, s = q - p, b - a; den = r[0]*s[1] - r[1]*s[0]
    if abs(den) < 1e-12:
        return None
    w = a - p; t = (w[0]*s[1] - w[1]*s[0])/den; v = (w[0]*r[1] - w[1]*r[0])/den
    return t if (-1e-9 <= t <= 1 + 1e-9 and -1e-9 <= v <= 1 + 1e-9) else None


class Follower:
    """The tip: moves to a target s (up = pushed, down = pulled by the return spring) and slides along slopes."""
    def __init__(self, track=Track(), x0=-2.1, wobble=0.):
        self.t = track; self.S = build(track); self.p = np.array([x0, 0.]); self.wobble = wobble; self.x0 = x0

    def reset(self, latched):
        t = self.t; self.p = np.array([(t.xP0 + t.xP1)/2, t.sp]) if latched else np.array([self.x0, 0.])

    def _blocked(self, p, q, skip=None):
        d = q - p
        for k, (a, b, n, kind) in enumerate(self.S):
            if k == skip:
                continue
            c = _cross(p, q, a, b)
            if c is not None and d @ n < -1e-12:                              # a gate is a wall with a free side: it only stops what comes from that side
                return k
        return None

    def move_to(self, y_target, step=0.02):
        p = self.p
        while abs(y_target - p[1]) > 1e-9:
            dy = float(np.clip(y_target - p[1], -step, step)); q = p + [0., dy]
            k = self._blocked(p, q)
            if k is None:
                p = q; continue
            a, b, n, kind = self.S[k]; tv = (b - a)/np.hypot(*(b - a))
            if tv[1]*dy < 0:
                tv = -tv
            if abs(tv[1]) < 1e-3:
                break                                                        # a vertical wall or a flat floor: the tip is held
            q = p + tv*(abs(dy)/abs(tv[1])) + n*1e-6
            if self._blocked(p, q, skip=k) is not None:
                break                                                        # a corner
            p = q
        self.p = p
        return p[1]


def press(f, r_peak, r_end=0.):
    """One press and release: the plunger goes to r_peak and back to r_end (the tip follows the target; it may be held by the track). Returns the tip's s at the end."""
    top = s_of_r(r_peak)
    f.move_to(top)
    f.move_to(s_of_r(r_end))
    return float(f.p[1])


def state(f):
    t = f.t
    return "L" if abs(f.p[1] - t.sp) < 0.3 and t.xP0 - 0.01 <= f.p[0] <= t.xP1 + 0.01 else ("E" if f.p[1] < 0.3 else "?")


def cycle(t=Track(), r_full=B_STROKE, cycles=6, x0=-2.1):
    """Alternating full presses: returns the list of states after each (expect L, E, L, E, ...)."""
    f = Follower(t, x0); out = []
    for _ in range(cycles):
        press(f, r_full); out.append((state(f), round(float(f.p[0]), 2), round(float(f.p[1]), 2)))
    return out


if __name__ == "__main__":
    print(cycle())


def _after(t, start_state_presses, r_peak, x_noise=0., rng=None):
    """Run `start_state_presses` full presses (to reach E: 0, L: 1), then a press to r_peak; return the final state letter."""
    f = Follower(t, -2.1)
    for _ in range(start_state_presses):
        press(f, B_STROKE)
    if x_noise and rng is not None:
        f.p[0] = float(np.clip(f.p[0] + rng.uniform(-x_noise, x_noise), t.xLo + 1e-3, t.xRo - 1e-3))
    press(f, r_peak)
    return state(f)


def thresholds(t=Track(), x_noise=0., trials=1, seed=0):
    """Smallest press (plunger stroke r, mm) that toggles from E and from L, scanning 0.01 mm; also whether a smaller press ever leaves E/L wrongly."""
    rng = np.random.default_rng(seed); out = {}
    for name, k, want in (("E", 0, "L"), ("L", 1, "E")):
        stay = "E" if k == 0 else "L"; lo = None; bad = False
        for r in np.arange(0.0, B_STROKE + .01, 0.01):
            res = {_after(t, k, r, x_noise, rng) for _ in range(trials)}
            if res == {want}:
                lo = lo if lo is not None else float(r)
            elif lo is not None:
                bad = True                                       # toggled at a smaller press but not at this one
            elif res - {stay}:
                bad = True                                       # ended somewhere that is neither state
        out[name] = {"r_min": lo, "non_monotone_or_stray": bad}
    return out


def printed(t=Track(), r_f=0.2, groove_play=0.2):
    """Printed widths (mm) from the centre-space layout: obstacles shrink by the follower radius on each side, grooves grow by it plus play."""
    shrink = 2*r_f; grow = 2*r_f + groove_play
    return {"left_channel": t.xLi - t.xLo + grow, "left_lobe": t.xP0 - t.xLi - shrink, "pocket": t.xP1 - t.xP0 + grow, "right_lobe": t.xRi - t.xP1 - shrink,
            "right_channel": t.xRo - t.xRi + grow, "pocket_depth": t.dp, "ceiling_gap": t.gap}


def robustness(t=Track(), trials=8, noise=0.25, seed=0, B=B_STROKE, L=L_REST):
    """Fraction of perturbed presses that behave: a full press (B - 0.05) toggles, a press well below the lowest threshold does not, a full press with a dip
    to the threshold - 0.5 and back toggles once. The tip starts up to `noise` mm off its channel's centre (only where the walls allow)."""
    rng = np.random.default_rng(seed); th = thresholds_coarse(t, B, L); lo = min(th.values()); ok = {"full": 0, "short": 0, "dip": 0}; n = 0
    for k, want, stay in ((0, "L", "E"), (1, "E", "L")):
        for _ in range(trials):
            n += 1
            for name, seq, exp in (("full", [B - .05], want), ("short", [L + 0.8*(lo - L) - .3], stay), ("dip", [B - .05, max(th.values()) - .5, B - .05], want)):
                f = Follower(t, -2.1)
                for _ in range(k):
                    press(f, B)
                q = f.p + [rng.uniform(-noise, noise), 0.]
                if f._blocked(f.p, q) is None:
                    f.p = q
                for r in seq:
                    f.move_to(s_of_r(r))
                f.move_to(0.)
                ok[name] += state(f) == exp
    return {k: v/n for k, v in ok.items()} | {"thresholds": th}


def thresholds_coarse(t, B=B_STROKE, L=L_REST, step=0.02):
    out = {}
    for name, k, want in (("E", 0, "L"), ("L", 1, "E")):
        out[name] = None
        for r in np.arange(L - .1, B + .01, step):
            f = Follower(t, -2.1)
            for _ in range(k):
                press(f, B)
            press(f, float(r))
            if state(f) == want:
                out[name] = round(float(r), 2); break
    return out


def clearances(t=Track()):
    """Centre-space gaps (mm) a tip must pass through: over the right lobe's ridge (ceiling minus lobe top, smallest over the lobe), under the ceiling at the
    pocket's left wall, and between the foot's high end and the left lobe's corner. The printed gap is this plus twice the tip radius."""
    yP = t.sp + t.dp; xs = np.linspace(t.xP1, t.xRi, 60)
    lobe = yP + t.dr*(xs - t.xP1)/(t.xRi - t.xP1); ceil = yP + t.gap + t.m*(xs - t.xP0)
    return {"over_ridge": float((ceil - lobe).min()), "pocket_gap": t.gap, "ceiling_to_wall": float(t.sp + t.dp + t.gap + t.m*(t.xRo - t.xP0) - lobe[-1])}
