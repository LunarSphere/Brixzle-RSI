"""Gripper 2, alternative to the latch: a push-toggle with no memory element (#249). Predicted, quasi-static 2D; nothing here is a sim result.

Idea: the arms' own over-centre spring (g2_energy) is the memory. Two prongs on a yoke at world y = -R and +R rise with the plunger. Each arm has a
closing lobe on its tail side (profile y = -R, z = zc) and an opening lobe on its finger side (y = +R, z = zo). In the open state the prong at -R
reaches the closing lobe (P) and the prong at +R does not reach the opening lobe, and the other way round when closed: the arm's angle selects
which lobe is pushed, so every press toggles. Needs: (1) state selection: the lobe that must NOT be pushed is at least `reach` above the prong's
reach in that state; (2) the push reaches past the spring's barrier on both strokes; (3) a prong gap in carry larger than the brick's hang.
"""
import math

import numpy as np

OPEN_DEG = 30.0


def lobes_z(R, zc, zo, q_deg):
    """Heights of the closing lobe (y = -R, z = zc) and opening lobe (y = +R, z = zo) after the arm has turned q (deg), arm frame, mm."""
    q = math.radians(q_deg)
    return -R*math.sin(q) + zc*math.cos(q), R*math.sin(q) + zo*math.cos(q)


def design(R, stroke_work, barrier_deg=5.9, margin_deg=2.0, reach=None):
    """For a lobe radius R (mm) and the plunger travel left for pushing after the carry clearance is used up (mm): choose zo, zc so the lobes
    meet the prongs at the same height when selected, and report the selection margin and the angles reached."""
    reach = stroke_work if reach is None else reach
    zo = -2.0                                                  # opening lobe height when closed = the height where a prong meets a lobe
    zc = (zo + R*math.sin(math.radians(OPEN_DEG)))/math.cos(math.radians(OPEN_DEG))       # closing lobe meets the same height when open
    c0, o0 = lobes_z(R, zc, zo, 0.); c30, o30 = lobes_z(R, zc, zo, OPEN_DEG)
    sel_closed, sel_open = c0 - zo, o30 - zo                   # how far the lobe that must not be pushed lies above the engaged one
    dz_dq_open = -R*math.cos(math.radians(OPEN_DEG)) - zc*math.sin(math.radians(OPEN_DEG))     # z of the closing lobe per rad at q = 30 (negative)
    close_to = OPEN_DEG - math.degrees(stroke_work/abs(dz_dq_open))                             # arm angle after pushing the closing lobe up by stroke_work
    open_to = math.degrees(stroke_work/R)
    return {"R": R, "zc": round(zc, 2), "zo": zo, "select_closed_mm": round(sel_closed, 2), "select_open_mm": round(sel_open, 2),
            "closes_to_deg": round(close_to, 1), "opens_to_deg": round(open_to, 1),
            "selection_ok": min(sel_closed, sel_open) >= reach + .3, "closing_crosses_barrier": close_to <= barrier_deg - margin_deg, "opening_crosses_barrier": open_to >= barrier_deg + margin_deg}


if __name__ == "__main__":
    for S in (1.3, 2.0, 2.7):
        for R in (3.8, 5., 6., 8.):
            print(S, design(R, S))


# --- why it cannot work -------------------------------------------------------------------------

def bounds(R, zc, zo, zA0, zB0, r):
    """Quasi-static limits on the arm angle (deg) when prong A (under the closing lobe) and prong B (under the opening lobe) stand at retraction r:
    the closing lobe may not sink below A (q <= qA), the opening lobe may not sink below B (q >= qB). If qB > qA the arm is squeezed between the prongs."""
    qs = np.linspace(0., OPEN_DEG, 601); c, o = zip(*(lobes_z(R, zc, zo, q) for q in qs)); c, o = np.array(c), np.array(o)
    okA = qs[c >= zA0 + r - 1e-9]; okB = qs[o >= zB0 + r - 1e-9]
    return (float(okA.max()) if len(okA) else -1.), (float(okB.min()) if len(okB) else OPEN_DEG + 1.)


def scan(B=2.3, barrier_deg=5.9, margin_deg=2.0, n=4000, seed=0):
    """Random lobe positions, prong heights and engagement points. A press must (1) push an OPEN arm below the barrier (q_end <= barrier - margin)
    and (2) push a CLOSED arm above it (q >= barrier + margin). Returns how many draws satisfied (1), (2) and both, and how many of the 'both' draws
    left the arm squeezed between the prongs (qB > qA) at the end of the stroke."""
    rng = np.random.default_rng(seed); one = two = both = jam = 0
    for _ in range(n):
        R, zc, zo = rng.uniform(3, 9), rng.uniform(-4, 4), rng.uniform(-4, 4); re_a, re_b = rng.uniform(0, B), rng.uniform(0, B)
        c30, _ = lobes_z(R, zc, zo, OPEN_DEG); _, o0 = lobes_z(R, zc, zo, 0.)
        zA0, zB0 = c30 - re_a, o0 - re_b                          # A meets the closing lobe of an open arm at r = re_a; B meets the opening lobe of a closed arm at r = re_b
        qA, qB = bounds(R, zc, zo, zA0, zB0, B)
        ok1, ok2 = qA <= barrier_deg - margin_deg, qB >= barrier_deg + margin_deg
        one += ok1; two += ok2
        if ok1 and ok2:
            both += 1; jam += qB > qA
    return {"draws": n, "closes_open_arm": one, "opens_closed_arm": two, "both": both, "squeezed_when_both": jam}
