"""Kinematics of a tail pad that closes gripper 1's arms when the drone sinks onto a seated brick (#249).

Predicted, quasi-static 2D (the brick's section at its peak x = -8, no friction, rigid). Frames, mm: brick frame, y across, z up.
sink s: how far the gripper is below its carrying height (pin at z = zp - s). Arm angle theta: 0 closed, 30 open.
s_c(theta): the sink at which the pad first touches the brick at that angle. The arm closes while s > s_c(theta): so the closing
path is s_c(30) -> s_c(0), the fingers must be below the wing rim (28, 61.25) before they cross y = 28, and release must sink less than s_c(0).
"""
from functools import lru_cache
import math
import sys
from pathlib import Path

import numpy as np
from shapely import affinity
from shapely.geometry import LineString, Polygon, box

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"gripper-allround"))
import design as D  # noqa: E402

P = D.Params(); WING = D.WING_EDGE


@lru_cache(maxsize=None)
def top_profile():
    """(y, z) top envelope of the brick at its peak, from the STL."""
    sec = D.brick_body().mesh.section(plane_origin=[D.PEAKS[0], 0, 0], plane_normal=[1, 0, 0])
    pts = sec.vertices[:, 1:]; ys = np.round(pts[:, 0], 1); best = {}
    for y, z in zip(ys, pts[:, 1]):
        best[y] = max(best.get(y, -1e9), z)
    ks = sorted(best)
    return np.array(ks), np.array([best[k] for k in ks])


def top(y):
    ys, zs = top_profile(); return np.interp(np.abs(y), ys[ys >= 0], zs[ys >= 0], right=-1e3)    # nothing outside the wings


def pad_points(y, depth, width, ring=True):
    """Pad on the +y arm's tail (profile frame): a box under the tail plus, optionally, the nut ring."""
    pts = [(y - width/2, -1.6 - depth), (y + width/2, -1.6 - depth)]
    if ring:
        pts += [(-P.tail + 5.7*math.cos(a), 5.7*math.sin(a)) for a in np.radians(np.arange(0, 360, 20))]
    return np.array(pts)


def rotate(pts, deg):
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    return np.c_[pts[:, 0]*c - pts[:, 1]*s, pts[:, 0]*s + pts[:, 1]*c]


def s_c(pts, theta):
    """Sink at which the lowest-reaching point of the pad first meets the brick (the P arm's tail is at -y)."""
    q = rotate(pts, theta)
    return float(min(P.zp + z - top(-y) for y, z in q if abs(y) < 28))       # P: body y = +profile y; the tab hangs under the +y... mirrored: use |y|


def finger_clear(theta, s, margin=.5):
    """The finger's top edge must pass under the wing rim point while it crosses y = 28."""
    f = D.arm_pieces(P)[2]; f = affinity.rotate(f, theta, origin=(0, 0)); f = affinity.translate(f, 0, P.zp - s)
    x0, y0, x1, y1 = f.bounds
    if not x0 <= WING[0] <= x1:
        return True
    cut = f.intersection(LineString([(WING[0], -100), (WING[0], 200)]))
    return cut.is_empty or cut.bounds[3] < WING[1] - margin


def curve(pts, thetas=np.arange(0, 31, 2.5)):
    return [(float(t), s_c(pts, t)) for t in thetas]


if __name__ == "__main__":
    for y, d, w in ((-6, 8, 3), (-10, 14, 3), (-14, 14, 3), (-19.5, 0, 3)):
        c = curve(pad_points(y, d, w)); print(y, d, w, [(t, round(s, 1)) for t, s in c[::2]])
