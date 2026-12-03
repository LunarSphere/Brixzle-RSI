"""The pickup station for the weight-locked tongs (#249): it centres a drone that lands up to 30 mm off,
and two weighted see-saws close the arms under the brick's wings. No motors, springs or magnets.
Brick frame, mm.

The drone lands on its own four feet. Walls outside the guards' rings centre it on the way down. Near the
bottom each see-saw lifts the stub on one pair's tails, past the brick's end, which turns the fingers in:
they ride down the wing's edge and swing under it. The see-saw pushes with a force, not to a position, so
it follows the arm up again until the brick's weight has locked it.
"""
from dataclasses import dataclass
import math

import numpy as np
from scipy.optimize import linprog
from scipy.spatial import ConvexHull, HalfspaceIntersection
from shapely.geometry import Polygon, box

from brixzle.families import builders as B
import design as D

FOOT_XY, FOOT_Z = 35.4, -15.34          # the guards' feet (drone frame, cf21B_guards.stl)
RING_XY, RING_Z = 69.8, (7.9, 15.5)     # the guards' rings: reach in x and y, and height


@dataclass(frozen=True)
class StationParams:
    down: float = -6.0      # gripper height when the drone stands on the station
    capture: float = 30.0   # how far off the drone may arrive
    gap: float = 0.6        # between the guards' rings and the straight part of the walls
    slope: float = 65.0     # funnel walls, from horizontal (steep enough to slide at friction 0.5)
    wall: float = 3.0
    nest_y: float = 11.0    # the nest carries the body only: the fingers need the room under the wings
    lever_top: float = 76.5     # height of the see-saw's free end at rest
    lever_x: tuple = (59.5, 82.0, 104.0)    # its free end, its pivot and its weight
    lever_g: float = 4.0        # push on the stub at rest, in grams
    lever_w: float = 8.0

def drone_at(p, s):
    """Drone origin (brick frame) when it stands on the station."""
    return np.array([D.offset_x(p), 0., p.zp + s.down - p.pin_z])


def nest(s):
    """Convex pieces of the base under one brick, cut to |y| <= nest_y."""
    pieces, z0 = B.base(D.FAMILY, D.BRICK, 2); out = []
    for q in pieces:
        eq = ConvexHull(q).equations
        eq = np.vstack([eq, [0, 1, 0, -s.nest_y], [0, -1, 0, -s.nest_y]])
        c = q.mean(0); c[1] = np.clip(c[1], -s.nest_y + .5, s.nest_y - .5)
        A = np.hstack([eq[:, :3], np.linalg.norm(eq[:, :3], axis=1)[:, None]])
        r = linprog([0, 0, 0, -1], A_ub=A, b_ub=-eq[:, 3], bounds=[(None, None)]*3 + [(0, None)])
        if r.status == 0 and r.x[3] > 1e-3:
            out.append(HalfspaceIntersection(eq, r.x[:3]).intersections - [D.BRICK.U, 0, 0])
    return out, z0


def walls(p, s):
    """The funnel's walls as convex pieces: two a side, each straight where the rings end up and sloped above."""
    o = drone_at(p, s); r = RING_XY + s.gap; z0 = o[2] + RING_Z[0] - 2; z1 = o[2] + RING_Z[0] + 30      # centred 30 mm above landing, before an arm is level with a post
    z2 = z1 + s.capture*math.tan(math.radians(s.slope)); w = s.wall; e = s.capture + 2
    low = Polygon([(r, z0), (r + w, z0), (r + w, z1), (r, z1)])
    up = Polygon([(r, z1), (r + w, z1 - 1), (r + e + w, z2 + 1), (r + e, z2 + 3)])
    out = []
    for poly in (low, up):
        uv = np.array(poly.exterior.coords[:-1])
        for side in (1, -1):
            for mid in (FOOT_XY, -FOOT_XY):
                lo = (mid - 12, mid + 12)
                a = [(side*u, t, v) for u, v in uv for t in lo]; b = [(t, side*u, v) for u, v in uv for t in lo]
                out += [np.array(a) + [o[0], 0, 0], np.array(b) + [o[0], 0, 0]]
    return out


def posts(p, s, floor):
    """Four posts under the drone's feet, kept clear of the wings and of the arms."""
    o = drone_at(p, s); top = o[2] + FOOT_Z
    return [(o[0] + i*FOOT_XY - (3 if i > 0 else 5), j, o[0] + i*FOOT_XY + (1.5 if i > 0 else 5), floor, top) for i in (1, -1) for j in (1, -1)]


def lever(s):
    """One see-saw: {weight to add at its far end (g), its own mass (g)}, for a push of lever_g at the stub."""
    f, v, w = s.lever_x; own = (w - f)*s.lever_w*3*D.PLA
    return {"weight_g": (s.lever_g*(v - f - 2) + own*(v - (f + w)/2))/(w - v), "own_g": own}


def snap_moment(p, s):
    """Net closing moment on a pair of arms under the see-saw, g mm (predicted, no friction)."""
    return s.lever_g*p.push_y - D.balance(p)["opening_g_mm"]


def pieces(p, s):
    """{part: convex vertex sets}: the fixed parts of the station, for the sim."""
    n, z0 = nest(s)
    post = [np.array([(x, y, z) for x in (x0, x1) for y in (j*31.5, j*42) for z in (za, zb)]) for x0, j, x1, za, zb in posts(p, s, z0)]
    return {"nest": n, "posts": post, "walls": walls(p, s)}
