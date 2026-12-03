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

import cadquery as cq
import numpy as np
from scipy.optimize import linprog
from scipy.spatial import ConvexHull, HalfspaceIntersection
from shapely.geometry import Point, Polygon, box
from shapely.ops import unary_union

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
    rib_t: float = 8.0      # thickness of the funnel's flat ribs
    nest_y: float = 11.0    # the nest carries the body only: the fingers need the room under the wings
    lever_top: float = 70.5     # height of the see-saw's free end at rest
    lever_x: tuple = (59.5, 82.0, 102.5)    # its free end, its pivot and the middle of its nuts
    lever_nuts: int = 4         # M4 nuts, two to a hole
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


def rib_pieces(p, s, floor):
    """Convex pieces of one funnel rib's profile: (distance from the drone's centre, z)."""
    o = drone_at(p, s); r = RING_XY + s.gap; z1 = o[2] + RING_Z[0] + 30      # centred 30 mm above landing, before an arm is level with a post
    e = s.capture + 2; z2 = z1 + e*math.tan(math.radians(s.slope))
    return [Polygon([(r, floor), (r + 14, floor), (r + 14, z1 - 20), (r + 6, z1), (r, z1)]),
            Polygon([(r, z1), (r + 6, z1 - 4), (r + e + 4, z2), (r + e, z2)])]


def walls(p, s, floor):
    """The funnel's eight ribs as convex pieces: two a side, upright where the rings end up and sloped above."""
    o = drone_at(p, s); out = []
    for poly in rib_pieces(p, s, floor):
        uv = np.array(poly.exterior.coords[:-1])
        for side in (1, -1):
            for mid in (FOOT_XY, -FOOT_XY):
                lo = (mid - s.rib_t/2, mid + s.rib_t/2)
                a = [(side*u, t, v) for u, v in uv for t in lo]; b = [(t, side*u, v) for u, v in uv for t in lo]
                out += [np.array(a) + [o[0], 0, 0], np.array(b) + [o[0], 0, 0]]
    return out


def posts(p, s, floor):
    """Four posts under the drone's feet, kept clear of the wings and of the arms."""
    o = drone_at(p, s); top = o[2] + FOOT_Z
    return [(o[0] + i*FOOT_XY - (3 if i > 0 else 5), j, o[0] + i*FOOT_XY + (1.5 if i > 0 else 5), floor, top) for i in (1, -1) for j in (1, -1)]


def lever_profile(s):
    """XZ profile of a see-saw about its pivot: printed on its side. Its top is flat, its nuts sit at the far end."""
    f, v, w = s.lever_x
    out = unary_union([box(f - v, -1.5, w - v + 8, 1.5), Point(0, 0).buffer(3.0), box(w - v - 9.5, -5.6, w - v + 9.5, 5.6)])
    for dx in (-4.6, 4.6):
        out = out.difference(Polygon([(w - v + dx + 7.1/math.sqrt(3)*math.sin(a), 7.1/math.sqrt(3)*math.cos(a)) for a in np.radians(np.arange(0, 360, 60))]))
    return out.difference(Point(0, 0).buffer(1.15))


def lever(s):
    """One see-saw from its CAD: mass (g), centre of mass from the pivot (mm), inertia about it (g mm^2), push on the stub (g)."""
    f, v, w = s.lever_x; prof = lever_profile(s); m = prof.area*s.lever_w*D.PLA; c = prof.centroid.x; n = s.lever_nuts*D.NUT_G
    M = m + n; C = (m*c + n*(w - v))/M
    x0, _, x1, _ = prof.bounds; J = m*((x1 - x0)**2/12 + (c - C)**2) + n*((w - v - C)**2 + 25)
    return {"mass_g": M, "com_mm": C, "J_g_mm2": J, "push_g": M*C/(v - f - 2)}


def snap_moment(p, s):
    """Net closing moment on a pair of arms under the see-saw, g mm (predicted, no friction)."""
    return lever(s)["push_g"]*p.push_y - D.balance(p)["opening_g_mm"]


def pieces(p, s):
    """{part: convex vertex sets}: the fixed parts of the station, for the sim."""
    n, z0 = nest(s)
    post = [np.array([(x, y, z) for x in (x0, x1) for y in (j*31.5, j*46) for z in (za, zb)]) for x0, j, x1, za, zb in posts(p, s, z0)]
    return {"nest": n, "posts": post, "walls": walls(p, s, z0)}


# --- solids -------------------------------------------------------------------------------------

def _box(x0, y0, z0, x1, y1, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def _hull(q):
    """A convex vertex set as a solid (merges coplanar triangles)."""
    h = ConvexHull(np.unique(np.round(q, 4), axis=0)); p = h.points
    faces = [cq.Face.makeFromWires(cq.Wire.makePolygon([cq.Vector(*p[i]) for i in t], close=True)) for t in h.simplices]
    return cq.Solid.makeSolid(cq.Shell.makeShell(faces))


def printed_parts(p, s):
    """{name: (solid in place, how many, (x, y) corners on the board)}. All stand on a flat board at z = the nest's bottom."""
    n, z0 = nest(s); o = drone_at(p, s); out = {}
    body = cq.Workplane(obj=_hull(n[0]))
    for q in n[1:]:
        body = body.union(cq.Workplane(obj=_hull(q)))
    out["nest"] = (body.val(), 1)
    rib = unary_union(rib_pieces(p, s, z0)).buffer(0)
    out["rib"] = (D._extrude(rib, s.rib_t), 8)
    for name, i in (("post-rear", 1), ("post-front", -1)):
        x0, _, x1, za, zb = next(q for q in posts(p, s, z0) if q[1] == 1 and (q[0] > 0) == (i > 0))
        out[name] = (_box(x0, 31.5, za, x1, 46, zb).union(_box((x0 + x1)/2 - 8 if i < 0 else x0 - 10, 31.5, za, (x0 + x1)/2 + 8 if i < 0 else x1, 56, za + 4)).val(), 2)
    out["see-saw"] = (D._extrude(lever_profile(s), s.lever_w), 2)
    f, v, w = s.lever_x; zc = s.lever_top - 1.5; y = p.push_y; hw = s.lever_w/2 + .4
    st = _box(v - 4, -y - hw - 2.4, z0, v + 10, y + hw + 2.4, zc - 5).union(_box(v - 10, -y - hw - 8, z0, v + 18, y + hw + 8, z0 + 4))
    st = st.union(_box(v + 6, -y - hw, zc - 5.1, v + 10, y + hw, zc - 1.5))                          # the see-saws rest on this ledge
    for c in (-y, y):
        for k in (-1, 1):
            a, b = sorted((c + k*hw, c + k*(hw + 2.4))); st = st.union(_box(v - 4, a, zc - 5.1, v + 4, b, zc + 4))
    st = st.cut(cq.Workplane("XZ", origin=(v, 60, zc)).circle(1.05).extrude(120))
    out["see-saw-stand"] = (st.val(), 1)
    return out


def footprints(p, s):
    """[(name, shapely polygon)] on the board (brick frame x, y): where each part stands."""
    z0 = nest(s)[1]; o = drone_at(p, s); r = RING_XY + s.gap; t = s.rib_t/2; out = [("nest", box(-D.BRICK.U, -s.nest_y, D.BRICK.U, s.nest_y))]
    for k in (1, -1):
        for mid in (FOOT_XY, -FOOT_XY):
            a, b = sorted((k*r, k*(r + 14)))
            out += [("rib", box(o[0] + a, mid - t, o[0] + b, mid + t)), ("rib", box(o[0] + mid - t, a, o[0] + mid + t, b))]
    for x0, j, x1, _, _ in posts(p, s, z0):
        a, b = sorted((j*31.5, j*56)); i = x0 > 0
        out.append(("post-rear" if i else "post-front", box(x0 - 10 if i else (x0 + x1)/2 - 8, a, x1 if i else (x0 + x1)/2 + 8, b)))
    v, y = s.lever_x[1], p.push_y + s.lever_w/2 + 8.4
    return out + [("see-saw-stand", box(v - 10, -y, v + 18, y))]


def export(p, s, out):
    from pathlib import Path
    out = Path(out); out.mkdir(parents=True, exist_ok=True)
    for name, (solid, k) in printed_parts(p, s).items():
        for ext in ("stl", "step"):
            cq.exporters.export(cq.Workplane(obj=solid), str(out/f"{name}-x{k}.{ext}"), **({"tolerance": .05} if ext == "stl" else {}))
