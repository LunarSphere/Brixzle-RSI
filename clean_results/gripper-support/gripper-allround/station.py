"""The pickup station for the weight-locked tongs (#249): it centres a drone that lands up to 30 mm off,
and two weighted see-saws close the arms under the brick's wings. No motors, springs or magnets.
Brick frame, mm.

Eight ribs stand outside the guards. Their slopes centre the drone, and a ledge on each carries the guard's
strut, so its feet and the gripper hang free. Near the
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

MOTOR_XY = 35.4                         # the ribs stand opposite the motors, where the guards' struts meet their rings
RING_XY, RING_Z = 69.8, (7.9, 15.5)     # the guards' rings: reach in x and y, and height (drone frame, cf21B_guards.stl)
STRUT = ((56.0, 1.5), (64.0, 4.8), (68.0, 10.6))     # a strut's middle line: distance from the centre, height (the mesh's underside, +1 mm)
LEDGE = (65.0, 4.7)                     # the ledge's inner edge and height, as the drone sees them


@dataclass(frozen=True)
class StationParams:
    down: float = -6.0      # gripper height when the drone stands on the station
    capture: float = 30.0   # how far off the drone may arrive
    gap: float = 0.6        # between the guards' rings and the straight part of the walls
    slope: float = 65.0     # funnel walls, from horizontal (steep enough to slide at friction 0.5)
    rib_t: float = 8.0      # thickness of the funnel's flat ribs
    nest_y: float = 11.0    # the nest carries the body only: the fingers need the room under the wings
    nest_gap: float = 5.0   # ...and only its flanks: without slots for the leaning teeth the brick lifts straight out
    lever_top: float = 70.5     # height of the see-saw's free end at rest
    lever_x: tuple = (59.5, 105.0, 144.5)    # its free end, its pivot and the middle of its nuts
    lever_nuts: int = 2         # M4 nuts, one to a hole
    lever_y: float = 11.5       # its middle, and its width: an open arm's stub is at y = 10, a closed one's at 14.5
    lever_w: float = 13.0

def drone_at(p, s):
    """Drone origin (brick frame) when it stands on the station."""
    return np.array([D.offset_x(p), 0., p.zp + s.down - p.pin_z])


def nest(s):
    """Convex pieces of the base under one brick, cut to nest_gap <= |y| <= nest_y, on a slab."""
    pieces, z0 = B.base(D.FAMILY, D.BRICK, 2); out = []; U = D.BRICK.U
    for q in pieces:
        for k in (1, -1):
            eq = np.vstack([ConvexHull(q).equations, [0, k, 0, -s.nest_y], [0, -k, 0, s.nest_gap]])
            A = np.hstack([eq[:, :3], np.linalg.norm(eq[:, :3], axis=1)[:, None]])
            r = linprog([0, 0, 0, -1], A_ub=A, b_ub=-eq[:, 3], bounds=[(None, None)]*3 + [(0, None)])
            if r.status == 0 and r.x[3] > 1e-2:
                out.append(HalfspaceIntersection(eq, r.x[:3]).intersections - [U, 0, 0])
    out.append(np.array([(x, y, z) for x in (-U, U) for y in (-s.nest_y, s.nest_y) for z in (z0, z0 + 5)]))
    return out, z0


def rib_pieces(p, s, floor):
    """Convex pieces of one funnel rib's profile: (distance from the drone's centre, z)."""
    o = drone_at(p, s); r = RING_XY + s.gap; z1 = o[2] + RING_Z[0] + 30      # centred 30 mm above landing, before an arm is level with a post
    e = s.capture + 2; z2 = z1 + e*math.tan(math.radians(s.slope))
    zl = o[2] + LEDGE[1]
    return [Polygon([(r, floor), (r + 14, floor), (r + 14, z1 - 20), (r + 6, z1), (r, z1)]),
            Polygon([(LEDGE[0], zl), (r, zl), (r, zl - 9), (LEDGE[0], zl - 2.5)]),
            Polygon([(r, z1), (r + 6, z1 - 4), (r + e + 4, z2), (r + e, z2)])]


def walls(p, s, floor):
    """The funnel's eight ribs as convex pieces: two a side, upright where the rings end up and sloped above."""
    o = drone_at(p, s); out = []
    for poly in rib_pieces(p, s, floor):
        uv = np.array(poly.exterior.coords[:-1])
        for side in (1, -1):
            for mid in (MOTOR_XY, -MOTOR_XY):
                lo = (mid - s.rib_t/2, mid + s.rib_t/2)
                a = [(side*u, t, v) for u, v in uv for t in lo]; b = [(t, side*u, v) for u, v in uv for t in lo]
                out += [np.array(a) + [o[0], 0, 0], np.array(b) + [o[0], 0, 0]]
    return out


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


def snap_moment(p, s, x=None):
    """Net closing moment on a pair of arms under its see-saw, g mm (predicted, no friction). x: where the stub
    touches it (brick frame); the push grows towards the pivot."""
    f, v, _ = s.lever_x; x = f + 2 if x is None else x
    return lever(s)["push_g"]*(v - f - 2)/(v - x)*p.push_y - D.balance(p)["opening_g_mm"]


def landing_resistance(p, s, mu):
    """Most the station can push up on a landing drone, g (predicted): both see-saws, and four fingers forced past
    the wings' edges along their 45 deg faces, with the stubs where the push is largest."""
    f, v, _ = s.lever_x; x = p.stub_x + 1; push = lever(s)["push_g"]*(v - f - 2)/(v - x)
    side = snap_moment(p, s, x)/(p.zp - D.WING_EDGE[1])         # the fingers' sideways force on the wing's edge
    return 2*push + 2*side*(1 + mu)/(1 - mu)


def pieces(p, s):
    """{part: convex vertex sets}: the fixed parts of the station, for the sim."""
    n, z0 = nest(s)
    return {"nest": n, "walls": walls(p, s, z0)}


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
    n, z0 = nest(s); out = {}
    body = cq.Workplane(obj=_hull(n[0]))
    for q in n[1:]:
        body = body.union(cq.Workplane(obj=_hull(q)))
    out["nest"] = (body.val(), 1)
    rib = unary_union(rib_pieces(p, s, z0)).buffer(0)
    out["rib"] = (D._extrude(rib, s.rib_t), 8)
    out["see-saw"] = (D._extrude(lever_profile(s), s.lever_w), 2)
    f, v, w = s.lever_x; zc = s.lever_top - 1.5; y = s.lever_y; hw = s.lever_w/2 + .4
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
        for mid in (MOTOR_XY, -MOTOR_XY):
            a, b = sorted((k*r, k*(r + 14)))
            out += [("rib", box(o[0] + a, mid - t, o[0] + b, mid + t)), ("rib", box(o[0] + mid - t, a, o[0] + mid + t, b))]
    v, y = s.lever_x[1], s.lever_y + s.lever_w/2 + 8.4
    return out + [("see-saw-stand", box(v - 10, -y, v + 18, y))]


def base_plate(p, s, floor=2.0, pocket=2.0, play=.2):
    """The printed base: a frame with a shallow pocket for every part (glue them in). The pockets' floors are at the
    parts' own feet, so the station's heights stay as designed."""
    z0 = nest(s)[1]; foot = [q for _, q in footprints(p, s)]
    x0, y0, x1, y1 = unary_union(foot).bounds
    frame = box(x0, y0, x1, y1).buffer(3).difference(box(x0, y0, x1, y1).buffer(-14))
    plan = unary_union([frame, box(x0, -14, x1, 14), *(q.buffer(5) for q in foot)]).buffer(2).buffer(-2)
    out = cq.Workplane(obj=D._extrude(Polygon(plan.exterior, [h for h in plan.interiors if Polygon(h).area > 200]), floor + pocket))
    out = out.translate((0, 0, z0 - floor + (floor + pocket)/2))
    for q in foot:
        a, b, c, d = q.buffer(play, join_style=2).bounds; out = out.cut(_box(a, b, z0, c, d, z0 + pocket + 1))
    return out.val()


def export(p, s, out):
    from pathlib import Path
    out = Path(out); out.mkdir(parents=True, exist_ok=True)
    for name, (solid, k) in {**printed_parts(p, s), "base-plate": (base_plate(p, s), 1)}.items():
        for ext in ("stl", "step"):
            cq.exporters.export(cq.Workplane(obj=solid), str(out/f"{name}-x{k}.{ext}"), **({"tolerance": .05} if ext == "stl" else {}))
