"""Weight-locked tongs for the 22-allround brick (#249): geometry, mass and checks.

Frames, in mm. "Brick frame": the brick's own, y across it, keels at z = 0. "Pin frame": origin on the
pin, which lies along x at brick height ``zp``. "Drone frame": origin at the centre of the motor plane.

Four flat arms hang on one pin, two to a side, tied in pairs by a rod. Each finger sits under a wing at
one of the brick's two peaks, where the wing's underside is an inverted V, so it centres itself in x.
The brick's weight turns a finger inward (it locks); without the weight the nut in the tail swings the
arm open. Every printed part is a flat profile. Masses are estimates for solid PLA until weighed.
"""
from dataclasses import dataclass
from functools import lru_cache
import math
from pathlib import Path

import cadquery as cq
import numpy as np
from scipy.spatial import cKDTree
from shapely import affinity
from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import polygonize, unary_union
import trimesh

from brixzle.families import builders as B
from brixzle.families.fable_allround.family import FAMILY

BRICK = FAMILY.defaults
PLA = B.PLA_DENSITY            # g/mm^3
CARBON = 1.55e-3               # g/mm^3, pultruded rod (aerial-assembly gripper.py @ fc4f724)
NUT_G, NUT_AF, NUT_T = 0.73, 7.0, 3.2   # M4 DIN 934 steel (Fabory 01100040001)
SIDE_GAP = 0.4                 # mm between neighbouring arms on the pin
SCREWS_G = 0.2                 # two M2 nylon screws with nuts (a guess)
PEAKS = (-8.0, 50.0)           # x of the brick's two peaks
WING_EDGE = (28.0, 61.25)      # the wing tip's lower edge at a peak (y, z), probed on the STL
HOLES_Y = 15.0                 # the Crazyflie's two 2.1 mm holes at (0, +-15) (datasheet drawing, frame mesh)
REF = Path(__file__).parent / "ref"


@dataclass(frozen=True)
class Params:
    zp: float = 76.0           # pin height in the brick frame: sets how hard the weight locks
    pin_z: float = -24.0       # pin height in the drone frame
    open_deg: float = 30.0     # arm angle at the open stop
    finger_in: float = 24.0    # y of the finger's inner tip (the wing tip is at 28)
    finger_t: float = 2.4      # finger thickness, vertical
    arm_t: float = 2.6         # thickness of the flat arms and hubs
    nuts: int = 1              # M4 nuts in each arm's tail
    tail: float = 19.5         # tail length, pin to nut
    push_y: float = 14.5       # the stub on the tail that the station's see-saw lifts (pin frame, inboard)
    push_z: float = -5.0       # below the other pair's beams, which rise as it falls
    stub_x: float = 68.5       # how far the stubs reach (brick frame): past the brick's end at 57.85
    tie_y: float = 8.0         # the rod tying a pair of arms (pin frame)
    tie_z: float = 3.5
    rod_d: float = 2.0

    def __post_init__(self):
        if not all(math.isfinite(v) for v in self.__dict__.values()):
            raise ValueError("parameters must be finite")
        if not 5 <= self.open_deg <= 45:
            raise ValueError("open_deg must lie in 5 to 45")
        if self.arm_t < 1.2 or self.finger_t < 1.8:
            raise ValueError("walls must be at least 1.2 mm (R13)")
        if self.nuts < 1 or not 20 <= self.finger_in <= 26:
            raise ValueError("need a nut in each tail, and a finger at least 2 mm under the wing")


def _r(y, z, deg):
    a = math.radians(deg); return y*math.cos(a) - z*math.sin(a), y*math.sin(a) + z*math.cos(a)


def seat_drop(p):
    """How far a finger's top sits below the peak: the two fingers of a peak straddle it, and their outer
    edges touch the 45 deg faces."""
    return p.arm_t + SIDE_GAP/2


# --- flat profiles (pin frame) ------------------------------------------------------------------

def arm_pieces(p):
    """Convex pieces of a +y arm's YZ profile, closed, without holes: what the sim collides with."""
    top = lambda y: WING_EDGE[1] - seat_drop(p) - p.zp + (y - WING_EDGE[0])   # 45 deg: the finger lies along the wing
    i, t = p.finger_in, p.finger_t
    return [Polygon([(0, 1.6), (34.2, -3.4), (34.2, -5.5), (0, -1.6)]),                             # beam, tapered
            Polygon([(32.2, -4.0), (34.2, -4.0), (34.2, top(34.2) - t), (32.2, top(32.2) - t)]),    # leg
            Polygon([(i, top(i)), (34.2, top(34.2)), (34.2, top(34.2) - t), (i, top(i) - t)]),      # finger
            Polygon([(0, 1.6), (0, -1.6), (-p.tail, -1.6), (-p.tail, 1.6)]),                        # tail
            Point(-p.tail, 0).buffer(5.7, 16)]


def arm_profile(p):
    out = unary_union([*arm_pieces(p), Point(0, 0).buffer(3.2), Point(p.tie_y, p.tie_z).buffer(2.6), Point(-p.push_y, p.push_z).buffer(2.6), box(-p.push_y - 1.8, p.push_z, -p.push_y + 1.8, 0),
                       box(p.tie_y - 2.6, 0, p.tie_y + 2.6, p.tie_z)])
    nut = Polygon([((NUT_AF + .1)/math.sqrt(3)*math.cos(a) - p.tail, (NUT_AF + .1)/math.sqrt(3)*math.sin(a))
                   for a in np.radians(np.arange(0, 360, 60))])
    for hole in (Point(0, 0).buffer((p.rod_d + .25)/2), Point(p.tie_y, p.tie_z).buffer((p.rod_d + .1)/2),
                 Point(-p.push_y, p.push_z).buffer((p.rod_d + .1)/2), nut):
        out = out.difference(hole)
    return out


def hub_profile(p):
    """The plate that holds the pin. Its two arc slots let the tie rods turn exactly from closed to open."""
    r, a0 = math.hypot(p.tie_y, p.tie_z), math.degrees(math.atan2(p.tie_z, p.tie_y))
    arc = LineString([(r*math.cos(a), r*math.sin(a)) for a in np.radians(np.linspace(a0, a0 + p.open_deg, 25))])
    out = unary_union([Point(0, 0).buffer(4.2), box(-3.8, 0, 3.8, 14.5),
                       *(s.buffer(p.rod_d/2 + .15 + 1.7) for s in (arc, affinity.scale(arc, -1, 1, origin=(0, 0)))),
                       box(-9, 1.2, 9, 3.6)])
    out = Polygon(out.exterior)                                # no slivers between the bands
    for hole in (Point(0, 0).buffer((p.rod_d + .05)/2), arc.buffer(p.rod_d/2 + .15),
                 affinity.scale(arc, -1, 1, origin=(0, 0)).buffer(p.rod_d/2 + .15), box(-2.05, 9, 2.05, 20)):
        out = out.difference(hole)
    return out


def stations(p):
    """x (brick frame) of each flat part's centre: the +y arms outside, the -y arms inside, then the hubs."""
    g, t = SIDE_GAP, p.arm_t
    f, b = PEAKS
    return {"P": (f - t/2 - g/2, b + t/2 + g/2), "M": (f + t/2 + g/2, b - t/2 - g/2),
            "hub": (f + 2.5*t + g, b - 2.5*t - g)}


def spine_profile(p, xc):
    """XZ profile (x in the brick frame): a bar through both hubs and a tenon up through the mount plate."""
    x0, x1 = (s + k*(p.arm_t/2 + 1.6) for s, k in zip(stations(p)["hub"], (-1, 1)))
    up = -5.0 - p.pin_z                                        # underside of the mount plate, above the pin
    out = unary_union([box(x0, 8.0, x1, 13.5), box(xc - 5, 8.0, xc + 5, up), box(xc - 4, up - .1, xc + 4, up + 2.0)])
    for x in stations(p)["hub"]:
        out = out.difference(box(x - p.arm_t/2 - .05, 0, x + p.arm_t/2 + .05, 9.0))
    return out


# --- solids -------------------------------------------------------------------------------------

def _extrude(poly, t):
    """Extrude a shapely polygon (u, v) by t along w, centred."""
    f = lambda ring: cq.Wire.makePolygon([cq.Vector(*c, -t/2) for c in list(ring.coords)[:-1]], close=True)
    return cq.Solid.extrudeLinear(f(poly.exterior), [f(h) for h in poly.interiors], cq.Vector(0, 0, t))


def _plane(solid, kind):
    """(u, v, w) -> (x, y, z): 'yz' has u = y, v = z, w = x; 'xz' has u = x, v = z, w = -y."""
    m = {"yz": [[0, 0, 1, 0], [1, 0, 0, 0], [0, 1, 0, 0]], "xz": [[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0]]}[kind]
    return solid.transformGeometry(cq.Matrix(m))


def plate_solid(p):
    """The mount plate, printed feet up: two M2 screws go through the Crazyflie's own holes."""
    s = cq.Workplane("XY").box(12, 36, 2).translate((0, 0, -4))
    s = s.union(cq.Workplane("XY", origin=(0, 0, -3.1)).pushPoints([(0, HOLES_Y), (0, -HOLES_Y)]).circle(2.6).extrude(1.8))
    s = s.cut(cq.Workplane("XY", origin=(0, 0, -6)).pushPoints([(0, HOLES_Y), (0, -HOLES_Y)]).circle(1.1).extrude(8))
    return s.cut(cq.Workplane("XY").box(8.1, 4.1, 5).translate((0, 0, -4))).val()


def printed_parts(p):
    """{name: (solid as printed, how many)}."""
    return {"arm": (_extrude(arm_profile(p), p.arm_t), 4), "hub": (_extrude(hub_profile(p), p.arm_t), 2),
            "spine": (_extrude(spine_profile(p, offset_x(p)), 4.0), 1), "plate": (plate_solid(p), 1)}


def to_mesh(solid):
    return B._mesh(solid)


def rods(p):
    """[(name, length)] of the 2 mm carbon rods."""
    s = stations(p); span = lambda a: s[a][1] - s[a][0] + p.arm_t
    return [("pin", round(span("P") + 3, 1)), ("tie P", round(span("P"), 1)), ("tie M", round(span("M"), 1)),
            *((f"stub {a}", round(p.stub_x - s[a][1] + p.arm_t/2, 1)) for a in "PM")]


def assembly(p, deg=0.0):
    """{body: [(name, solid, density)]} in the drone frame: the fixed frame and the two pairs of arms."""
    xc, st = offset_x(p), stations(p)
    at = lambda s, x=0.: s.translate(cq.Vector(x - xc, 0, p.pin_z))
    rod = lambda n, y, z: at(cq.Solid.makeCylinder(p.rod_d/2, n, cq.Vector(sum(PEAKS)/2 - n/2, y, z), cq.Vector(1, 0, 0)))
    L = dict(rods(p))
    out = {"frame": [("pin", rod(L["pin"], 0, 0), CARBON), ("plate", plate_solid(p), PLA),
                     ("spine", at(_plane(_extrude(spine_profile(p, xc), 4.0), "xz")), PLA)]
           + [(f"hub{i}", at(_plane(_extrude(hub_profile(p), p.arm_t), "yz"), x), PLA) for i, x in enumerate(st["hub"])]}
    for side, s in (("P", 1), ("M", -1)):
        poly = affinity.rotate(arm_profile(p), deg, origin=(0, 0))
        poly = poly if s > 0 else affinity.scale(poly, -1, 1, origin=(0, 0))
        ty, tz = _r(p.tie_y, p.tie_z, deg); ny, nz = _r(-p.tail, 0, deg)
        out[side] = [(f"arm{i}", at(_plane(_extrude(poly, p.arm_t), "yz"), x), PLA) for i, x in enumerate(st[side])]
        py, pz = _r(-p.push_y, p.push_z, deg); n = L[f"stub {side}"]
        out[side] += [("tie", rod(L[f"tie {side}"], s*ty, tz), CARBON),
                      ("stub", at(cq.Solid.makeCylinder(p.rod_d/2, n, cq.Vector(p.stub_x - n, s*py, pz), cq.Vector(1, 0, 0))), CARBON)]
        for i, x in enumerate(st[side]):
            vol = math.pi*(3.5**2 - 1.65**2)*NUT_T*p.nuts
            nut = cq.Solid.makeCylinder(3.5, NUT_T*p.nuts, cq.Vector(x - NUT_T*p.nuts/2, s*ny, nz), cq.Vector(1, 0, 0))
            out[side] += [(f"nut{i}", at(nut.cut(cq.Solid.makeCylinder(1.65, 20, cq.Vector(x - 10, s*ny, nz), cq.Vector(1, 0, 0)))),
                           NUT_G*p.nuts/vol)]
    return out


@lru_cache(maxsize=None)
def body_props(p, deg=0.0):
    """{body: (mass g, com mm, inertia about the com g mm^2)} in the drone frame."""
    out = {}
    for body, parts in assembly(p, deg).items():
        rows = []
        for _, s, rho in parts:
            m = to_mesh(s); m.density = rho; rows.append((m.mass, m.center_mass, m.moment_inertia))
        M = sum(r[0] for r in rows); c = sum(r[0]*r[1] for r in rows)/M; I = np.zeros((3, 3))
        for a, q, J in rows:
            d = q - c; I += J + a*((d @ d)*np.eye(3) - np.outer(d, d))
        out[body] = (float(M), c, I)
    return out


@lru_cache(maxsize=None)
def brick_body():
    return B.sim_bodies(FAMILY, BRICK, FAMILY.parts[0])


@lru_cache(maxsize=None)
def offset_x(p):
    """Brick x that sits under the drone's centre, so that brick and gripper balance there."""
    k = PLA*p.arm_t; st = stations(p); hub = hub_profile(p).area*k; arm = arm_profile(p).area*k + NUT_G*p.nuts
    xc, plate = 5.0, plate_solid(p).Volume()*PLA + SCREWS_G
    for _ in range(30):
        sp = spine_profile(p, xc)
        rows = [(brick_body().mass_g, brick_body().com_mm[0]), (sp.area*4*PLA, sp.centroid.x), (plate, xc)]
        rows += [(hub, x) for x in st["hub"]] + [(arm, x) for a in "PM" for x in st[a]]
        rows += [(math.pi*p.rod_d**2/4*n*CARBON, p.stub_x - n/2 if k.startswith("stub") else sum(PEAKS)/2) for k, n in rods(p)]
        xc = sum(m*x for m, x in rows)/sum(m for m, _ in rows)
    return round(xc, 2)


# --- checks -------------------------------------------------------------------------------------

def mass_table(p):
    parts = {f"{n} x{k}" if k > 1 else n: k*s.Volume()*PLA for n, (s, k) in printed_parts(p).items()}
    parts["M4 nuts x%d" % (4*p.nuts)] = 4*p.nuts*NUT_G
    parts["carbon rods"] = sum(math.pi*p.rod_d**2/4*n*CARBON for _, n in rods(p))
    parts["M2 screws and nuts"] = SCREWS_G
    g = sum(parts.values())
    return {"parts": parts, "gripper": g, "brick": brick_body().mass_g, "total": g + brick_body().mass_g}


def balance(p):
    """Moments on one pair of arms about the pin, g mm, predicted, quasi-static 2D, without friction."""
    at = lambda deg: (lambda m, c: -m*c[1])(*body_props(p, deg)["P"][:2])
    y, z = WING_EDGE[0], WING_EDGE[1] - seat_drop(p) - p.zp                    # the wing's edge rests on the finger's 45 deg face
    return {"opening_g_mm": at(0.0), "opening_at_stop_g_mm": at(p.open_deg), "lock_g_mm": brick_body().mass_g/2*(y + z)}


@lru_cache(maxsize=None)
def wing_section():
    """The +y half of the brick's outline (brick frame YZ) at a peak."""
    m = brick_body().mesh
    seg = trimesh.intersections.mesh_plane(m, [1, 0, 0], [PEAKS[0] - .01, 0, 0])
    lines = [LineString(np.round(s[:, 1:], 4)) for s in seg if np.linalg.norm(s[0] - s[1]) > 1e-4]
    return max(polygonize(unary_union(lines)), key=lambda q: q.area).intersection(box(14, 0, 40, 100))


def arm_polygon(p, deg):
    """A +y arm's profile at an angle, in the brick frame while it carries the brick."""
    return affinity.translate(affinity.rotate(arm_profile(p), deg, origin=(0, 0)), 0, p.zp)


def min_wall(name, p):
    """Thinnest wall (mm) of a flat part: the widest strip that still fits everywhere, and its thickness."""
    poly, t = {"arm": (arm_profile(p), p.arm_t), "hub": (hub_profile(p), p.arm_t), "spine": (spine_profile(p, offset_x(p)), 4.0),
               "plate": (box(-6, -18, 6, 18).difference(unary_union([box(-4.05, -2.05, 4.05, 2.05)]
                         + [Point(0, s*HOLES_Y).buffer(1.1) for s in (1, -1)])), 2.0)}[name]
    best = 0.
    for w in np.arange(.8, 3.01, .1):
        e = poly.buffer(-w/2 + .01, join_style=2)
        if e.geom_type != "Polygon" or poly.difference(e.buffer(w/2 + .02, join_style=2)).area > .4:
            break
        best = float(w)
    return min(round(best, 2), t)


def brick_top_z(p):
    return p.pin_z - p.zp + float(brick_body().mesh.bounds[1][2])


def combined_com(p):
    rows = [(m, c) for m, c, _ in body_props(p).values()]
    rows.append((brick_body().mass_g, np.array(brick_body().com_mm) + [-offset_x(p), 0, p.pin_z - p.zp]))
    return sum(m*c for m, c in rows)/sum(m for m, _ in rows)


@lru_cache(maxsize=None)
def _drone_points():
    out = []
    for n in ("frame", "guards", "props"):
        m = trimesh.load(REF / f"cf21B_{n}.stl"); m.apply_scale(1000 if m.extents.max() < 1 else 1)
        out.append(np.vstack([m.vertices, trimesh.sample.sample_surface(m, 40000, seed=0)[0]]))
    return np.vstack(out)


def drone_clearance(p, deg):
    """Smallest gap (mm, by sampled points) from the arms, hubs and spine to the drone."""
    solids = [s for parts in assembly(p, deg).values() for n, s, _ in parts if n != "plate"]
    pts = np.vstack([trimesh.sample.sample_surface(to_mesh(s), 1500, seed=0)[0] for s in solids])
    return float(cKDTree(_drone_points()).query(pts)[0].min())


def self_overlap_mm3(p, deg):
    """Overlap volume between the frame and the arms, and between the two pairs (pin in its eyes left out)."""
    a = assembly(p, deg); hit = 0.
    for x, y in (("frame", "P"), ("frame", "M"), ("P", "M")):
        for n, s, _ in a[x]:
            for k, q, _ in a[y]:
                if "pin" in (n, k):
                    continue
                hit += s.intersect(q).Volume()
    return hit


def export(p, out):
    out = Path(out); out.mkdir(parents=True, exist_ok=True)
    for name, (s, k) in printed_parts(p).items():
        for ext in ("stl", "step"):
            cq.exporters.export(cq.Workplane(obj=s), str(out / f"{name}-x{k}.{ext}"), **({"tolerance": .02} if ext == "stl" else {}))


if __name__ == "__main__":
    import json
    q = Params()
    print(json.dumps({"offset_x": offset_x(q), "mass": mass_table(q), "balance": balance(q), "brick_top_z": brick_top_z(q),
                      "com": combined_com(q).round(2).tolist(), "rods": rods(q), "stations": stations(q),
                      "clearance": {d: round(drone_clearance(q, d), 2) for d in (0, 15, 30)},
                      "walls": {n: min_wall(n, q) for n in ("arm", "hub", "spine", "plate")}}, indent=1))
