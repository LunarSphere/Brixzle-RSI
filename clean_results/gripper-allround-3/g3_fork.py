# From clean_results/gripper-allround-2/g2_mount.py (gripper 2, this branch): the mount plate (two flat pads on the Crazyflie's pin positions,
# two rubber-band slots, no printed hole under 3 mm). Changed: no tenon slot; two rear rails carry the frame back to the legs.
"""Gripper 3 and 4's fork: two bought tines in TPU leaf stages, hung on a PLA frame that a rubber-band plate holds under the Crazyflie (#249).

Drone frame, mm: origin at the centre of the motor plane, x forward, y lateral, z up (as gripper 1's design.py). The tines point forward (+x)
along the brick's Y axis: brick x = -y_drone + 3.2, brick y = x_drone, brick z = z_drone + 83.3 (the bores' z = 18.3 sit on the tine axis at -65).
The brick therefore hangs under the drone with its centre of mass 2 mm off the centre line, and its wings (top at z = 63) stay below the prop
guards (underside z = -15.3), which sit 4 mm above the highest wing edge.

Each tine runs in a TPU stage: a block that holds it (B), hung from a block (D) by two vertical leaves (soft sideways), which hangs from the
frame by two horizontal leaves (soft vertically). All the leaves are walls that contain the tine axis, so the stage is stiff along the tine
(the insertion and pull-out push goes through their width). Stiffness below is beam theory with E of 26 MPa (a typical TPU 95A value, NOT
measured): the bench's leaf coupons (BENCH_PLAN.md) replace it. Masses are volume times density of solid material (PLA 1.24, TPU 1.21 guess).
"""
from dataclasses import dataclass
from functools import lru_cache
import math
from pathlib import Path
import sys

import cadquery as cq
import numpy as np
import trimesh
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[0] / "gripper-allround"))
import design as D  # noqa: E402  (gripper 1: Crazyflie meshes, to_mesh, HOLES_Y)

PLA, TPU, STEEL = 1.24e-3, 1.21e-3, 7.85e-3        # g/mm^3
E_TPU = 26.0                                       # N/mm^2 (MPa): typical TPU 95A, a guess until the bench measures it
BAND_G = 0.15                                      # one rubber band (a guess, to be weighed)
BAND_SLOT = (3.4, 5.0, 21.5)                       # as gripper 2's plate: width across, length along, centre
import g3_brick as GB  # noqa: E402

BRICK_BORE_Y = (GB.BORE_X[1] - GB.BORE_X[0]) / 2     # half the bores' 58 mm pitch
BRICK_BORE_Z = GB.BORE_Z                           # the bores' height in the brick frame
BRICK_X_MID = sum(GB.BORE_X) / 2                   # the bores' middle in the brick frame


@dataclass(frozen=True)
class Params:
    tine_d: float = 1.2           # bought music wire; the bore is 1.6, so 0.2 mm all round
    tine_z: float = -65.0         # tine axis, drone frame: puts the top wing edge 4 mm under the guards
    tine_y: float = BRICK_BORE_Y
    tip_x: float = 11.5           # tine tip, 1.5 mm past the brick's front face (brick y = +10)
    stage_x: float = -37.0        # the stages' back face (3 mm behind the wing tips at x = -28); their front face is stage_w further on
    stage_w: float = 6.0          # stage length along the tine
    leaf_t: float = 0.8           # TPU leaf thickness (two 0.4 mm perimeters)
    z_leaf_l: float = 12.0        # the two horizontal leaves' length (soft in z)
    z_leaf_gap: float = 8.0       # their spacing, centre to centre
    y_leaf_l: float = 14.0        # the two vertical leaves' length (soft in y)
    y_leaf_sep: float = 4.0       # their spacing, centre to centre
    block: float = 6.0            # B and D are this wide and B is this tall
    anchor_w: float = 4.0         # C, the block the frame holds
    hole_d: float = 1.1           # B's hole for the tine: press fit, a little under tine_d
    leg_t: float = 3.0            # frame legs: thickness along x
    leg_w: float = 7.0            # and across y
    rail_t: float = 2.0
    rail_w: float = 6.0
    plate_t: float = 2.0
    pad_r: float = 3.2
    bar_stop: float = 0.0         # reserved

    def __post_init__(self):
        if not all(math.isfinite(v) for v in self.__dict__.values()):
            raise ValueError("parameters must be finite")
        if not 0.8 <= self.tine_d <= 1.5:
            raise ValueError("tine_d must lie in 0.8 to 1.5 mm (the bore is 1.6)")
        if self.leaf_t < 0.8:
            raise ValueError("a TPU leaf under 0.8 mm is not printable (two 0.4 mm perimeters)")
        if self.hole_d >= self.tine_d:
            raise ValueError("B's hole must be under the tine's diameter for a press fit")

    @property
    def tip_clear_x(self):                 # where the stage's front face is
        return self.stage_x + self.stage_w

    @property
    def tine_len(self):
        return self.tip_x - (self.stage_x + 1.0)     # buried 1 mm into B's back


def _box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0)).val()


def _fuse(shapes):
    out = shapes[0]
    for s in shapes[1:]:
        out = out.fuse(s)
    return out.clean()


def stage_geometry(p):
    """Local dimensions of one stage (mm, relative to the tine axis): y toward the frame is `inboard` (negative for the +y tine)."""
    t, b = p.leaf_t, p.block
    zb = b / 2 + p.y_leaf_l                       # D's underside above the tine axis
    hD = p.z_leaf_gap + t                          # D's height
    return {"zb": zb, "hD": hD, "b": b, "t": t}


def stage_solid(p, side):
    """One TPU stage for the tine at y = side * tine_y (side = +1 or -1), in the drone frame, with its hole for the tine."""
    g = stage_geometry(p)
    x0, x1 = p.stage_x, p.stage_x + p.stage_w
    zc, yc = p.tine_z, side * p.tine_y
    b, t, zb, hD = g["b"], g["t"], g["zb"], g["hD"]
    inb = -side                                    # unit y toward the frame (the centre line)

    def yb(a0, a1):                                # an interval of local y, given from the tine axis inboard-positive, as global (lo, hi)
        lo, hi = sorted((yc + inb * a0, yc + inb * a1))
        return lo, hi

    parts = []
    # B: the block that holds the tine
    parts.append(_box(x0, x1, *yb(-b / 2, b / 2), zc - b / 2, zc + b / 2))
    # the two vertical leaves, from B up to D
    for k in (-1, 1):
        a = k * p.y_leaf_sep / 2
        parts.append(_box(x0, x1, *yb(a - t / 2, a + t / 2), zc + b / 2 - 0.2, zc + zb + 0.2))
    # D: the middle block
    parts.append(_box(x0, x1, *yb(-b / 2, b / 2), zc + zb, zc + zb + hD))
    # the two horizontal leaves, from D inboard to C
    lz = p.z_leaf_l
    for z in (zc + zb, zc + zb + hD - t):
        parts.append(_box(x0, x1, *yb(b / 2 - 0.2, b / 2 + lz + 0.2), z, z + t))
    # C: the anchor the frame's leg holds
    parts.append(_box(x0, x1, *yb(b / 2 + lz, b / 2 + lz + p.anchor_w), zc + zb, zc + zb + hD))
    s = _fuse(parts)
    hole = cq.Workplane("YZ", origin=(x0 - 1, 0, 0)).center(yc, zc).circle(p.hole_d / 2).extrude(p.stage_w + 2).val()
    return s.cut(hole)


def anchor_y(p, side):
    """y range of C (where the frame's leg meets the stage) for the tine of `side`."""
    b = p.block
    lo, hi = sorted((side * p.tine_y - side * (b / 2 + p.z_leaf_l), side * p.tine_y - side * (b / 2 + p.z_leaf_l + p.anchor_w)))
    return lo, hi


def frame_solid(p):
    """The PLA frame: the mount plate (as gripper 2's), two rear rails, two legs that C is glued to. One piece."""
    g = stage_geometry(p)
    z_top = -3.0                                              # plate top (gripper 2: plate z -5 to -3)
    z_c0, z_c1 = p.tine_z + g["zb"], p.tine_z + g["zb"] + g["hD"]   # C's height range
    L, W, T = 50.0, 16.0, p.plate_t
    parts = [_box(-W / 2, W / 2, -L / 2, L / 2, z_top - T, z_top)]
    parts.append(cq.Workplane("XY", origin=(0, 0, z_top - 0.01)).pushPoints([(0, D.HOLES_Y), (0, -D.HOLES_Y)]).circle(p.pad_r)
                 .extrude(1.71).val())                       # the pads rise to z = -1.3, as gripper 2's, to touch the board (underside -1.25)
    for side in (1, -1):
        lo, hi = anchor_y(p, side)
        yc = (lo + hi) / 2
        parts.append(_box(p.stage_x - p.leg_t, p.stage_x, yc - p.leg_w / 2, yc + p.leg_w / 2, z_c0, z_top))     # the leg
        parts.append(_box(p.stage_x - p.leg_t, W / 2, yc - p.rail_w / 2, yc + p.rail_w / 2, z_top - p.rail_t, z_top))   # the rail
    slot = cq.Workplane("XY", origin=(0, 0, -9)).pushPoints([(0, BAND_SLOT[2]), (0, -BAND_SLOT[2])]).rect(BAND_SLOT[0], BAND_SLOT[1]).extrude(8).val()
    return _fuse(parts).cut(slot)


def tine_solids(p):
    out = []
    for side in (1, -1):
        out.append(cq.Workplane("YZ", origin=(p.stage_x + 1.0, 0, 0)).center(side * p.tine_y, p.tine_z).circle(p.tine_d / 2)
                   .extrude(p.tine_len).val())
    return out


@lru_cache(maxsize=None)
def printed(p=Params()):
    return {"frame (PLA)": (frame_solid(p), 1, PLA), "stage (TPU)": (stage_solid(p, 1), 1, TPU), "stage mirrored (TPU)": (stage_solid(p, -1), 1, TPU)}


def mass_table(p=Params()):
    rows = {n: s.Volume() * dens * c for n, (s, c, dens) in printed(p).items()}
    rows["tines x2 (music wire)"] = sum(t.Volume() for t in tine_solids(p)) * STEEL
    rows["rubber bands x2"] = 2 * BAND_G
    rows["total"] = sum(rows.values())
    return rows


def stage_stiffness(p=Params(), E=E_TPU):
    """Predicted (beam theory, a guess for E): N/mm of one stage in y and in z, and the sag under half the brick's weight."""
    w, t = p.stage_w, p.leaf_t
    I = w * t ** 3 / 12.0
    ky = 24 * E * I / p.y_leaf_l ** 3          # two parallel-guided leaves
    kz = 24 * E * I / p.z_leaf_l ** 3
    return {"k_y_N_per_mm": ky, "k_z_N_per_mm": kz, "two_stages_k_y_N_per_m": 2 * ky * 1000, "sag_mm_per_tine_at_0.125N": 0.125 / kz}


def to_drone(brick_mesh, p=Params()):
    """The brick's mesh moved into the drone frame at its hang pose (a copy)."""
    m = brick_mesh.copy()
    v = m.vertices
    m.vertices = np.column_stack([v[:, 1], -(v[:, 0] - BRICK_X_MID), v[:, 2] - BRICK_BORE_Z + p.tine_z])
    return m


def _fork_meshes(p, with_tines=True):
    out = {n: D.to_mesh(s) for n, (s, *_r) in printed(p).items()}
    if with_tines:
        for i, t in enumerate(tine_solids(p)):
            out[f"tine {i}"] = D.to_mesh(t)
    return out


def clearance(p=Params(), brick_mesh=None):
    """Smallest gaps (mm, sampled points): fork parts to the Crazyflie (frame, guards, props); frame, stages to the brick; tines to the bore wall."""
    pts_drone = D._drone_points()
    tree = cKDTree(pts_drone)
    res = {}
    meshes = _fork_meshes(p, with_tines=True)
    for n, m in meshes.items():
        if n == "frame (PLA)":
            continue
        s = trimesh.sample.sample_surface(m, 3000, seed=0)[0]
        res[f"{n} to drone"] = float(tree.query(s)[0].min())
    # the frame touches the drone's board by design (the pads): measure it without the pads' own contact by the nearest point under 1.25
    s = trimesh.sample.sample_surface(meshes["frame (PLA)"], 6000, seed=0)[0]
    d = tree.query(s)[0]
    res["frame to drone (pads touch)"] = float(d.min())
    res["frame to drone, away from the pads (z < -5.5)"] = float(d[s[:, 2] < -5.5].min())
    if brick_mesh is not None:
        bm = to_drone(brick_mesh, p)
        bt = cKDTree(np.vstack([bm.vertices, trimesh.sample.sample_surface(bm, 40000, seed=0)[0]]))
        for n in ("frame (PLA)", "stage (TPU)", "stage mirrored (TPU)"):
            s = trimesh.sample.sample_surface(meshes[n], 4000, seed=0)[0]
            res[f"{n} to brick"] = float(bt.query(s)[0].min())
        res["brick top (wing) under the guards"] = float(-15.3 - bm.bounds[1][2])
    return res


def min_leaf_mm(p=Params()):
    return p.leaf_t


def export(out, p=Params()):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    for n, (s, c, _d) in printed(p).items():
        base = n.split(" (")[0].replace(" ", "-")
        D.to_mesh(s).export(out / f"g3-fork-{base}.stl")
        cq.exporters.export(cq.Workplane(obj=s), str(out / f"g3-fork-{base}.step"))
