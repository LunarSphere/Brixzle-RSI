"""The first print: coupons that settle the questions the design depends on (#249; BENCH_PLAN.md). Nothing here is the gripper.

* ``gauge_bar``: seven 20 mm long holes, 1.4 to 2.0 mm in 0.1 mm steps, in a bar as thick as the brick (20 mm), with a tick over the 1.6 mm one:
  which size does a printed 1.6 mm hole really come out at, and which tine slides in without play and without sticking.
* ``funnel_gauge``: one 1.6 mm hole with the horn gripper 3 uses, on a block: does the horn print, and does the tine find the hole.
* ``leaf_strips``: three TPU cantilevers (0.8, 1.2, 1.6 mm thick, 6 mm wide) on a clamp block: hang a known weight on the tip, measure the
  deflection, and get the printed TPU's E, which sets the stage's stiffness (g3_fork.stage_stiffness assumes 26 MPa).
"""
from pathlib import Path
import sys

import cadquery as cq

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import g3_brick as GB  # noqa: E402

HOLES = [round(1.4 + 0.1 * i, 1) for i in range(7)]       # mm
BAR_LEN, BAR_H, BAR_D = 78.0, 12.0, 20.0                  # x, z, and y (the hole's length, as the brick's body depth)
LEAF_T = (0.8, 1.2, 1.6)
LEAF_W, LEAF_L, CLAMP = 6.0, 30.0, 12.0


def gauge_bar():
    bar = cq.Workplane("XY").box(BAR_LEN, BAR_D, BAR_H, centered=(True, True, False)).val()
    for i, d in enumerate(HOLES):
        x = (i - 3) * 10.0
        bar = bar.cut(cq.Solid.makeCylinder(d / 2, BAR_D + 2, cq.Vector(x, -BAR_D / 2 - 1, BAR_H / 2), cq.Vector(0, 1, 0)))
    tick = cq.Workplane("XY").box(1.2, 4.0, 1.0, centered=(True, True, False)).translate((0, 0, BAR_H - 0.5)).val()   # 1.6 mm is the 3rd hole: x = -10
    return bar.cut(tick.translate(cq.Vector(-10.0, 0, 0)))


def funnel_gauge():
    """A block with one 1.6 mm bore and gripper 3's horn on its front face (y = -10)."""
    blk = cq.Workplane("XY").box(16.0, BAR_D, 16.0, centered=(True, True, False)).val()
    zc = 8.0
    blk = blk.fuse(GB._horn(0.0, zc, BAR_D / 2))
    return blk.cut(cq.Solid.makeCylinder(GB.BORE_D / 2, BAR_D + 2 * GB.HORN_LEN + 2, cq.Vector(0, -BAR_D / 2 - GB.HORN_LEN - 1, zc), cq.Vector(0, 1, 0))).clean()


def leaf_strips():
    """Three cantilevers side by side, all on one clamp block: the leaves lie along x, flat in the xy plane."""
    parts = [cq.Workplane("XY").box(CLAMP, 3 * (LEAF_W + 2.0) + 2.0, 6.0, centered=False).val()]
    for i, t in enumerate(LEAF_T):
        y0 = 2.0 + i * (LEAF_W + 2.0)
        parts.append(cq.Workplane("XY").box(LEAF_L, LEAF_W, t, centered=False).translate((CLAMP - 0.1, y0, 0)).val())
    out = parts[0]
    for q in parts[1:]:
        out = out.fuse(q)
    return out.clean()


def printed():
    return {"gauge-bar": (gauge_bar(), "PLA"), "funnel-gauge": (funnel_gauge(), "PLA"), "leaf-strips": (leaf_strips(), "TPU")}


def export(out):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    import trimesh
    for n, (s, mat) in printed().items():
        verts, faces = s.tessellate(0.02, 0.1)
        import numpy as np
        m = trimesh.Trimesh(np.array([v.toTuple() for v in verts]), np.array(faces), process=True)
        m.export(out / f"g3-coupon-{n}-{mat}.stl")
        cq.exporters.export(cq.Workplane(obj=s), str(out / f"g3-coupon-{n}-{mat}.step"))
