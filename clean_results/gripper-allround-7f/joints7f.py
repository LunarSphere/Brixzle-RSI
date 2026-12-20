"""G7F. Opposing open slots register the eight G7E prints. CAD in mm."""

import math
import sys
from collections import defaultdict
from dataclasses import dataclass
from datetime import UTC, datetime
from functools import cache
from pathlib import Path

import numpy as np
from shapely.geometry import Polygon, box
from shapely.ops import unary_union

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "gripper-allround-7e"))
# isort: split
from rigid7e import B, C, G, assembly, final

cq = C.cq


def directory(stage):
    path = B.ROOT / "runs" / f"gripper-7f-{stage}-{datetime.now(UTC):%Y%m%dT%H%M%S%fZ}"
    path.mkdir(parents=True)
    print(path, flush=True)
    return path


@dataclass(frozen=True)
class Fit:
    gap: float = 0.15

    def __post_init__(self):
        if not math.isfinite(self.gap) or not 0.1 <= self.gap <= 0.25:
            raise ValueError("clearance per side must be 0.10 to 0.25 mm")


DEFAULT = Fit()

SLIDE = 1.8
HOOKS = (2 - 4.2, 2 + 4.2)


def mount(gap):
    # The original boss heights and screw access remain unchanged.
    p = cq.Workplane("XY").box(6.4, 37, 1.6).translate((2, 0, 99.8))
    p = p.union(cq.Workplane("XY").box(17.8, 5.4, 3.44).translate((2, 0, 100.72)))
    for y in (-15, 15):
        p = p.union(cq.Workplane("XY", origin=(2, y, 100.5)).circle(2.8).extrude(2.2))
        p = p.cut(cq.Workplane("XY", origin=(2, y, 98)).circle(1.15).extrude(6))
    # Both keyways widen at the top, leaving a printable ledge underneath each hook.
    for x in HOOKS:
        p = p.cut(
            cq.Workplane("XY")
            .box(3 + SLIDE + 2 * gap, 2.4 + 2 * gap, 6)
            .translate((x - SLIDE / 2, 0, 101))
        )
        p = p.cut(
            cq.Workplane("XY")
            .box(3 + 2 * SLIDE + 2 * gap, 2.4 + 2 * gap, 4)
            .translate((x, 0, 102.64))
        )
    return p.val()


def spine(gap):
    # Open up. A downward load seats the transverse bridge on the slot floor.
    p = unary_union(
        [
            box(-11, 75, 53, 79.8),
            box(-2.8, 76, 6.8, 99),
            Polygon(
                [(-2.8, 94), (6.8, 94), (10.9, 97), (10.9, 99), (-6.9, 99), (-6.9, 97)]
            ),
            *[box(x - 1.5, 98, x + 1.5, 102.4) for x in HOOKS],
            *[box(x - 1.5, 100.8, x + 1.5 + SLIDE, 102.4) for x in HOOKS],
            Polygon([(-7, 79), (12, 79), (6.8, 84), (-2.8, 84)]),
            *[box(x - 3, 78, x + 3, 83.2) for x in C.PEAKS],
        ]
    )
    for x in C.PEAKS:
        p = p.difference(box(x - 0.8 - gap, 78.2, x + 0.8 + gap, 85))
    # Retain the outer fibres of the beam across the open span.
    opening = box(17.8, 77.35, 38.2, 77.45).buffer(0.7, quad_segs=4)
    return p.difference(opening).difference(box(-0.65, 84, 4.65, 96.5)).simplify(1e-7)


def bridge(gap):
    # Two lower sockets locate the stems. The central open-bottom slot
    # lets the assembled bridge descend onto the spine.
    p = Polygon(unary_union(G.forks(G.WIDTH, 2)).exterior)
    p = p.union(box(-3.0, 77, 3.0, 83.2)).difference(
        box(-1.2 - gap, 74, 1.2 + gap, 78.2)
    )
    for y in (-G.Y, G.Y):
        p = p.union(box(y - 2.1, 69, y + 2.1, 76)).difference(
            box(y - 0.6 - gap, 68, y + 0.6 + gap, 73.5)
        )
    return p.simplify(1e-7)


def web(gap, rear):
    original = unary_union(B.feet(B.SADDLE, rear))
    shank = original.intersection(box(-80, 0, 80, 72))
    p = shank.union(box(-2.3, 71.5, 2.3, 78.8))
    return p.difference(box(-0.8 - gap, 73.5, 0.8 + gap, 80)).simplify(1e-7)


@cache
def parts(fit=DEFAULT):
    g = fit.gap
    return {
        "mount": (mount(g), 1),
        "spine": (C.extr(spine(g), 2.4), 1),
        "fork": (C.extr(bridge(g), G.WIDTH), 2),
        "guide": (C.extr(web(g, False), G.WEB), 2),
        "heel": (C.extr(web(g, True), G.WEB), 2),
    }


@cache
def assembled(fit=DEFAULT):
    return positioned(parts(fit))


def positioned(a):
    def upright(key):
        return a[key][0].rotate((0, 0, 0), (1, 0, 0), 90)

    return [
        a["mount"][0],
        upright("spine"),
        *[
            a["fork"][0].rotate((0, 0, 0), (1, 1, 1), 120).translate((x, 0, 0))
            for x in C.PEAKS
        ],
        *[
            upright(key).translate((x, y, 0))
            for key, x in zip(("guide", "heel"), C.PEAKS)
            for y in (-G.Y, G.Y)
        ],
    ]


def reference():
    return assembly(final()[0])


def faces(body):
    # Group projected triangles by axis, direction and plane before measuring.
    mesh = C.D.to_mesh(body)
    planes = defaultdict(list)
    for tri, n in zip(mesh.triangles, mesh.face_normals, strict=True):
        axis = int(np.argmax(abs(n)))
        if abs(n[axis]) < 0.99999999:
            continue
        k = (axis, int(np.sign(n[axis])), round(float(tri[0, axis]), 5))
        planes[k].append(Polygon(np.delete(tri, axis, axis=1)))
    return {k: unary_union(v) for k, v in planes.items()}


PAIRS = {
    "mount": (0, 1),
    "near_fork": (1, 2),
    "far_fork": (1, 3),
    "guide_L": (2, 4),
    "guide_R": (2, 5),
    "heel_L": (3, 6),
    "heel_R": (3, 7),
}


def joint_report(bodies, pairs=PAIRS):
    """One bond-line area per opposed pair, without counting both surfaces."""
    planes = [faces(q) for q in bodies]
    results = {}
    for name, (a, b) in pairs.items():
        wall = seat = 0.0
        gaps = set()
        groups = [0.0, 0.0]
        for (axis, sign, p), shape in planes[a].items():
            for (dim, other, q), mate in planes[b].items():
                if dim != axis or sign != -other:
                    continue
                gap = round((q - p) * sign, 5)
                if not 0 <= gap <= 0.25:
                    continue
                area = shape.intersection(mate).area
                if area < 1e-5:
                    continue
                if axis == 2:
                    if gap == 0:
                        seat += area
                else:
                    wall += area
                    groups[axis] += area
                    gaps.add(gap)
        if len(gaps) != 1:
            raise ValueError((name, gaps))
        results[name] = {
            "wall_mm2": round(wall, 4),
            "seat_mm2": round(seat, 4),
            "walls_by_axis_mm2": [round(v, 4) for v in groups],
            "gap_mm": gaps.pop(),
        }
    return results


@cache
def coupons(fit=DEFAULT):
    """Crop the near cross-section of all joints at full scale in print coordinates."""
    regions = {
        "mount": (-7, 11, -2.7, 2.7),
        "spine": (-7, 11, 91, 103),
        "stub": (-11, -4.5, 74, 85),
        "fork": (-11, 11, 68, 84),
        "guide": (-4, 4, 64, 80),
        "heel": (-4, 4, 64, 80),
    }
    out = {}
    for name, (left, right, low, high) in regions.items():
        region = (
            cq.Workplane("XY")
            .box(right - left, high - low, 140)
            .translate(((left + right) / 2, (low + high) / 2, 50))
            .val()
        )
        original = "spine" if name == "stub" else name
        out[name] = (parts(fit)[original][0].intersect(region).clean(), 1)
    return out
