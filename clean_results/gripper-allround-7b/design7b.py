"""Stationless G7 revisions. CAD mm in the original allround frame."""

from dataclasses import dataclass, replace
from datetime import datetime, timezone
from functools import cache, partial
from pathlib import Path
from unittest.mock import patch
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE.parent / "gripper-allround-7"))
import g7 as G
from g7 import C, S, STOCK, save as save
from study4b import Slot, KEYED, collision as split


def directory(stage):
    path = ROOT / "runs" / f"gripper-7b-{stage}-{datetime.now(timezone.utc):%Y%m%dT%H%M%S%fZ}"
    path.mkdir(parents=True)
    print(path, flush=True)
    return path


@dataclass(frozen=True)
class Design:
    name: str
    slots: tuple
    left: float
    right: float
    slope: float
    heel: float
    dwell: float
    floor: float = 4.0


BASE = Design("G7", (KEYED, KEYED), 16.0, 22.6, 0.9, 0.0, 6.6)
FLARE = (Slot(21.4, 14, 2.65, 0.55), Slot(21.4, 10.5, 2.65, 0.55))
WIDE = Design("B", FLARE, 23, 28, 0.84, 0, 7.0)
SADDLE = Design("C", FLARE, 24, 28, 0.86, 12, 7.0)
INDEX = Design("D", (Slot(22, 14, 2.8, 0.3), Slot(22, 11, 2.8, 0.3)), 23, 29, 0.89, 10, 7.0)
LOW = Design("E", INDEX.slots, 23, 29, 0.89, 10, 7.0, 1.0)
FLANK = replace(SADDLE, name="F")
FLOAT = replace(SADDLE, name="float")
COMBO = replace(FLANK, name="combo")
DESIGN = LOW
OPTIONS = {d.name: d for d in (BASE, WIDE, SADDLE, INDEX, LOW, FLANK, FLOAT, COMBO)}


@cache
def brick(d):
    if d == BASE:
        return G.solid(S.P, "A")
    cutters = []
    for x, slot in zip(C.PEAKS, d.slots):
        for sign in (-1, 1):
            a, b = slot.offsets(slot.inner)
            c, e = slot.offsets(29)
            pts = [
                (x + a, sign * slot.inner),
                (x + b, sign * slot.inner),
                (x + e, sign * 29),
                (x + c, sign * 29),
            ]
            cutters.append(
                C.cq.Workplane("XY", origin=(0, 0, 27)).polyline(pts).close().extrude(50).val()
            )
    half = C.cq.Workplane("XY").box(180, 85, 100).translate((0, 0, d.floor + 50)).val()
    return C.stock().cut(*cutters).intersect(half).clean()


def solid(d, p, part):
    if p != S.P or part != "A":
        raise ValueError("Dedicated allround A only")
    return brick(d)


def collision(d, p, part):
    # Split one crest at a time. Preserve the uncut half of the original
    # decomposition for each crest so an offset never cuts the other one.
    halves = []
    for i, (x, slot) in enumerate(zip(C.PEAKS, d.slots)):
        with patch.object(C, "PEAKS", (x,)):
            pieces = split(slot, p, part)
        halves.append([v for v in pieces if (v[:, 0].mean() >= 21) == bool(i)])
    return [v for half in halves for q in half if (v := S.clip(q, 2, d.floor, 1)) is not None]


@cache
def family(d):
    return replace(
        STOCK,
        name="g7" + d.name.lower(),
        geometry=replace(STOCK.geometry, solid=partial(solid, d), collision=partial(collision, d)),
    )


def feet(d, rear=False):
    if d == BASE:
        return G.skids(rear)
    z = 46.02 + (G.Y + G.WEB / 2 - 10) / C.SLOPE + G.DEPTH

    def ramp(x0, x1):
        h = z - d.slope * abs(x1 - x0)
        return C.Polygon([(x0, z), (x0, z + 1.98), (x1, h + 1.98), (x1, h)])

    if rear:
        shapes = G.skids(True)
        if d.heel:
            shapes.append(ramp(-1.3, -d.heel))
        return shapes
    # Two sloped approaches joined by a flat dwell for the lifting stroke.
    return [
        ramp(-1, -d.left),
        C.box(-1, z, d.dwell, z + 2.4),
        ramp(d.dwell, d.right),
        *G.skids()[3:],
    ]


def funnels(d):
    if d not in (FLANK, COMBO):
        return []
    return [
        C.Polygon([(sign * y, z) for y, z in ((31, 64), (71, 25), (71, 27.1), (31, 66.1))])
        for sign in (-1, 1)
    ]


@cache
def parts(d):
    a = G.airborne().copy()
    if funnels(d):
        profile = C.unary_union([*G.forks(G.WIDTH, 2), *funnels(d)])
        shape = C.Polygon(profile.exterior).difference(C.box(-1.35, 76.8, 1.35, 80))
        a["fork"] = C.extr(shape.simplify(1e-6), G.WIDTH), 2
    for key, side in [("guide", False), ("heel", True)]:
        outline = C.unary_union(feet(d, side)).simplify(1e-7)
        a[key] = (C.extr(outline, G.WEB), 2)
    return a


@cache
def assembled(d):
    a = parts(d)
    return [
        *G.air_parts()[:2],
        *[a["fork"][0].rotate((0, 0, 0), (1, 1, 1), 120).translate((x, 0, 0)) for x in C.PEAKS],
        *[
            a[key][0].rotate((0, 0, 0), (1, 0, 0), 90).translate((x, y, 0))
            for key, x in zip(("guide", "heel"), C.PEAKS)
            for y in (-G.Y, G.Y)
        ],
    ]


if __name__ == "__main__":
    from brixzle.engine.gridscore import GridSettings, grid_search, write_grid

    d = OPTIONS[sys.argv[1]]
    out = directory("grid-" + d.name)
    result = grid_search(
        family(d), S.P, GridSettings(placements=("full",), early_stop=False), workers=8, jams=False
    )
    write_grid(result, out, "g7" + d.name.lower())
    print(result["z_rings"], result["seconds"])
