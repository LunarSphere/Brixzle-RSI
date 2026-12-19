"""G7C mechanical guide experiments with no live recentering.

Only gripper/selected-brick contact is allowed. CAD dimensions in mm.
"""

from dataclasses import dataclass, replace
from datetime import datetime, timezone
from functools import cache
from itertools import product
from pathlib import Path
import sys
import json
import math
from unittest.mock import patch

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "gripper-allround-7b"))
import design7b as B
import run7b as M
from design7b import C, G, S
from panel7b import rings


def directory(stage):
    out = B.ROOT / "runs" / f"gripper-7c-{stage}-{datetime.now(timezone.utc):%Y%m%dT%H%M%S%fZ}"
    out.mkdir(parents=True)
    print(out, flush=True)
    return out


@dataclass(frozen=True)
class Guide:
    offset: float = 13.6
    root: float = 55.0
    slope: float = 1.05
    reach: float = 71.0
    thickness: float = 0.84
    height: float = 1.6
    support: str = "C"
    motion: str = "square"
    half_width: float = 0.0
    camber: float = 0.0
    span: float = 0.0
    ramp: float = 0.78
    lite: bool = False
    bracket: bool = False
    rib: bool = False

    def __post_init__(self):
        if not (
            np.isfinite(
                [
                    self.offset,
                    self.root,
                    self.slope,
                    self.reach,
                    self.thickness,
                    self.height,
                    self.half_width,
                    self.camber,
                    self.span,
                    self.ramp,
                ]
            ).all()
            and (
                self.span == 0
                or (
                    22 <= self.span <= 45
                    and 0.45 <= self.ramp <= 1.0
                    and self.span * self.ramp < 40
                )
            )
            and 0 <= self.offset <= 25
            and 0 < self.slope < 2
            and 29.7 < self.reach <= 80
            and 0 < self.thickness <= 1.6
            and self.height > 0
            and 0 <= self.camber <= 1.2
            and 0 <= self.half_width <= 20
            and self.root - self.slope * (self.reach - 29.7) - self.half_width * self.camber > 5
            and self.support in ("C", "E")
            and self.motion in M.PROFILES
        ):
            raise ValueError("guide outside the study envelope")
        if self.rib and (not self.bracket or self.reach < 71):
            raise ValueError("reinforcement requires a bracket and a full length plate")
        if self.bracket and (
            self.half_width < 2 or self.camber or self.offset < 4 or self.root > 60
        ):
            raise ValueError("lap requires a flat face under both sides of the foot")


FLAT = Guide(
    offset=12.4,
    root=56,
    slope=0.99,
    half_width=7,
    height=0.32 * math.hypot(1, 0.99),
    lite=True,
    bracket=True,
)
FINAL = replace(FLAT, rib=True)


def drops(radii, bearings):
    yield from rings("pickup", radii, bearings)


def profiles(g):
    low = g.root - g.slope * (g.reach - 29.7)
    blade = [(29.7, g.root), (g.reach, low), (g.reach, low + g.height), (29.7, g.root + g.height)]
    base = g.root + 1.6 if g.bracket else g.root
    stem = [(29.7, base), (31.5, base), (31.5, 67.0), (29.7, 67.0)]
    return [
        C.Polygon([(side * y, z) for y, z in p])
        for side in (-1, 1)
        for p in ([stem] if g.half_width else [blade, stem])
    ]


def lips(g):
    """Pairs of inclined faces meeting above a wing crest, relative to the fork."""
    if not g.half_width:
        return []
    edges = (
        [(-g.half_width, 0.0), (0.0, g.half_width)] if g.camber else [(-g.half_width, g.half_width)]
    )
    return [
        np.array(
            [
                [g.offset + x, side * y, g.root - g.slope * (y - 29.7) - abs(x) * g.camber + z]
                for y, x, z in product((29.7, g.reach), extent, (0.0, g.height))
            ]
        )
        for side, extent in product((-1, 1), edges)
    ]


def ribs(g):
    """Longitudinal web on the upper face, stopping flush against the bracket."""
    if not g.rib:
        return []
    rise = 2.08 * math.hypot(1, g.slope)
    return [
        np.array(
            [
                [g.offset + x, side * y, g.root + g.height - g.slope * (y - 29.7) + z]
                for y, x, z in product((31.5, 70.5), (-0.23, 0.23), (0.0, rise))
            ]
        )
        for side in (-1, 1)
    ]


def shell(points):
    wire = C.cq.Wire.makePolygon([C.cq.Vector(*p) for p in points[[0, 1, 3, 2]]], close=True)
    return C.cq.Solid.extrudeLinear(wire, [], C.cq.Vector(*(points[4] - points[0])))


def pads(g):
    if not g.bracket:
        return []
    p = [
        (29.7, g.root + g.height),
        (31.5, g.root + g.height - 1.8 * g.slope),
        (31.5, g.root + 1.6),
        (29.7, g.root + 1.6),
    ]
    return [C.Polygon([(y * side, z) for y, z in p]) for side in (-1, 1)]


def bars(g):
    if g.offset <= 1.3:
        return []
    w = 0.9 if g.bracket else 0.55
    return [
        (
            np.array([0.8, side * 30.6 - w, 64.8]),
            np.array([g.offset - g.thickness / 2, side * 30.6 + w, 67.0]),
        )
        for side in (-1, 1)
    ]


@cache
def extra(g):
    out = []
    for x in C.PEAKS[:1] if g.lite else C.PEAKS:
        for side in (-1, 1):
            polygons = [q for q in profiles(g) if q.centroid.x * side > 0]
            piece = C.extr(C.unary_union(polygons).simplify(1e-7), g.thickness)
            member = piece.rotate((0, 0, 0), (1, 1, 1), 120).translate((x + g.offset, 0, 0))
            for pad in pads(g):
                if pad.centroid.x * side > 0:
                    member = member.fuse(
                        C.extr(pad, 3.2)
                        .rotate((0, 0, 0), (1, 1, 1), 120)
                        .translate((x + g.offset, 0, 0))
                    )
            for v in lips(g) + ribs(g):
                if side * v[0, 1] > 0:
                    member = member.fuse(shell(v + [x, 0, 0]))
            out.append(member.clean())
        for lo, hi in bars(g):
            out.append(
                C.cq.Workplane("XY")
                .box(*(hi - lo))
                .translate(tuple(0.5 * (hi + lo) + [x, 0, 0]))
                .val()
            )
    return out


def skids(g, rear):
    if not g.span:
        return B.feet(B.OPTIONS[g.support], rear)
    z = G.skids()[1].bounds[1]
    a, b = (7.35, g.span) if rear else (-1.0, -g.span)
    low = z - g.ramp * abs(a - b)
    edge = C.Polygon([(a, z), (a, z + 1.85), (b, low + 1.85), (b, low)])
    return [edge, *G.skids(True)] if rear else [edge, G.skids()[1], *G.skids()[3:]]


@cache
def light_parts():
    t = 1.12
    grade = (*G.GRADE[:2], t, *G.GRADE[3:])
    with patch.dict(C.GRADES, {"lite7c": grade}), patch.object(C, "Z", G.DATUM):
        a = C.airborne("lite7c")
    # Narrow only the flat strips outside the spine joint. Keep the screw
    # bosses, full-width center shoulder and contact height.
    cutters = [
        C.cq.Workplane("XY").box(3.0, 17.0, 7.0).translate((C.XC + sx * 4.95, sy * 11, 100)).val()
        for sx, sy in product((-1, 1), repeat=2)
    ]
    a["mount"] = (a["mount"][0].cut(*cutters).clean(), 1)
    profile = C.Polygon(C.unary_union(G.forks(G.WIDTH, 2)).exterior)
    slot = t / 2 + 0.15
    a["fork"] = (
        C.extr(profile.difference(C.box(-slot, 76.8, slot, 80)).simplify(1e-6), G.WIDTH),
        2,
    )
    return a


@cache
def assembly(g):
    d = B.OPTIONS[g.support]
    parts = B.assembled(d)[:4]
    if g.lite:
        a = light_parts()
        parts = [
            a["mount"][0],
            a["spine"][0].rotate((0, 0, 0), (1, 0, 0), 90),
            *[a["fork"][0].rotate((0, 0, 0), (1, 1, 1), 120).translate((x, 0, 0)) for x in C.PEAKS],
        ]
    if not g.span:
        return parts + B.assembled(d)[4:] + extra(g)
    for x, rear in zip(C.PEAKS, (False, True)):
        outline = C.unary_union(skids(g, rear)).simplify(1e-7)
        body = C.extr(outline, G.WEB).rotate((0, 0, 0), (1, 0, 0), 90)
        parts.extend(body.translate((x, y, 0)) for y in (-G.Y, G.Y))
    return parts + extra(g)


@cache
def scene(g):
    """Reuse the sliced brick and G7B rig with explicit guides on the carrier."""
    d = B.OPTIONS[g.support]
    stock = M.rig(d)
    original_carrier = M.labeled_carrier

    def add_base(asset, world):
        original_carrier(asset, world)
        parent = world.find("./body[@name='drone']")
        for k, x in enumerate(C.PEAKS[:1] if g.lite else C.PEAKS):
            pieces = [
                S.prism(q, g.thickness)[:, [2, 0, 1]] + [x + g.offset, 0, 0] for q in profiles(g)
            ]
            pieces.extend(S.prism(p, 3.2)[:, [2, 0, 1]] + [x + g.offset, 0, 0] for p in pads(g))
            pieces.extend(v + [x, 0, 0] for v in lips(g) + ribs(g))
            pieces.extend(np.array(list(product(*zip(lo, hi)))) + [x, 0, 0] for lo, hi in bars(g))
            for j, points in enumerate(pieces):
                name = f"guide_vane_{k}_{j}"
                S._mesh(asset, name, points - G.ZERO)
                S.ET.SubElement(parent, "geom", name=name, type="mesh", mesh=name)

    base, _, _ = stock
    m, _, _, _, _ = base
    # Use the sliced mass difference for the final build and solid volume for pilots.
    body_mass = m.body_mass[m.body("drone").id]
    shapes = assembly(g)
    original = S.air_inertia

    def inertia():
        with patch.object(S, "AIR", S.AIR + added_g(g)):
            return original()

    original.cache_clear()
    with (
        patch.object(M, "feet", lambda d, rear: skids(g, rear)),
        patch.object(M, "labeled_carrier", add_base),
        patch.object(M, "assembled", lambda _: shapes),
        patch.object(S, "air_inertia", inertia),
    ):
        inertia.cache_clear = original.cache_clear
        M.rig.cache_clear()
        try:
            new = M.rig(d)
        finally:
            M.rig.cache_clear()
    new_m = new[0][0]
    assert abs(1000 * (new_m.body_mass[new_m.body("drone").id] - body_mass) - added_g(g)) < 1e-5
    return new


@cache
def added_g(g):
    audit_path = {FLAT: HERE / "results/flat/audit.json", FINAL: HERE / "audit.json"}.get(g)
    if audit_path and audit_path.exists():
        original = json.loads((B.HERE / "results/control/audit.json").read_text())
        measured = json.loads(audit_path.read_text())
        return measured["plates"][0]["g"] - original["plates"][0]["g"]
    return (
        sum(q.Volume() for q in assembly(g))
        - sum(q.Volume() for q in B.assembled(B.OPTIONS[g.support]))
    ) * 0.00126


def trial(g, row, frames=None, mode="open"):
    # 'open' retains the camera proof but bypasses the approach veto to
    # expose missed contacts in simulation. Neither mode may reposition.
    if mode not in ("open", "gate"):
        raise ValueError("no live recentering")
    rig = scene(g)
    with patch.object(M, "rig", lambda _: rig):
        return M.run(B.OPTIONS[g.support], row, mode, g.motion, frames)


def run(
    row, *, screen=False, frames=None, guide=FINAL, soft=True, yaw_s=3.3, guard=True, reserve_mm=1.0
):
    """Pilot the longer passive descent. Never derive motion from observed XY."""
    if yaw_s not in (2.7, 3.3, 3.7):
        raise ValueError("unknown pickup timing")
    import feedback7b as F
    import guards7c as checks

    class Veto(F.Feedback):
        def advance(self, m, d):
            # After the initial descent let the brick turn the fork. Use
            # angular rate damping only, without any target-pose feedback.
            if soft and self.phase == "pickup" and self.outer > round(yaw_s / M.A.R.DT):
                d.xfrc_applied[self.drone, 5] = np.clip(-0.0018 * d.qvel[11], -0.0015, 0.0015)
            super().advance(m, d)

        def approach(self, m, d, loaded):
            if self.mode != "open":
                raise ValueError("feedback must not steer this trial")
            super().approach(m, d, loaded)
            x, y = self.log[-1]["last_mm"][:2]
            if guard and not loaded:
                heading = self.view.heading(round(d.time * 1000))
                self.log[-1]["heading_deg"] = heading
            if screen:
                return
            if loaded and np.hypot(x, y) > 18:
                self.stop(m, d, "outside stack", True)
            if not loaded and not (
                checks.within_mouth(x, y, heading, reserve_mm)
                if guard
                else abs(x) <= 6 and abs(y) <= 42
            ):
                self.stop(m, d, "outside mouth")

    original = M.A.trial

    def fixed(*args, **kwargs):
        return original(*args, yaw_scale=0.30, **kwargs)

    # Extra clearance at the lowest start height with a tilted outer lip.
    opt = replace(M.PROFILES["square"], land=0.066, approach_s=4.3)
    command = dict(row, pick_z_mm=row.get("pick_z_mm", 0) + 10.0)
    fraction = 0.5 if soft else 1.0
    command["tracking"] = row["tracking"] * fraction
    with (
        patch.object(F, "Cameras", checks.Marks if guard else F.Cameras),
        patch.object(F, "assess", checks.assess if guard else F.assess),
        patch.object(F, "Feedback", Veto),
        patch.object(M.A, "trial", fixed),
        patch.dict(M.PROFILES, {"square": opt}),
    ):
        result = trial(guide, command, frames)
    result["inputs"] = dict(row)
    result["motion"] = dict(
        xy_gain_fraction=fraction,
        yaw_scale=0.30,
        free_yaw_after_s=yaw_s if soft else None,
        extra_clearance_mm=10.0,
        approach_s=4.3,
        descent_load_N=0.066,
    )
    result["name"] = "G7C/" + ("screen" if screen else "veto") + ("/soft" if soft else "/firm")
    if guard:
        result["name"] += "/guard"
        result["motion"]["reserve_mm"] = reserve_mm
    return result
