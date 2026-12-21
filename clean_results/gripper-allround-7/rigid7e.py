"""Stationless G7E. Integral guide webs with no internal moving parts.
Lengths in CAD millimetres, dynamics in SI. Adapted from G7D's open-loop trial.
"""

import gzip
import json
import math
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass, replace
from datetime import UTC, datetime
from functools import cache
from itertools import product
from pathlib import Path
from unittest.mock import patch

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "gripper-support" / "gripper-allround-7d"))
from pilot7d import B, C, F, G, M, S, prev, rings, stats, tuned

# isort: split
from panel7b import samples as generate


def directory(stage):
    p = B.ROOT / "runs" / f"gripper-7e-{stage}-{datetime.now(UTC):%Y%m%dT%H%M%S%fZ}"
    p.mkdir(parents=True)
    print(p, flush=True)
    return p


@dataclass(frozen=True)
class Rails:
    slope: float = 0.957
    rise: float = 0.2
    rear: float = 13.0
    ledge: float = 2.4
    reach: float = 25.0
    heel: float = 23.0
    stock: bool = False
    reinforced: bool = False
    sway: float = 0.0
    relief_ratio: float = 0.0
    check_sweep: bool = False
    wait_frames: bool = False
    abort_pull: float = 0.014
    cross: float = 0.0
    sliced_g: float = 0.0
    original: bool = False
    aim: float = 6.4
    tail: float = 0.0
    taper: float = 0.94

    def __post_init__(self):
        if not np.isfinite(list(asdict(self).values())).all() or not (
            0.5 <= self.slope <= 1.1
            and 12 <= self.reach <= 28
            and 7 <= self.heel <= 27
            and 0 <= self.aim <= 10
            and (self.tail == 0 or 18 <= self.tail <= 36)
            and 0.7 <= self.taper <= 1.1
            and -3 <= self.rise <= 4
        ):
            raise ValueError("guide outside study envelope")
        rock(self.sway, 0.0)
        if not (0.014 <= self.abort_pull <= 0.03 and 0 <= self.cross <= 0.08):
            raise ValueError("invalid recovery or lateral force")
        if not 0 <= self.relief_ratio <= 1.2:
            raise ValueError("invalid relief")
        if self.sliced_g and not 18 <= self.sliced_g <= 30:
            raise ValueError("invalid brick mass")
        brick_design(self)


def brick_design(r):
    if r.stock:
        return B.SADDLE
    slots = tuple(B.Slot(21.4, x, r.ledge, 0.55) for x in (14, r.rear))
    return replace(B.SADDLE, name="7E", slots=slots)


def feet(r, rear):
    if r.original:
        guides = B.feet(B.SADDLE, rear)
        if rear and r.tail:
            z = guides[0].bounds[1]
            end = z - r.taper * (r.tail - 7)
            guides.append(
                C.Polygon([(7, z), (7, z + 2.5), (r.tail, end + 2.5), (r.tail, end)])
            )
        return guides
    z = 46.02 + (G.Y + G.WEB / 2 - 10) / C.SLOPE + G.DEPTH + r.rise

    def rail(a, b):
        h = z - r.slope * abs(b - a)
        return C.Polygon([(a, z), (a, z + 2.6), (b, h + 2.6), (b, h)])

    first = G.skids(rear)
    return [
        rail(-0.65, -r.heel if rear else -r.reach),
        C.box(-0.65, z, 7.0, z + 2.6),
        *([] if rear else [rail(7.0, min(33.0, r.reach + 7))]),
        *first[1 if rear else 3 :],
    ]


@cache
def assembly(r):
    fixed = B.assembled(B.SADDLE)[:4] if r.reinforced else prev.assembly(prev.FLAT)[:4]
    for x, rear in zip(C.PEAKS, (False, True)):
        outline = C.unary_union(feet(r, rear)).simplify(1e-7)
        shape = C.extr(outline, G.WEB).rotate((0, 0, 0), (1, 0, 0), 90)
        fixed.extend(shape.translate((x, y, 0)) for y in (-G.Y, G.Y))
    return fixed


@cache
def estimate(r):
    audit = json.loads((prev.HERE / "audit.json").read_text())
    base = sum(
        q["g_by_extrusion"]
        for q in audit["plates"][0]["objects"]
        if not q["name"].startswith(("blade", "bracket"))
    )
    ref = prev.assembly(prev.FLAT)[:8]
    if r.reinforced:
        base = json.loads((B.HERE / "results/control/audit.json").read_text())[
            "plates"
        ][0]["g"]
        ref = B.assembled(B.SADDLE)
    delta = sum(p.Volume() for p in assembly(r)) - sum(p.Volume() for p in ref)
    return base + delta * 0.00126


@cache
def brick(d, sliced_g=0.0):
    mesh = C.D.to_mesh(B.brick(d))
    audit = json.loads((prev.HERE / "audit.json").read_text())
    mass = audit["brick_g"] + 0.00126 * (
        B.brick(d).Volume() - B.brick(B.SADDLE).Volume()
    )
    mesh.density = (sliced_g or mass) / mesh.volume
    return S.SimBodies(
        B.collision(d, S.P, "A"),
        "exact",
        mesh.mass,
        mesh.volume,
        mesh.center_mass.tolist(),
        mesh.moment_inertia.tolist(),
        mesh,
    )


@cache
def scene(r):
    d = brick_design(r)
    obj = brick(d, r.sliced_g)
    table = np.array(
        list(product((-150.0, 150.0), (-110.0, 110.0), (d.floor - 12, d.floor)))
    )
    skids = [feet(r, side) for side in (False, True)]
    shapes = assembly(r)
    base = M.labeled_carrier

    def carrier(asset, world):
        base(asset, world)
        if hasattr(r, "install"):
            r.install(world.find("./body[@name='drone']"))

    S.air_inertia.cache_clear()
    try:
        with (
            patch.object(S, "ZERO", G.ZERO),
            patch.object(S, "DT", M.R.DT),
            patch.object(S, "receiver", lambda: [table]),
            patch.object(S, "carrier", carrier),
            patch.object(S, "wings", lambda: obj.collision),
            patch.object(S, "bundle", lambda: obj),
            patch.object(S, "AIR", estimate(r)),
            patch.object(C, "air_parts", lambda: shapes),
            patch.object(C, "yoke_parts", G.forks),
            patch.object(C, "FINAL", "g7"),
            patch.dict(C.GRADES, {"g7": G.GRADE}),
            patch.object(G, "skids", lambda rear: skids[int(rear)]),
        ):
            m, info, start, end, _, _ = S.rig("stack")
    finally:
        S.air_inertia.cache_clear()
    ids = np.array([i for i in range(m.ngeom) if m.geom(i).name.startswith("fork_")])
    return (m, info, start, ids, m.geom_pos[ids].copy()), end, obj.mass_g


def program():
    return replace(
        tuned(), dragback=0.006, push=0.031, pre=0.027, down=0.008, reverse=0.019
    )


def samples(stage):
    if stage == "recovery":
        for name, ids in [
            ("confirm", (3, 29)),
            ("edge", (0, 4, 5, 19, 21, 45, 53, 58)),
        ]:
            yield from (r for r in samples(name) if r["i"] in ids)
        return
    if stage == "tune":
        yield from samples("probe")
        yield from (p for p in samples("check") if p["i"] in (4, 21, 22))
        yield from (p for p in samples("pilot") if p["i"] == 11)
        return
    if stage == "axes":
        yield from rings("pickup", (20,), 12)
        return
    seed, n = {
        "pilot": (757020, 16),
        "confirm": (757120, 100),
        "edge": (757220, 100),
        "probe": (757022, 12),
        "check": (757024, 24),
        "fresh": (757320, 24),
    }[stage]
    for row in generate(20, n, seed):
        if stage in ("edge", "probe", "check", "fresh"):
            for side in ("pick", "place"):
                x, y = [f"{side}_{a}_mm" for a in "xy"]
                factor = 20 / math.hypot(row[x], row[y])
                row[x] *= factor
                row[y] *= factor
            row["boundary"] = True
        yield row


def rock(amplitude, t):
    if not 0 <= amplitude <= 0.1:
        raise ValueError("settling force out of bounds")
    return amplitude * math.sin(5 * math.pi * (t - 0.6)) if 0.6 < t < 1.4 else 0.0


def allow_sweep(observations):
    valid = [p for p in observations if p is not None]
    if len(valid) < 3:
        return False
    x, y, z = np.median(valid, axis=0)
    return bool(-16 < x < 19 and abs(y) < 17 and -10 < z < 22)


def run(row, rails, motion, frames=None):
    rig = scene(rails)
    effort = (
        M.A.R.perturb(
            replace(M.PROFILES["square"], land=motion.land), row["jitter"]
        ).land
        if "jitter" in row
        else motion.land
    )
    trace = {}
    before = {}
    noisy = (
        M.A.R.perturb(
            replace(M.PROFILES["square"], slide_s=motion.duration), row["jitter"]
        ).slide_s
        if "jitter" in row
        else motion.duration
    )
    steps = int(noisy / M.A.R.DT)

    proof_extra_ms = 0
    sightings = []
    unstable = []
    model = rig[0][0]
    moving = [i for i in range(model.nbody) if model.body(i).name.startswith("arm_")]
    weight = sum(model.body_mass[i] for i in moving) * 9.81
    arm_contacts = set()
    excursion = np.zeros(model.nq - 14)
    settle_end = round(row["duration"] * 1.8 / M.A.R.DT) - 1

    def state(d):
        q = d.qpos
        return np.round(
            np.r_[
                (q[7:10] - q[:3]) * 1000 - G.ZERO,
                2 * np.degrees(q[13]),
                2 * np.degrees(q[6]),
            ],
            3,
        ).tolist()

    class Driver(F.Feedback):
        def step_and_audit(self, m, d):

            d.xfrc_applied[self.drone, 2] += weight
            super().step_and_audit(m, d)
            if moving:
                np.maximum(excursion, np.abs(d.qpos[14:]), out=excursion)
                for a, b in d.contact.geom:
                    if m.geom_bodyid[b] in moving:
                        a, b = b, a
                    if m.geom_bodyid[a] in moving:
                        if m.geom_bodyid[b] != self.brick or not self.names[
                            a
                        ].startswith("pad_"):
                            self.forbidden[
                                f"{self.phase}/{self.names[a]}/{self.names[b]}"
                            ] += 1
                        else:
                            arm_contacts.add(self.names[a])
            if d.warning.number.any():
                unstable.append(d.time)

        def stop(self, m, d, why, loaded=False, engaged=False):
            nonlocal proof_extra_ms
            if rails.wait_frames and why == "visual hold":
                # Stay on the same test pull. A rejection is final. Only missing
                # or stale observations can extend it, by up to three frames.
                for _ in range(3):
                    for _ in range(16):
                        self.abort_step(m, d, 0.0, 0.066)
                    self.features.append(self.sample(m, d))
                    proof_extra_ms += 32
                    n = max(0, len(self.features) - math.ceil(self.view.lag / 32))
                    self.decision = F.assess(self.features[:n], paired=True)
                    if self.decision == "lift":
                        return
                    if self.decision != "hold":
                        why = "visual " + self.decision
                        engaged = self.decision != "empty"
                        break
            super().stop(m, d, why, loaded, engaged)

        def abort_step(self, m, d, push, vertical, lateral=0.0):
            if push < 0:
                vertical -= motion.down
                if self.phase in ("backout", "set down"):
                    push = -rails.abort_pull
            super().abort_step(m, d, push, vertical, lateral)

        def advance(self, m, d):
            if self.phase == "settle":
                d.xfrc_applied[self.drone, 1] += rock(
                    rails.sway, self.settle_step * M.R.DT
                )
            if (
                self.phase == "settle"
                and self.settle_step == settle_end
                and motion.wait
            ):
                saved = d.xfrc_applied[self.drone].copy()
                for i in range(round(motion.wait / M.A.R.DT)):
                    if i % 16 == 0:
                        self.seat_samples.append(self.sample(m, d))
                    self.drive(m, d, np.array([0.0, 0.0, -0.09]) - d.qvel[6:9], True)
                d.xfrc_applied[self.drone] = saved
            if self.phase == "unload":
                if not before:
                    before.update(
                        seat_mm=float(np.linalg.norm(d.qpos[:3] * 1000 - self.end)),
                        angle_deg=math.degrees(2 * math.acos(min(1.0, abs(d.qpos[3])))),
                    )
                d.xfrc_applied[self.drone, 2] -= motion.down
            if self.phase == "pickup":
                t = self.outer * M.A.R.DT
                if rails.cross and 3.8 < t < 5.4:
                    d.xfrc_applied[self.drone, 1] += rails.cross * math.cos(
                        5 * math.pi * (t - 3.8)
                    )
                if rails.check_sweep:
                    until = round(motion.late / M.R.DT) - self.outer
                    lag = math.ceil(self.view.lag / (1000 * M.R.DT))
                    if until - lag in (0, 16, 32, 48, 64):
                        pos = self.view.deck(m, d, self.drone)
                        sightings.append(
                            None
                            if pos is None
                            else (pos - self.surveys[0] - G.ZERO).tolist()
                        )
                    if until == 0 and not allow_sweep(sightings):
                        self.stop(m, d, "sweep veto")
                if motion.begin < t < motion.glide:
                    d.xfrc_applied[self.drone, 2] += (
                        effort * (1 - motion.fraction)
                        if motion.fraction
                        else motion.relief
                    )
                    if t > motion.late:
                        d.xfrc_applied[self.drone, 2] += (
                            rails.relief_ratio * motion.fraction * effort
                        )
                        d.xfrc_applied[self.drone, 0] += (
                            motion.wave * math.sin(6 * math.pi * t) - motion.dragback
                        )
                remaining = self.proof_start - self.outer
                if 0 < remaining <= steps:
                    u = 1 - remaining / steps
                    d.xfrc_applied[self.drone, 0] -= motion.ramp * max(0.0, 1 - u * 1.5)
                    d.xfrc_applied[self.drone, 2] += motion.slope * (u - 0.5)
                if self.outer > round(motion.free / M.A.R.DT):
                    d.xfrc_applied[self.drone, 5] = np.clip(
                        -0.0018 * d.qvel[11], -0.0015, 0.0015
                    )
                if self.outer % 250 == 0 or self.outer in (
                    self.proof_start,
                    self.proof_start + 120,
                ):
                    trace[str(self.outer)] = state(d)
            super().advance(m, d)

    opt = replace(
        M.PROFILES["square"],
        offset=C.SHIFT - rails.aim,
        land=motion.land,
        approach_s=motion.approach,
        slide_s=motion.duration,
        slide=motion.push,
        pre=motion.pre,
    )
    cmd = dict(
        row,
        tracking=row["tracking"] * motion.gain,
        pick_z_mm=row.get("pick_z_mm", 0) + 12.0,
    )
    trial = M.A.trial

    def forward(*args, **kwargs):
        return trial(
            *args, yaw_scale=motion.heading, reverse_force=motion.reverse, **kwargs
        )

    with (
        patch.object(M, "rig", lambda _: rig),
        patch.object(F, "Feedback", Driver),
        patch.dict(M.PROFILES, {"square": opt}),
        patch.object(M.A, "trial", forward),
    ):
        r = M.run(brick_design(rails), cmd, "open", "square", frames)
    r.update(
        inputs=row,
        trace=trace,
        before_release=before,
        name=type(rails).__name__,
        sweep=sightings,
        proof_extra_ms=proof_extra_ms,
        arm_contacts=sorted(arm_contacts),
        excursion_deg=np.round(np.degrees(excursion), 2).tolist(),
    )
    r["unstable"] = bool(unstable)
    if unstable:
        r.update(clean=False, outcome="unstable")
    return r


def work(args):
    k, p, s, m = args
    r = run(p, s, m)
    r["variant"] = k
    return r


def batch(stage, variants, workers=6):
    if not variants or workers <= 0:
        raise ValueError("provide variants and positive worker count")
    t = time.monotonic()
    out = directory(stage)
    jobs = [(k, p, s, m) for k, (s, m) in variants.items() for p in samples(stage)]
    rows = []
    with (
        ProcessPoolExecutor(workers) as pool,
        gzip.open(out / "rows.jsonl.gz", "xt") as handle,
    ):
        for r in pool.map(work, jobs, chunksize=2):
            rows.append(r)
            print(json.dumps(r, allow_nan=False), file=handle)
    groups = {}
    for k, (s, m) in variants.items():
        group = [r for r in rows if r["variant"] == k]
        groups[k] = dict(rails=asdict(s), motion=asdict(m), **stats(group))
        print(k, groups[k]["outcomes"], groups[k]["clean_misses"], flush=True)
    B.save(
        out / "summary.json",
        {
            "label": "simulated, uncalibrated contact",
            "seconds": time.monotonic() - t,
            "groups": groups,
            "stage": stage,
            "recenter": False,
        },
    )
    return out


def initial():
    r = Rails()
    return {
        key: (g, program())
        for key, g in [
            ("control", replace(r, stock=True, original=True)),
            ("wide", replace(r, original=True)),
            ("long", r),
            ("slope", replace(r, slope=0.89, heel=19, reach=24)),
        ]
    }


def tail_screen():
    r = Rails(original=True, tail=34.0, aim=3.2)
    m = replace(program(), glide=7.0, late=6.38, dragback=0.078, pre=0.035, push=0.033)
    return {
        "tail": (r, m),
        "long": (r, replace(m, late=6.21)),
        "smooth": (replace(r, taper=0.89), replace(m, late=6.3, dragback=0.068)),
        "control": (replace(r, tail=0), m),
    }


def reinforced():
    r = Rails(original=True, reinforced=True, aim=3.0)
    m = replace(
        program(),
        late=5.78,
        glide=6.4,
        dragback=0.083,
        pre=0.032,
        push=0.03,
        heading=0.05,
        free=5.8,
        down=0.012,
    )
    return {
        "ramp": (r, m),
        "level": (replace(r, aim=5.0), replace(m, late=5.81, free=1.2, heading=0.018)),
        "firm": (r, replace(m, late=6.5, glide=7.0, dragback=0.098, free=6.45)),
    }


def seating():
    r, m = reinforced()["ramp"]
    r = replace(r, sliced_g=22.82844)
    return {
        "control": (r, m),
        "rock": (replace(r, sway=0.066), m),
        "light": (
            replace(r, sway=0.049),
            replace(m, glide=6.9, late=6.28, dragback=0.077),
        ),
        "wide": (
            replace(r, sway=0.084),
            replace(m, glide=7.3, late=6.64, dragback=0.08, free=6.5, heading=0.03),
        ),
    }


def unloading():
    r, m = seating()["light"]
    r = replace(r, aim=1.5)
    m = replace(
        m,
        glide=7.45,
        late=7.03,
        dragback=0.070,
        free=6.9,
        heading=0.043,
        approach=10.0,
        fraction=0.52,
    )
    return {
        "coast": (replace(r, relief_ratio=1.0), m),
        "reduced": (replace(r, relief_ratio=0.7), replace(m, late=6.98)),
        "ease": (replace(r, relief_ratio=1.15), replace(m, late=7.10, dragback=0.065)),
        "hold": (
            replace(r, relief_ratio=0.5, aim=3.0),
            replace(m, late=6.97, dragback=0.083),
        ),
    }


def final():
    rails, motion = unloading()["ease"]
    return replace(rails, check_sweep=True, wait_frames=True, abort_pull=0.023), motion
