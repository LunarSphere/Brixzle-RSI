"""Stationless G7E. Integral guide webs with no internal moving parts.
Lengths in CAD millimetres, dynamics in SI. Uses the frozen rigid fork and its recorded open-loop trial.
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
sys.path.insert(0, str(HERE.parent / "gripper-support" / "gripper-allround-7b"))
import design7b as B
import run7b as M
from design7b import C, G, S
import feedback7b as F

# isort: split
from panel7b import samples as generate, stats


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


@dataclass(frozen=True)
class Motion:
    begin: float = 1.4
    late: float = 0.0
    wave: float = 0.0
    wait: float = 0.0
    ramp: float = 0.0
    slope: float = 0.0
    fraction: float = 0.0
    glide: float = 0.0
    relief: float = 0.038
    dragback: float = 0.0
    land: float = 0.067
    approach: float = 4.4
    pre: float = 0.056
    push: float = 0.034
    duration: float = 1.55
    down: float = 0.0
    reverse: float = 0.023
    gain: float = 0.35
    heading: float = 0.018
    free: float = 1.2

    def __post_init__(self):
        if (
            not np.isfinite(list(asdict(self).values())).all()
            or self.fraction > 1
            or self.glide > self.approach
            or self.reverse > 0.03
            or min(asdict(self).values()) < 0
            or self.approach < 1
        ):
            raise ValueError("invalid stroke")


def brick_design(r):
    slots = tuple(B.Slot(21.4, x, r.ledge, 0.55) for x in (14, r.rear))
    return replace(B.SADDLE, name="7E", slots=slots)


def feet(r, rear):
    return B.feet(B.SADDLE, rear)


@cache
def assembly(r):
    fixed = B.assembled(B.SADDLE)[:4]
    for x, rear in zip(C.PEAKS, (False, True)):
        outline = C.unary_union(feet(r, rear)).simplify(1e-7)
        shape = C.extr(outline, G.WEB).rotate((0, 0, 0), (1, 0, 0), 90)
        fixed.extend(shape.translate((x, y, 0)) for y in (-G.Y, G.Y))
    return fixed


@cache
def estimate(r):
    audit = json.loads((B.HERE / "results/control/audit.json").read_text())
    base = audit["plates"][0]["g"]
    ref = B.assembled(B.SADDLE)
    delta = sum(p.Volume() for p in assembly(r)) - sum(p.Volume() for p in ref)
    return base + delta * 0.00126


@cache
def brick(d, sliced_g):
    mesh = C.D.to_mesh(B.brick(d))
    mesh.density = sliced_g / mesh.volume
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
    obj = brick(d, r.sliced_g or json.loads((HERE / "audit.json").read_text())["brick_g"])
    table = np.array(
        list(product((-150.0, 150.0), (-110.0, 110.0), (d.floor - 12, d.floor)))
    )
    skids = [feet(r, side) for side in (False, True)]
    shapes = assembly(r)
    S.air_inertia.cache_clear()
    try:
        with (
            patch.object(S, "ZERO", G.ZERO),
            patch.object(S, "DT", M.R.DT),
            patch.object(S, "receiver", lambda: [table]),
            patch.object(S, "carrier", M.labeled_carrier),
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


def samples(stage):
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
            super().step_and_audit(m, d)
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
        arm_contacts=[],
        excursion_deg=[],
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



def final():
    groups = json.loads((HERE / "results/confirm/summary.json").read_text())["groups"]
    frozen = groups["rigid"]
    return Rails(**frozen["rails"]), Motion(**frozen["motion"])
