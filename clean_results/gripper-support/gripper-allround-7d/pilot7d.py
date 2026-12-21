"""G7D. Passive twin valley follower with a sprung slide. CAD in mm, dynamics in SI."""

import gzip
import json
import math
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass, replace
from datetime import UTC, datetime
from functools import lru_cache
from itertools import product
from pathlib import Path
from unittest.mock import patch

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "gripper-allround-7c"))
import guides7c as prev
from guides7c import B, G, M, S

C = prev.C
import feedback7b as F
from panel7b import rings, samples, stats


def directory(stage):
    p = B.ROOT / "runs" / f"gripper-7d-{stage}-{datetime.now(UTC):%Y%m%dT%H%M%S%fZ}"
    p.mkdir(parents=True)
    print(p, flush=True)
    return p


@dataclass(frozen=True)
class Shoe:
    frame: bool = False
    y: float = 6.2
    x: float = 2.5
    radius: float = 1.5
    z: float = 7.0
    lead: float = 6.4
    spring: float = 1.0
    preload: float = 0.012
    drag: float = 0.3
    bias: float = 0.0
    stroke_k: float = 1.0
    stroke_c: float = 0.27
    stroke: float = 7.2
    compression: float = 24.0
    mass: float = 1.2

    def __post_init__(self):
        if (
            not np.isfinite(list(asdict(self).values())).all()
            or min(
                self.x,
                self.y,
                self.radius,
                self.z,
                self.spring,
                self.compression,
                self.mass,
                self.stroke,
                self.stroke_k,
            )
            <= 0
            or min(self.preload, self.drag, self.stroke_k, self.stroke_c) < 0
        ):
            raise ValueError("invalid shoe")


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


def sample(stage):
    if stage == "replay":
        yield from (
            p
            for p in sample("matched")
            if p["i"] in (5, 40, 48, 74, 75, 79, 88, 95, 96)
        )
    elif stage in ("axes", "place"):
        yield from rings("pickup" if stage == "axes" else "release", (20,), 16)
    elif stage == "small":
        yield from rings("pickup", (0, 5, 10, 15, 20), 8)
    elif stage in ("pilot", "matched", "confirm", "edge"):
        seed = {"pilot": 747020, "matched": 739120, "confirm": 747120, "edge": 747220}[
            stage
        ]
        for p in samples(20, 16 if stage == "pilot" else 100, seed):
            if stage == "edge":
                for k in ("pick", "place"):
                    a, b = (k + "_" + axis + "_mm" for axis in "xy")
                    scale = 20 / math.hypot(p[a], p[b])
                    p[a] *= scale
                    p[b] *= scale
                p["boundary"] = True
            yield p
    else:
        raise ValueError(stage)


def points(shoe):
    for center, sx, sy in product((-36, 22), (-1, 1), (-1, 1)):
        yield np.array([center + shoe.lead + sx * shoe.x, sy * shoe.y, shoe.z])


@lru_cache(maxsize=8)
def rig(shoe):
    original = M.labeled_carrier
    inertia = S.air_inertia

    def add(asset, world):
        original(asset, world)
        drone = world.find("./body[@name='drone']")
        if shoe.frame:
            from frame7d import install

            install(drone, shoe)
            return
        child = S.ET.SubElement(drone, "body", name="shoe")
        for name, axis, limits, k, ref, c in [
            (
                "stroke",
                "1 0 0",
                (-shoe.stroke, 0),
                shoe.stroke_k,
                shoe.bias / shoe.stroke_k,
                shoe.stroke_c,
            ),
            (
                "compress",
                "0 0 1",
                (0, shoe.compression),
                shoe.spring,
                -shoe.preload / shoe.spring,
                shoe.drag,
            ),
        ]:
            S.ET.SubElement(
                child,
                "joint",
                name=name,
                type="slide",
                axis=axis,
                limited="true",
                range=S._numbers(np.array(limits) * 0.001),
                stiffness=str(k),
                springref=str(ref),
                damping=str(c),
                solreflimit=".005 1",
            )
        S.ET.SubElement(
            child,
            "inertial",
            mass=str(shoe.mass * 0.001),
            pos="0 0 -.06",
            diaginertia="5e-7 1.5e-6 1e-6",
        )
        for i, p in enumerate(points(shoe)):
            S.ET.SubElement(
                child,
                "geom",
                name=f"pilot_{i}",
                type="sphere",
                pos=S._numbers((p - G.ZERO) * 0.001),
                size=str(shoe.radius * 0.001),
            )

    if shoe.frame:
        from frame7d import fixed, frame_air

        def calibrated():
            with patch.object(S, "AIR", frame_air()):
                return inertia()

        calibrated.cache_clear = inertia.cache_clear
        cad = lambda _: fixed()
    else:
        calibrated, cad = inertia, M.assembled
    M.rig.cache_clear()
    try:
        with (
            patch.object(M, "labeled_carrier", add),
            patch.object(M, "assembled", cad),
            patch.object(S, "air_inertia", calibrated),
        ):
            return M.rig(B.SADDLE)
    finally:
        M.rig.cache_clear()


DEFAULT_SHOE = Shoe()
DEFAULT_MOTION = Motion()


def run(row, shoe=DEFAULT_SHOE, motion=DEFAULT_MOTION, frames=None):
    scene = rig(shoe)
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
    forbidden = {}
    unstable = []
    high = [0.0, 0.0]
    pilot = set()
    body = scene[0][0].body("shoe").id
    brick = scene[0][1]["bodies"][0]
    pair = scene[0][0].geom_bodyid
    children = {body}
    if shoe.frame:
        children.add(scene[0][0].body("shuttle").id)
    moving = sum(scene[0][0].body_mass[i] for i in children)
    settle_end = round(row["duration"] * 1.8 / M.A.R.DT) - 1

    def state(d):
        q = d.qpos
        return np.round(
            np.r_[
                (q[7:10] - q[:3]) * 1000 - G.ZERO,
                q[14:16] * 1000,
                2 * np.degrees(q[13]),
                2 * np.degrees(q[6]),
            ],
            3,
        ).tolist()

    class Driver(F.Feedback):
        def step_and_audit(self, m, d):
            d.xfrc_applied[self.drone, 2] += moving * 9.81
            super().step_and_audit(m, d)
            if max(abs(d.qpos[14:16])) > 0.04 or d.warning.number.any():
                unstable.append(d.time)
            high[0] = min(high[0], float(d.qpos[14]))
            high[1] = max(high[1], float(d.qpos[15]))
            for a, b in d.contact.geom:
                if pair[b] in children:
                    a, b = b, a
                if pair[a] not in children:
                    continue
                if pair[b] != brick or (
                    shoe.frame and not self.names[a].startswith("pilot_pad")
                ):
                    event = f"{self.phase}/{self.names[a]}/{self.names[b]}"
                    forbidden[event] = forbidden.get(event, 0) + 1
                else:
                    pilot.add(self.names[a])

        def abort_step(self, m, d, push, vertical, lateral=0.0):
            if push < 0:
                vertical -= motion.down
            super().abort_step(m, d, push, vertical, lateral)

        def advance(self, m, d):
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
                if motion.begin < t < motion.glide:
                    d.xfrc_applied[self.drone, 2] += (
                        effort * (1 - motion.fraction)
                        if motion.fraction
                        else motion.relief
                    )
                    if t > motion.late:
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
        offset=6.4 - shoe.lead,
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

    activate = S.activate

    def initial_load(model, data, *args, **kwargs):
        # Release-only diagnostic starts already hooked, with the pads compressed.
        # Full cycles always start with both slides relaxed.
        if row["phase"] == "release":
            data.qpos[14:16] = np.array([-shoe.lead, 10.1]) * 0.001
        return activate(model, data, *args, **kwargs)

    with (
        patch.object(S, "activate", initial_load),
        patch.object(M, "rig", lambda _: scene),
        patch.object(F, "Feedback", Driver),
        patch.dict(M.PROFILES, {"square": opt}),
        patch.object(M.A, "trial", forward),
    ):
        r = M.run(B.SADDLE, cmd, "open", "square", frames)
    r.update(
        inputs=row,
        trace=trace,
        pilot_mm=[round(v * 1000, 3) for v in high],
        pilot_touched=sorted(pilot),
        before_release=before,
        name="G7D/connected" if shoe.frame else "G7D",
    )
    if forbidden:
        r["forbidden"].update(forbidden)
        r.update(clean=False, outcome="forbidden contact")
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
    t = time.monotonic()
    out = directory(stage)
    jobs = [(k, p, s, m) for k, (s, m) in variants.items() for p in sample(stage)]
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
        groups[k] = dict(shoe=asdict(s), motion=asdict(m), **stats(group))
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


def variants():
    m = Motion(down=0.042, push=0.046, reverse=0.024)
    return {
        "return": (Shoe(), m),
        "damped": (Shoe(stroke_c=2.0), replace(m, reverse=0.029)),
        "biased": (Shoe(bias=0.017), replace(m, reverse=0.014)),
        "slow": (
            Shoe(bias=0.012, stroke_c=1.0, preload=0.019),
            replace(m, reverse=0.02, gain=0.15, approach=5.0, pre=0.06, down=0.052),
        ),
    }


def staged():
    s = Shoe()
    m = Motion(
        approach=6.0,
        glide=4.8,
        relief=0.039,
        down=0.042,
        push=0.045,
        reverse=0.024,
        gain=0.12,
    )
    return {
        "glide": (s, m),
        "drag": (s, replace(m, dragback=0.004)),
        "spring": (
            replace(s, stroke_k=1.55, stroke_c=0.14),
            replace(m, dragback=0.002),
        ),
        "long": (
            replace(s, lead=8.0, stroke=8.7, bias=0.003),
            replace(m, dragback=0.002),
        ),
    }


def gentle():
    s = Shoe()
    m = Motion(
        approach=7.6,
        glide=6.4,
        fraction=0.47,
        dragback=0.0035,
        down=0.042,
        push=0.046,
        reverse=0.024,
        gain=0.07,
    )
    return {
        "meter": (s, m),
        "float": (
            replace(s, preload=0.018, bias=0.002),
            replace(m, pre=0.061, down=0.052),
        ),
        "stiff": (
            replace(s, preload=0.022, bias=0.003, stroke_c=0.13),
            replace(m, pre=0.066, down=0.055, push=0.05, fraction=0.5),
        ),
        "quick": (replace(s, stroke_c=0.10, stroke_k=1.4), replace(m, dragback=0.0025)),
    }


def progressive():
    s, m = gentle()["meter"]
    m = replace(m, pre=0.048, approach=7.9, glide=6.3, dragback=0.004, wait=0.45)
    return {
        "ramp": (s, replace(m, ramp=0.025)),
        "flat": (s, replace(m, push=0.037, pre=0.045)),
        "decay": (s, replace(m, ramp=0.025, slope=0.023, push=0.042)),
        "soft": (s, replace(m, push=0.041, pre=0.046, ramp=0.014)),
    }


def tuned():
    return replace(
        progressive()["flat"][1],
        begin=0.5,
        approach=9.4,
        glide=8.0,
        fraction=0.42,
        late=3.0,
        wait=0.8,
        pre=0.038,
        push=0.034,
        down=0.035,
        dragback=0.0048,
    )


if __name__ == "__main__":
    from frame7d import guide

    for stage in sys.argv[1:]:
        batch(stage, {"shallow": (guide(), tuned())})
