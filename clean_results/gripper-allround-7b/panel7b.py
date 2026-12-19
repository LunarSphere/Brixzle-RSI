"""Matched stationless test panels. All test inputs in bench units."""

from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import gzip
import json
import math
import random
import sys
import time

from design7b import directory, save, OPTIONS
import cycle7 as A
from benchmark.cases import RADII, interval

SEED = 725100


def samples(radius, n, seed):
    if not (0 < radius <= 40 and n > 0):
        raise ValueError("invalid panel")
    rng = random.Random(seed)
    for i in range(n):
        row = dict(
            A.level(),
            i=i,
            radius=radius,
            seed=seed,
            boundary=i % 5 == 0,
            mu=rng.uniform(0.2, 0.5),
            tolerance_mm=rng.uniform(-0.15, 0.15),
            accel_m_s2=rng.uniform(0.5, 2),
            tracking=rng.uniform(0.15, 0.65),
            unload=rng.uniform(3, 5),
            duration=rng.uniform(0.85, 1.15),
            jitter=rng.randrange(10**9),
            camera_seed=rng.randrange(10**9),
        )
        for k in ("pick", "place"):
            angle = rng.uniform(-math.pi, math.pi)
            r = radius if row["boundary"] else radius * math.sqrt(rng.random())
            row[k + "_x_mm"] = r * math.cos(angle)
            row[k + "_y_mm"] = r * math.sin(angle)
            row[k + "_z_mm"] = rng.uniform(-40, 40)
            for a in ("yaw", "roll", "pitch"):
                row[k + "_" + a + "_deg"] = rng.uniform(-5, 5)
        yield row


def rings(phase, radii=RADII, bearings=16):
    for radius in radii:
        for i, p in enumerate(A.pickup.radial(radius, bearings if radius else 1)):
            row = dict(A.level(), phase=phase, radius=radius, i=i, camera_seed=SEED + i + radius)
            row.update(
                {
                    ("pick_" if phase == "pickup" else "place_") + axis + "_mm": v
                    for axis, v in p.items()
                }
            )
            yield row


def jobs(stage):
    if stage == "probe":
        yield from rings("pickup", (0, 16, 25, 40), 8)
    elif stage in ("pickup", "release"):
        yield from rings(stage)
    elif stage == "pilot":
        for r in (20, 40):
            yield from samples(r, 12, SEED - 100 + r)
    elif stage == "bench":
        yield from samples(5, 100, SEED + 3005)
    elif stage == "faults":
        for label, faults in [
            ("nominal", {}),
            ("occlusion", dict(loss=0.35)),
            ("blackout", dict(loss=1.0)),
            ("stale", dict(lag_ms=500.0)),
            ("conflict", dict(disagree_mm=15.0)),
            ("noise", dict(noise=2.0)),
            ("delay", dict(lag_ms=120.0)),
        ]:
            for i in range(4):
                yield dict(A.level(), radius=label, i=i, camera_seed=SEED + i, **faults)
    elif stage == "historical":
        import numpy as np
        from design7b import ROOT

        data = json.loads((ROOT / "src/brixzle/data/error-exp3-r4.json").read_text())
        for row, r in zip(samples(40, data["n"], SEED - 1), data["radii_mm"]):
            for k in ("pick", "place"):
                x, y = k + "_x_mm", k + "_y_mm"
                scale = r / np.hypot(row[x], row[y])
                row[x] *= scale
                row[y] *= scale
            yield dict(row, radius="historical", boundary=False)
    elif stage in ("confirm", "verify", "final"):
        for r in (20, 30, 40):
            yield from samples(
                r, 100, SEED + r + {"confirm": 0, "verify": 1000, "final": 2000}[stage]
            )
    else:
        raise ValueError(stage)


def work(args):
    from run7b import run

    variant, row = args
    d, mode, profile = variant.split("/")
    return run(OPTIONS[d], row, mode, profile)


def stats(rows):
    counts = Counter(q["outcome"] for q in rows)
    k = counts["pass"]
    misses = [q for q in rows if q["outcome"] != "pass"]
    return dict(
        n=len(rows),
        ok=k,
        ci95=interval(k, len(rows)),
        outcomes=dict(counts),
        lifted=sum(q["pickup"] is not None and q["pickup"]["ok"] for q in rows),
        unintended=sum(bool(q["forbidden"]) for q in rows),
        min_air_gap_mm=min(q["air_gap_mm"] for q in rows),
        clean_misses=sum(q.get("clean", False) for q in misses),
        false_lifts=sum(q.get("false_lift", False) for q in rows),
        boundary_pass=sum(
            q["outcome"] == "pass" and q["inputs"].get("boundary", False) for q in rows
        ),
    )


def batch(stage, variants, workers=8):
    if not variants or len(set(variants)) != len(variants) or workers < 1:
        raise ValueError("provide unique variants and at least one worker")
    out = directory(stage)
    start = time.monotonic()
    rows = []
    with ProcessPoolExecutor(workers) as pool, gzip.open(out / "rows.jsonl.gz", "xt") as f:
        for result in pool.map(work, ((k, r) for r in jobs(stage) for k in variants), chunksize=2):
            rows.append(result)
            print(json.dumps(result, allow_nan=False), file=f)
            if len(rows) % 100 == 0:
                print(len(rows), round(time.monotonic() - start, 1), flush=True)
    groups = {}
    for variant in variants:
        subset = [q for q in rows if q["name"] == variant]
        for r in sorted({p["inputs"]["radius"] for p in subset}):
            groups[f"{variant}/{r}"] = stats([p for p in subset if p["inputs"]["radius"] == r])
    save(
        out / "summary.json",
        dict(
            stage=stage,
            label="simulated, uncalibrated contact",
            seconds=time.monotonic() - start,
            workers=workers,
            groups=groups,
        ),
    )
    print({k: (v["ok"], v["n"], v["unintended"]) for k, v in groups.items()})


if __name__ == "__main__":
    batch(sys.argv[1], sys.argv[2:])
