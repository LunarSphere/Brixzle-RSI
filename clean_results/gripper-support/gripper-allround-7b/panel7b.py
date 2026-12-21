"""Matched stationless test panels. All test inputs in bench units."""

from collections import Counter
import math
import random

import cycle7 as A
from benchmark.cases import interval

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
