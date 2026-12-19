"""No live recentering. Use paired G7B inputs and independent mechanical rings."""

from concurrent.futures import ProcessPoolExecutor
from collections import Counter
from dataclasses import asdict
import gzip
import json
import sys
import time

from guides7c import B, FINAL, FLAT, HERE, directory, run
from panel7b import jobs, rings, stats, samples


YAW = {"early": 2.7, "mid": 3.3, "soft": 3.7}


def plans(stage):
    stage = stage.removeprefix("flat-").removeprefix("guard-").removeprefix("final-")
    if stage == "near":
        yield from samples(5, 100, 737105)
        return
    if stage in ("fresh", "check", "confirm"):
        seed = {"fresh": 737100, "check": 738100, "confirm": 739100}[stage]
        for radius in (20, 30, 40):
            yield from samples(radius, 100, seed + radius)
        return
    stage = stage.partition("-")[2] if stage.partition("-")[0] in YAW else stage
    if stage == "axes":
        yield from rings("pickup", (20, 30, 40), 16)
    elif stage in ("pickup", "release"):
        yield from rings(stage, (0, 20, 30, 40), 16)
    elif stage in ("matched", "exposed"):
        yield from jobs("final")
    elif stage == "bench":
        yield from jobs("bench")
    else:
        raise ValueError("unknown panel")


def work(item):
    row, screen, yaw, guide, guard, reserve = item
    return run(
        row,
        guide=guide,
        reserve_mm=reserve,
        guard=guard,
        screen=screen,
        soft=yaw is not None,
        yaw_s=yaw or 3.7,
    )


def batch(stage, workers=6):
    start = time.monotonic()
    panel = list(plans(stage))
    final = stage.startswith("final-") or stage == "confirm"
    reserve = float(final)
    guard = final or stage.startswith("guard-")
    flat = stage.startswith("flat-")
    guide = FLAT if flat else FINAL
    audit = HERE / "results/flat/audit.json" if flat else HERE / "audit.json"
    yaw = YAW.get(stage.removeprefix("flat-").partition("-")[0], None if flat else 3.3)
    screen = stage.split("-")[-1] in ("pickup", "release", "exposed")
    out = directory(stage)
    rows = []
    with ProcessPoolExecutor(workers) as pool, gzip.open(out / "rows.jsonl.gz", "wt") as f:
        for r in pool.map(
            work, ((row, screen, yaw, guide, guard, reserve) for row in panel), chunksize=2
        ):
            rows.append(r)
            print(json.dumps(r, allow_nan=False), file=f)
    groups = {}
    for radius in sorted({row["radius"] for row in panel}):
        hits = [r for r in rows if r["inputs"]["radius"] == radius]
        contacts = Counter()
        for r in hits:
            categories = set()
            for event in r["forbidden"]:
                _, source, target = event.split("/")
                kind = "vane" if source.startswith("guide_vane") else source.split("_")[0]
                dest = {"static_0": "table", "brick": "load"}.get(
                    target, "lower_course" if target.startswith("static_") else target
                )
                categories.add(kind + "/" + dest)
            contacts.update(categories)
        groups[str(radius)] = dict(
            stats(hits),
            contacts_by_trial=dict(contacts),
            unclean_ids=[
                r["inputs"]["i"] for r in hits if r["outcome"] != "pass" and not r["clean"]
            ],
        )
    result = dict(
        label="simulated, uncalibrated contact",
        guide=asdict(guide),
        stage=stage,
        workers=workers,
        recenter=False,
        guard=guard,
        reserve_mm=reserve,
        soft=yaw is not None,
        yaw_s=yaw,
        approach_veto=not screen,
        seconds=time.monotonic() - start,
        project=json.loads(audit.read_text())["sha256"],
        groups=groups,
    )
    B.save(out / "summary.json", result)
    print(
        stage,
        {k: (v["ok"], v["n"], v["unintended"], v["clean_misses"]) for k, v in groups.items()},
        flush=True,
    )


if __name__ == "__main__":
    for stage in sys.argv[1:]:
        batch(stage)
