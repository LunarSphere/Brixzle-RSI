"""Gripper 1 (no plunger) on the same seeded samples and flight as `g2_plunger_eval.py` (#249): the window baseline for gripper 2.

    .venv/bin/python clean_results/gripper-allround-2/g2_g1_baseline.py <name> [--n 48] [--seed 9600] [--workers 13] [--flight '{"unload_s": 0.8}']

Pickup: gripper 1's own `Sim.pickup` at its station (levers working), disc of 30 mm, 5 deg yaw and tilt.
Placement: `Sim.place` on the stack and overhangs 1 to 3, window of 29 mm along, 28 mm across, 5 deg yaw and tilt.
Simulated, uncalibrated contact; the drone's attitude loop is `Drone(att=(.2, 4e-3))` (a guess), as for gripper 2. Writes a new runs/gripper2-<UTC>-<name>/result.json.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from datetime import datetime, timezone
import json
from pathlib import Path
import subprocess
import time

import os

import g2_evaluate as E
import g2_sim as G

if os.environ.get("G2_PLATE") == "rubberband":          # gripper 1 with gripper 2's rubber-band mount plate (g2_mount.py): patched in before any mass property is computed; the environment reaches the spawned workers
    import design as _D
    import g2_mount as _M
    _D.plate_solid = lambda p: _M.plate_solid()

DRONE = dict(att=(.2, 4e-3))
FLIGHT = dict(unload_s=.5)
_cache = {}


def job(a):
    task, where, smp, flight = a
    key = (task, where)
    if key not in _cache:
        _cache[key] = G.Sim(where=where, friction=.35, drone=G.Drone(**DRONE))
    s = _cache[key]
    if task == "pickup":
        out = s.pickup(*smp[:3], roll=smp[4], pitch=smp[5]); out["outcome"] = "picked up" if out["ok"] else "failed"
    else:
        out = s.place(*smp[:3], fl=G.Flight(**flight), roll=smp[4], pitch=smp[5]); out["ok"] = out["outcome"] == "seated" and out["released"]
    return {"task": task, "where": where, "sample": smp, **out}


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--n", type=int, default=48); ap.add_argument("--seed", type=int, default=9600)
    ap.add_argument("--workers", type=int, default=13); ap.add_argument("--flight", default="{}"); ap.add_argument("--cases", default="pickup,stack,overhang1,overhang2,overhang3"); a = ap.parse_args()
    flight = {**FLIGHT, **json.loads(a.flight)}; cases = a.cases.split(",")
    jobs = [("pickup", "station", s, flight) for s in E.disc_samples(a.n, 30, seed=a.seed + 2)] if "pickup" in cases else []
    win = E.window_samples(a.n, seed=a.seed + 1)
    jobs += [("place", w, s, flight) for w in ("stack", "overhang1", "overhang2", "overhang3") if w in cases for s in win]
    root = Path(__file__).resolve().parents[2]; out = root/"runs"/f"gripper2-{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}-{a.name}"; out.mkdir(parents=True)
    git = subprocess.run(["git", "-C", str(root), "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    t = time.time()
    with ProcessPoolExecutor(a.workers) as ex:
        rows = list(ex.map(job, jobs, chunksize=1))
    by = {}
    for r in rows:
        by.setdefault((r["task"], r["where"]), []).append(r)
    summ = {f"{k[0]}:{k[1]}": {"ok": sum(r["ok"] for r in v), "n": len(v), "wilson95": E.wilson(sum(r["ok"] for r in v), len(v)),
                              "outcomes": {o: sum(r["outcome"] == o for r in v) for o in sorted({r["outcome"] for r in v})}} for k, v in by.items()}
    res = {"label": "simulated, uncalibrated contact; gripper 1 (no plunger), same samples as g2_plunger_eval.py", "plate": os.environ.get("G2_PLATE", "gripper 1 screw plate"), "commit": git, "seed": a.seed, "n": a.n, "flight": flight, "drone": DRONE,
           "seconds": round(time.time() - t, 1), "summary": summ, "rows": rows}
    (out/"result.json").write_text(json.dumps(res, indent=1, default=float, allow_nan=False))
    for k, v in summ.items():
        print(k, f"{v['ok']}/{v['n']}", v["wilson95"], v["outcomes"])
    print(res["seconds"], "s", out)


if __name__ == "__main__":
    main()
