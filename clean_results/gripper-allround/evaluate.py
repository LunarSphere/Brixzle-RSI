"""Seeded evaluation of the gripper in MuJoCo (#249). Writes a new runs/gripper-<UTC>-<name>/result.json.

    uv run python clean_results/gripper-allround/evaluate.py <name> [--sets pickup,place16,...] [--n 24]

Simulated, uncalibrated contact.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from datetime import datetime, timezone
import json
from pathlib import Path
import subprocess
import time

import numpy as np
from scipy.stats import qmc

import sim as M
from brixzle.engine.sim import trials as T

_cache = {}


def samples(n, radius, yaw=5.0, seed=0):
    """(dx, dy, yaw, height) over a disc, Latin hypercube: mm, mm, deg, mm (height: free drops only)."""
    u = qmc.LatinHypercube(4, seed=seed).random(n); r, a = radius*np.sqrt(u[:, 0]), 2*np.pi*u[:, 1]
    return np.column_stack([r*np.cos(a), r*np.sin(a), yaw*(2*u[:, 2] - 1), 5 + 35*u[:, 3]]).round(3).tolist()


def _sim(where, friction, drone=()):
    key = (where, friction, tuple(sorted(dict(drone).items())))
    if key not in _cache:
        _cache[key] = M.Sim(where=where, friction=friction, drone=M.Drone(**dict(drone)))
    return _cache[key]


def job(a):
    kind, where, smp, kw = a; kw = dict(kw); friction = kw.pop("friction", .35); drone = kw.pop("drone", {})
    if drone.get("noise_mm"):
        kw["noise_seed"] = int(round(1000*(smp[0] + 50)))*1000 + int(round(1000*(smp[1] + 50))) % 1000
    if kind == "free":                                    # the repo's free drop at the same offsets
        key = ("free", where, friction)
        if key not in _cache:
            cfg = T.TrialConfig(physics=T.Physics(timestep=.001, friction=friction, contact_timeconst=.004, iterations=50))
            _cache[key] = T.DropRig(M.F, M.B0, cfg, course=M.PLACES[where], bodies={M.F.parts[0]: M.D.brick_body()})
        rig = _cache[key]; side = -np.sign(M.F.insertion_axis(M.B0, rig.target)[0]) or 1.
        r = rig.drop(dict(dx=side*smp[0], dy=smp[1], yaw=smp[2], clear=smp[3], roll=0., pitch=0., vel=[0., 0., 0.]), trace=False)
        out = {"outcome": r["outcome"], "err_mm": r["err_mm"], "ok": r["outcome"] == "seated"}
    elif kind == "pickup":
        out = _sim("station", friction, drone).pickup(*smp[:3], **kw); out["outcome"] = "picked up" if out["ok"] else "failed"
    elif kind == "carry":
        out = _sim("stack", friction).carry(*smp); out["outcome"] = "held" if out["ok"] else "let go"
    else:
        fl = replace(M.Flight(), **kw.pop("flight", {})); out = _sim(where, friction, drone).place(*smp[:3], fl=fl, **kw)
        out["ok"] = out["outcome"] == "seated" and out["released"]
    return {"kind": kind, "where": where, "sample": smp, "options": a[3], **out}


# What the sim can vary about the drone itself, from the stock values in sim.Drone. All sizes are guesses.
DISTURBED = {"attitude_gains_half": dict(att=(.01, 4e-4)), "attitude_gains_double": dict(att=(.04, 1.6e-3)),
             "torque_half": dict(torque=(3e-3, 3e-3, 7.5e-4)), "thrust_80pct": dict(thrust_N=.942),
             "noise_3mm": dict(noise_mm=(3., .5)), "noise_8mm": dict(noise_mm=(8., 1.5))}


def sets(n, seed):
    s16, s40 = samples(n, 16, seed=seed), samples(n, 40, seed=seed + 1); half = s16[:max(4, n//2)]
    over = lambda kind, smp, **kw: [(kind, w, s, kw) for w in M.PLACES for s in smp]
    return {"pickup": [("pickup", "station", s, {}) for s in samples(2*n, 30, seed=seed + 2)],
            "pickup_hard": [("pickup", "station", s, dict(friction=f, climb=c)) for f in (.2, .5) for c in (.05, .3) for s in samples(max(4, n//3), 30, seed=seed + 3)],
            "place16": over("place", s16), "free16": over("free", s16), "place40": over("place", s40), "free40": over("free", s40),
            "mu0.2": over("place", half, friction=.2), "mu0.5": over("place", half, friction=.5),
            "no_altitude_check": over("place", half, flight=dict(gate=0.)),
            "altitude+1mm": over("place", half, z_bias=1.), "altitude-1mm": over("place", half, z_bias=-1.),
            **{name: [("pickup", "station", s, dict(drone=d)) for s in samples(n, 30, seed=seed + 4)] + over("place", half, drone=d)
               for name, d in DISTURBED.items()},
            "carry": [("carry", "stack", [g, 0., 0.], {}) for g in (.1, .2, .5, 1., 1.5, 2., 3.)]
                     + [("carry", "stack", [1., sg, h], {}) for sg in (.1, .2, .3, .4) for h in (0., 90., 180., 270.)]}


def wilson(k, n, z=1.96):
    c = (k + z*z/2)/(n + z*z); h = z/(n + z*z)*np.sqrt(k*(n - k)/n + z*z/4); return [round(float(max(0, c - h)), 3), round(float(min(1, c + h)), 3)]


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--sets", default="pickup,place16,free16")
    ap.add_argument("--n", type=int, default=24); ap.add_argument("--seed", type=int, default=0); ap.add_argument("--workers", type=int, default=12)
    a = ap.parse_args(); allsets = sets(a.n, a.seed); chosen = a.sets.split(",")
    root = Path(__file__).resolve().parents[2]; out = root/"runs"/f"gripper-{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}-{a.name}"; out.mkdir(parents=True)
    git = subprocess.run(["git", "-C", str(root), "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    diff = subprocess.run(["git", "-C", str(root), "diff", "HEAD"], capture_output=True, text=True).stdout
    if diff:                                              # the commit alone would not reproduce this run
        (out/"uncommitted.diff").write_text(diff)
    result = {"label": "simulated, uncalibrated contact", "uncommitted_changes": bool(diff), "commit": git, "seed": a.seed, "n": a.n, "settings": M.settings(), "sets": {}}
    with ProcessPoolExecutor(a.workers) as ex:
        for name in chosen:
            t = time.time(); rows = list(ex.map(job, allsets[name], chunksize=1)); by = {}
            for r in rows:
                by.setdefault(r["where"], []).append(r)
            summ = {w: {"ok": sum(r["ok"] for r in v), "n": len(v), "wilson95": wilson(sum(r["ok"] for r in v), len(v)),
                        "outcomes": {o: sum(r["outcome"] == o for r in v) for o in sorted({r["outcome"] for r in v})}} for w, v in by.items()}
            result["sets"][name] = {"seconds": round(time.time() - t, 1), "summary": summ, "rows": rows}
            (out/"result.json").write_text(json.dumps(result, indent=1, default=float, allow_nan=False))
            print(f"{name} ({result['sets'][name]['seconds']:.0f} s)", {w: (v["ok"], v["n"], v["outcomes"]) for w, v in summ.items()}, flush=True)
    print(out)


if __name__ == "__main__":
    main()
