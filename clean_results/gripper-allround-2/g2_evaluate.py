# From clean_results/gripper-allround/evaluate.py @ c6a0d10 (gripper 1, this branch).
# Changed: samples carry pitch and roll up to 5 deg; placement is sampled over the brick's own window (29 mm along, 28 mm across).
"""Seeded evaluation of gripper 1 (and later gripper 2) in MuJoCo with tilt (#249).
Writes a new runs/gripper2-<UTC>-<name>/result.json.

    uv run python clean_results/gripper-allround-2/g2_evaluate.py <name> [--sets pickup,place,free] [--n 24] [--seed 7000]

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

import g2_sim as M
from brixzle.engine.sim import trials as T

_cache = {}


def _tilt(u_mag, u_dir, tilt_deg):
    m, a = tilt_deg*np.sqrt(u_mag), 2*np.pi*u_dir          # up to tilt_deg of pitch and roll together, any direction
    return m*np.cos(a), m*np.sin(a)


def window_samples(n, seed=0, along=29., across=28., yaw=5., tilt=5.):
    """(dx, dy, yaw, height, roll, pitch) over the brick's own window: mm, mm, deg, mm (height: free drops only), deg, deg."""
    u = qmc.LatinHypercube(6, seed=seed).random(n); roll, pitch = _tilt(u[:, 4], u[:, 5], tilt)
    return np.column_stack([along*(2*u[:, 0] - 1), across*(2*u[:, 1] - 1), yaw*(2*u[:, 2] - 1), 5 + 35*u[:, 3], roll, pitch]).round(3).tolist()


def disc_samples(n, radius, seed=0, yaw=5., tilt=5.):
    """The same six numbers over a disc of the given radius (mm): the pickup error."""
    u = qmc.LatinHypercube(6, seed=seed).random(n); r, a = radius*np.sqrt(u[:, 0]), 2*np.pi*u[:, 1]; roll, pitch = _tilt(u[:, 4], u[:, 5], tilt)
    return np.column_stack([r*np.cos(a), r*np.sin(a), yaw*(2*u[:, 2] - 1), 5 + 35*u[:, 3], roll, pitch]).round(3).tolist()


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
        r = rig.drop(dict(dx=side*smp[0], dy=smp[1], yaw=smp[2], clear=smp[3], roll=smp[4], pitch=smp[5], vel=[0., 0., 0.]), trace=False)
        out = {"outcome": r["outcome"], "err_mm": r["err_mm"], "ok": r["outcome"] == "seated"}
    elif kind == "pickup":
        out = _sim("station", friction, drone).pickup(*smp[:3], roll=smp[4], pitch=smp[5], **kw); out["outcome"] = "picked up" if out["ok"] else "failed"
    elif kind == "carry":
        out = _sim("stack", friction).carry(*smp); out["outcome"] = "held" if out["ok"] else "let go"
    else:
        fl = replace(M.Flight(), **kw.pop("flight", {})); out = _sim(where, friction, drone).place(*smp[:3], fl=fl, roll=smp[4], pitch=smp[5], **kw)
        out["ok"] = out["outcome"] == "seated" and out["released"]
    return {"kind": kind, "where": where, "sample": smp, "options": a[3], **out}


def sets(n, seed):
    over = lambda kind, smp, **kw: [(kind, w, s, kw) for w in M.PLACES for s in smp]
    win = window_samples(n, seed=seed + 1)
    return {"pickup": [("pickup", "station", s, {}) for s in disc_samples(2*n, 30, seed=seed + 2)],
            "place": over("place", win), "free": over("free", win),
            "carry": [("carry", "stack", [g, 0., 0.], {}) for g in (.1, .2, .5, 1., 1.5, 2., 3.)]}


def wilson(k, n, z=1.96):
    c = (k + z*z/2)/(n + z*z); h = z/(n + z*z)*np.sqrt(k*(n - k)/n + z*z/4); return [round(float(max(0, c - h)), 3), round(float(min(1, c + h)), 3)]


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--sets", default="pickup,place,free")
    ap.add_argument("--n", type=int, default=24); ap.add_argument("--seed", type=int, default=7000); ap.add_argument("--workers", type=int, default=12)
    a = ap.parse_args(); allsets = sets(a.n, a.seed); chosen = a.sets.split(",")
    root = Path(__file__).resolve().parents[2]; out = root/"runs"/f"gripper2-{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}-{a.name}"; out.mkdir(parents=True)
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
