"""Seeded evaluation of gripper 2 with the ideal plunger, push-push latch and lost-motion cam (#249).

    .venv/bin/python clean_results/gripper-allround-2/g2_plunger_eval.py <name> [--n 48] [--seed 9100] [--workers 8] [--kind kin|tip]

Pickup: gripper 1's station (levers inert), drone off by up to 30 mm in a disc, 5 deg yaw and 5 deg tilt (`station_pickup`).
Placement: the carried brick, latched arms, dropped zone window (29 mm along, 28 mm across, 5 deg), on the stack and overhangs 1 to 3.
Simulated, uncalibrated contact; the plunger, latch and cam are IDEAL; the drone's attitude loop is `Drone(att=(.2, 4e-3))` (a guess).
Writes a new runs/gripper2-<UTC>-<name>/result.json.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from datetime import datetime, timezone
import json
from pathlib import Path
import subprocess
import time

import g2_evaluate as E
import g2_plunger as P
import g2_sim as G
from g2_tabs import Flight

import os

if os.environ.get("G2_NUT_G") is not None:           # a weight diet: run with the M4 nuts' mass set to this many grams each (0 = no nuts). Gripper 1's design.py is not edited:
    import design as _D                              # its module constant is changed here, before anything is cached, and spawned workers inherit the variable
    _D.NUT_G = float(os.environ["G2_NUT_G"])

CFG = dict(c=-.5, B=3.5, latch=3., r_close=.8, r_open=2.5)
DRONE = dict(att=(.2, 4e-3))
_cache = {}


FLIGHT = dict(unload_s=.5, creep=.02, creep_s=.3)


def _sim(kind, where, latched):
    key = (kind, where, latched, json.dumps(CFG, sort_keys=True))
    if key not in _cache:
        cls = P.TipSim if kind == "tip" else P.PlungerSim
        extra = {"stop": False} if kind == "tip" else {}
        pcfg = {k: v for k, v in CFG.items() if k != "station_down"}                 # station_down is the station's, not the plunger's
        kw = dict(station=G.S.StationParams(down=CFG.get("station_down", -8.))) if where == "station" else {}
        _cache[key] = cls(P.Plunger(start_latched=latched, **pcfg, **extra), where=where, drone=G.Drone(**DRONE), **kw)
    return _cache[key]


def reset(s, latched):
    if s.hf is not None:
        s.hf.reset(latched)
    s.cam_work = 0.; s.armed = False; s._hold_t0 = None; s.rest = s.pl.latch if latched else 0.; s.pressed = False; s.cmd = latched; s.last_r = 0.; s.log = []; s.sink_max = {}; s.driving = False; s.press_t0 = None; s.armed_open = False


def job(a):
    kind, task, where, smp, cfg, flight = a
    CFG.update(cfg); FLIGHT.update(flight); flight = dict(FLIGHT)       # spawned workers import this module afresh: hand them the overrides
    s = _sim(kind, where, task == "place"); reset(s, task == "place")
    if task == "pickup":
        out = P.station_pickup(s, *smp[:3], roll=smp[4], pitch=smp[5], creep=flight.get('pickup_creep', 0.), creep_s=flight.get('pickup_creep_s', 0.)); out["outcome"] = "picked up" if out["ok"] else "failed"
    else:
        out = s.place(*smp[:3], fl=Flight(**{k: v for k, v in FLIGHT.items() if not k.startswith('pickup_')}), roll=smp[4], pitch=smp[5]); out["ok"] = out["outcome"] == "seated" and out["released"]
    out.pop("latch_log", None); out["cam_work_mJ"] = round(s.cam_work*1e3, 4); out["sink_max"] = {k: round(v, 2) for k, v in s.sink_max.items()}
    return {"task": task, "where": where, "sample": smp, **out}


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--n", type=int, default=48); ap.add_argument("--seed", type=int, default=9100)
    ap.add_argument("--workers", type=int, default=8); ap.add_argument("--kind", default="kin")
    ap.add_argument("--cfg", default="{}", help="json overrides of CFG"); ap.add_argument("--flight", default="{}", help="json overrides of the Flight settings")
    ap.add_argument("--cases", default="pickup,stack,overhang1,overhang2,overhang3"); a = ap.parse_args()
    CFG.update(json.loads(a.cfg)); FLIGHT.update(json.loads(a.flight)); cases = a.cases.split(",")
    jobs = [(a.kind, "pickup", "station", s, CFG, FLIGHT) for s in E.disc_samples(a.n, 30, seed=a.seed + 2)] if "pickup" in cases else []
    win = E.window_samples(a.n, seed=a.seed + 1)
    jobs += [(a.kind, "place", w, s, CFG, FLIGHT) for w in ("stack", "overhang1", "overhang2", "overhang3") if w in cases for s in win]
    root = Path(__file__).resolve().parents[2]; out = root/"runs"/f"gripper2-{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}-{a.name}"; out.mkdir(parents=True)
    git = subprocess.run(["git", "-C", str(root), "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    diff = subprocess.run(["git", "-C", str(root), "diff", "HEAD"], capture_output=True, text=True).stdout
    if diff:
        (out/"uncommitted.diff").write_text(diff)
    t = time.time()
    with ProcessPoolExecutor(a.workers) as ex:
        rows = list(ex.map(job, jobs, chunksize=1))
    by = {}
    for r in rows:
        by.setdefault((r["task"], r["where"]), []).append(r)
    summ = {f"{k[0]}:{k[1]}": {"ok": sum(r["ok"] for r in v), "n": len(v), "wilson95": E.wilson(sum(r["ok"] for r in v), len(v)),
                              "outcomes": {o: sum(r["outcome"] == o for r in v) for o in sorted({r["outcome"] for r in v})}} for k, v in by.items()}
    res = {"label": "simulated, uncalibrated contact; ideal plunger, latch and cam", "commit": git, "uncommitted_changes": bool(diff), "seed": a.seed, "n": a.n, "kind": a.kind,
           "plunger": CFG, "flight": FLIGHT, "drone": DRONE, "seconds": round(time.time() - t, 1), "summary": summ, "rows": rows}
    (out/"result.json").write_text(json.dumps(res, indent=1, default=float, allow_nan=False))
    for k, v in summ.items():
        print(k, f"{v['ok']}/{v['n']}", v["wilson95"], v["outcomes"])
    print(res["seconds"], "s", out)


if __name__ == "__main__":
    main()
