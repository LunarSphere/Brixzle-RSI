"""Reference and premature-drop controls using the repo physics. No flight interfaces."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from datetime import datetime, timezone
from functools import lru_cache
import json
from pathlib import Path
import sys
import time
from .cases import LAYOUTS, cases, interval

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "clean_results/gripper-allround-2"))


def tasks(n, seed, mode):
    for row in cases(seed):
        if row["i"] < n:
            if row["layout"] == "foundation" and mode != "free":
                yield "pickup", row
            yield mode, row


def sample(row):
    return dict(dx=row["place_x_mm"], dy=row["place_y_mm"],
                yaw=row["place_yaw_deg"], pitch=row["place_pitch_deg"],
                roll=row["place_roll_deg"], clear=22+row["place_z_mm"], vel=[0.]*3)


@lru_cache(maxsize=6)
def rig(kind, where):
    import g2_sim as g
    g.PLACES["foundation"] = 0
    if kind == "free":
        cfg = g.T.TrialConfig(physics=g.T.Physics(timestep=.001, friction=.35,
                                                   contact_timeconst=.004, iterations=50))
        return g.T.DropRig(g.F, g.B0, cfg, course=g.PLACES[where],
                           bodies={g.F.parts[0]: g.D.brick_body()})
    return g.Sim(where=where, drone=g.Drone(att=(.2, .004)))


def job(task):
    import g2_sim as g
    mode, row = task
    where = "station" if mode == "pickup" else row["layout"]
    sim = rig(mode, where)
    if mode == "free":
        s = sample(row)
        s['dx'] *= -g.np.sign(g.F.insertion_axis(g.B0, sim.target)[0]) or 1.
        r = sim.drop(s, trace=False)
        r["ok"] = r["outcome"] == "seated"
    else:
        prefix = "pick_" if where == "station" else "place_"
        x, y, yaw, pitch, roll = (row[prefix+k] for k in
                                ("x_mm", "y_mm", "yaw_deg", "pitch_deg", "roll_deg"))
        if mode == "pickup":
            r = sim.pickup(x, y, yaw, pitch=pitch, roll=roll, t_max=8)
        else:
            fl = g.Flight(tries=2, unload_s=.5, gate=0. if mode == "stall" else 1.)
            r = sim.place(x, y, yaw, z_bias=row["place_z_mm"], fl=fl,
                          height=22., pitch=pitch, roll=roll)
            r["ok"] = r["outcome"] == "seated" and r["released"]
    return dict(where=where, mode=mode, i=row["i"], **r)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('mode', choices=['free', 'tongs', 'stall'])
    p.add_argument('--n', type=int, choices=range(1, 101), default=5)
    p.add_argument('--seed', type=int, default=249617)
    a = p.parse_args()
    out = ROOT / "runs" / f"gripper-review-{a.mode}-{datetime.now(timezone.utc):%Y%m%dT%H%M%S%fZ}"
    out.mkdir(parents=True)
    t = time.monotonic()
    rows, summary = [], {}
    print(out, flush=True)
    with ProcessPoolExecutor(2) as pool, (out/"rows.jsonl").open("x") as f:
        for row in pool.map(job, tasks(a.n, a.seed, a.mode)):
            rows.append(row)
            print(json.dumps(row, default=float, allow_nan=False), file=f, flush=True)
            if len(rows) % a.n == 0:
                print(len(rows), round(time.monotonic()-t, 1), flush=True)
    for key in ("station", *LAYOUTS):
        batch = [r for r in rows if r["where"] == key]
        if batch:
            k = sum(r["ok"] for r in batch)
            summary[key] = dict(ok=k, n=len(batch), wilson95=interval(k, len(batch)),
                                first=sum(r["ok"] and r.get("tries",1)==1 and
                                          r.get("back_offs",0)==0 and r.get("landings",1)==1
                                          for r in batch))
    res = dict(label="simulated, uncalibrated contact", options=vars(a), mu=.35,
               summary=summary, rows=rows, elapsed_s=time.monotonic()-t)
    (out / f"{a.mode}.json").write_text(json.dumps(res, default=float, indent=1, allow_nan=False))
    print(summary)


if __name__ == "__main__":
    main()
