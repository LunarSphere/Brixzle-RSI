"""python -m brixzle.director <step> ... : the deterministic steps of the self-steering loop (#165).

    init      --run DIR --goal TEXT [--baseline none|<spec>] [--iterations N] [--minutes M] [--deny-read P,..]
              [--checkpoints 3,6]
    status    --run DIR                       next step, budget used, archive
    baseline  --run DIR                       score the baseline (registry family) and seed the archive;
                                              with --baseline none the run starts from scratch
    check     --run DIR --iter N               the candidate changed only what its brief allows
    verify    --run DIR --iter N [--until gate|screen|grid]
                                               measure the candidate up to a stage, compare its claim; a gridded
                                               design is offered to the archive (#221)
    decide    --run DIR --iter N               validate and log iter-NN/decision.json
    log       --run DIR --iter N               add a measured design to the run's record and the library (#221)
    overlap   --run DIR --iters A,B,.. --out F the 3D overlap of the seated bricks, pairwise (#221; reported only)
    approve   --run DIR --round N [--note T]   let a checkpointed round start (#221)
    guard     --run DIR                        the tracked tree is unchanged since the run began
    finish    --run DIR [--reason TEXT]

Each prints one JSON object. Exit status 1 means the step refused (the JSON says why).
"""
import argparse
import json
from pathlib import Path
import sys
import time

from brixzle.director import archive as AR
from brixzle.director import change as CH
from brixzle.director import decide as DE
from brixzle.director import guard as GU
from brixzle.director import run as RN
from brixzle.director import verify as VE


def iter_dir(run, n):
    return Path(run) / f"iter-{int(n):02d}"


def candidate(run, n):
    """(module dir, '<root>:<module>') of iteration n's candidate: the one package in iter-NN/."""
    d = iter_dir(run, n)
    seed = RN.read_json(d / "brief.json", {}).get("seed")
    if seed:  # a registry family in a round-1 slot, measured as it is (#221)
        return None, seed
    pkgs = [p for p in d.iterdir() if p.is_dir() and (p / "family.py").exists()]
    if len(pkgs) != 1:
        raise CandidateError(f"{d} must hold exactly one package with a family.py, found {sorted(p.name for p in pkgs)}: "
                             "keep only the candidate there and move drafts into a folder without a family.py")
    return pkgs[0], f"{d}:{pkgs[0].name}"


def parent_file(run, n):
    brief = RN.read_json(iter_dir(run, n) / "brief.json", {})
    parent = brief.get("parent")
    if parent and ":" in parent:
        root, module = parent.rsplit(":", 1)
        return Path(root) / module / "family.py"
    if parent:
        from brixzle.families import registry
        return registry.source(parent)[1]
    return None


def budget_state(run):
    """The run's budget (#221): iterations are designs that passed the screen, rounds are finished
    rounds, and the wall clock is a safety limit; the round caps are in the goal's settings."""
    from datetime import datetime
    from brixzle.director import rounds as RD

    run = Path(run)
    goal = RN.read_json(run / "goal.json")
    settings = {**RD.DEFAULTS, **(goal.get("settings") or {})}
    passed = sum(1 for d in run.glob("iter-*")
                 if (RN.read_json(d / "verified.json") or {}).get("measured", {}).get("screen_passed"))
    rounds = sum(1 for d in run.glob("round-*.json") if RN.read_json(d, {}).get("status") == "done")
    started = goal["history"][0]["time"]
    minutes = (datetime.fromisoformat(RN.now()) - datetime.fromisoformat(started)).total_seconds() / 60
    max_minutes = (goal.get("budget") or {}).get("wall_clock_min")
    return {"iterations": passed, "max_iterations": settings["max_iterations"], "rounds": rounds,
            "max_rounds": settings["max_rounds"], "minutes": round(minutes, 1), "max_minutes": max_minutes,
            "exhausted": bool(max_minutes) and minutes >= max_minutes}


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m brixzle.director")
    ap.add_argument("step", choices=("init", "status", "baseline", "check", "verify", "decide", "log", "overlap",
                                     "approve", "guard", "finish"))
    ap.add_argument("--until", default="grid", choices=VE.STAGES)
    ap.add_argument("--iters", default="")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--round", type=int)
    ap.add_argument("--note", default="")
    ap.add_argument("--run", required=True)
    ap.add_argument("--iter", type=int)
    ap.add_argument("--goal")
    ap.add_argument("--baseline", help="a registry family, or none (the default)")
    ap.add_argument("--iterations", type=int, default=8)
    ap.add_argument("--minutes", type=float, default=240)
    ap.add_argument("--deny-read", default="")
    ap.add_argument("--checkpoints", default="")
    ap.add_argument("--reason", default="")
    ap.add_argument("--settings", type=Path, help="goal settings JSON for init")
    a = ap.parse_args(argv)
    run = Path(a.run).resolve()
    try:
        out, ok = _step(a, run)
    except CandidateError as e:  # a reason the designer can act on, not a traceback (#221)
        out, ok = {"ok": False, "reason": str(e)}, False
    print(json.dumps(out, indent=1, default=str))
    return 0 if ok else 1


class CandidateError(ValueError):
    """The iteration folder does not hold one candidate the steps can read."""


def _step(a, run):
    out, ok = {}, True
    if a.step == "init":
        r = RN.init_run(run, a.goal, a.baseline, budget={"iterations": a.iterations, "wall_clock_min": a.minutes},
                        settings=json.loads(a.settings.read_text()) if a.settings else None,
                        deny_read=[d for d in a.deny_read.split(",") if d],
                        human_checkpoints=[int(c) for c in a.checkpoints.split(",") if c])
        out = {"run": str(r), "next": RN.read_json(r / "next.json")}
    elif a.step == "status":
        out = {"next": RN.read_json(run / "next.json"), "budget": budget_state(run),
               "archive": [m["name"] for m in RN.read_json(run / "archive.json")["members"]],
               "tracked_changes": GU.changed_tracked(run)}
    elif a.step == "baseline":
        goal = RN.read_json(run / "goal.json")
        d = run / "baseline"
        if (d / "verified.json").exists():
            out = RN.read_json(d / "verified.json")["offer"]
        elif not RN.has_baseline(goal):  # from scratch (#206): nothing to score, the archive starts empty
            d.mkdir(exist_ok=True)
            out = {"kept": False, "reason": "no baseline: the run starts from scratch", "replaced": []}
            RN.write_json(d / "verified.json", {"measured": None, "claim": None, "offer": out})
        else:
            m = _measure(run, goal["baseline"], d)
            out = _offer(run, {**_archive_terms(m), "violations": m["violations"],
                               "name": f"baseline:{goal['baseline']}", "spec": goal["baseline"]})
            RN.write_json(d / "verified.json", {"measured": m, "claim": None, "offer": out})
    elif a.step == "check":
        pkg, spec = candidate(run, a.iter)
        brief = RN.read_json(iter_dir(run, a.iter) / "brief.json", {})
        pf = parent_file(run, a.iter)
        if pkg is None:  # a seed: a registry family, unchanged
            out = {"ok": True, "changed": [], "reason": "a seed, measured as it is"}
        elif pf is None:  # a new family: nothing to freeze
            out = {"ok": True, "changed": ["new family"], "reason": "no parent"}
        else:
            out = CH.check(pf, pkg / "family.py", brief.get("may_change", []))
        RN.write_json(iter_dir(run, a.iter) / "change.json", out)
        ok = out["ok"]
    elif a.step == "verify":
        d = iter_dir(run, a.iter)
        pkg, spec = candidate(run, a.iter)
        v = RN.read_json(d / "verified.json")
        if v and VE.STAGES.index(v["measured"].get("until", "grid")) >= VE.STAGES.index(a.until):
            m = v["measured"]  # already measured this far: never re-run
        else:
            claim = RN.read_json(d / "claim.json", {"numbers": []})
            m = _measure(run, spec, d, a.until)
            offer = None
            if m.get("grid"):  # only a gridded design has the Z the archive keeps
                offer = _offer(run, {**_archive_terms(m), "violations": m["violations"],
                                     "name": f"iter-{a.iter:02d}:{pkg.name if pkg else spec}", "spec": spec})
            v = {"measured": m, "claim": VE.compare(claim, m) if a.until == "grid" else None, "offer": offer}
            RN.write_json(d / "verified.json", v)
        out = {"spec": spec, "reached": m.get("reached"), "violations": m.get("violations"),
               "refusal": VE.refusal(m), "screen_passed": m.get("screen_passed"), "screen_z": m.get("screen_z"),
               "screen": {k: (m.get("screen") or {}).get(k) for k in ("seated", "outcomes", "dropped")},
               "gridded": bool(m.get("grid")), "z": m.get("z"), "z_rings": m.get("z_rings"),
               "claim": v.get("claim"), "offer": v.get("offer"), "seconds": m.get("seconds")}
        ok = not out["refusal"]
    elif a.step == "decide":
        d = iter_dir(run, a.iter)
        out = DE.record(run, RN.read_json(d / "decision.json"))
        ok = out["ok"]
    elif a.step == "log":
        line = DE.log_design(run, a.iter)
        out, ok = {"logged": line is not None}, True
    elif a.step == "overlap":
        from brixzle.director import novelty as NV
        iters = [int(x) for x in a.iters.split(",") if x]
        specs = {n: candidate(run, n)[1] for n in iters}
        pairs = NV.overlaps(specs)
        out = {"pairs": [[a_, b_, v_] for (a_, b_), v_ in pairs]}
        if a.out:
            RN.write_json(a.out, out)
    elif a.step == "approve":
        d = run / f"round-{a.round:02d}"
        d.mkdir(parents=True, exist_ok=True)
        RN.write_json(d / "approved.json", {"round": a.round, "note": a.note, "time": RN.now()})
        out = {"approved": a.round, "note": a.note}
    elif a.step == "guard":
        ch = GU.changed_tracked(run)
        out, ok = {"tracked_changes": ch, "ok": not ch}, not ch
    elif a.step == "finish":
        out = RN.finish(run, reason=a.reason)
    return out, ok


def _measure(run, spec, directory, until="grid"):
    """The error-radius goal's measurement (#206, Z on four quarters since #222): the only goal."""
    from brixzle.engine import gridscore as GS
    from brixzle.engine import radius as RA

    settings = RN.read_json(run / "goal.json")["settings"]
    gs = GS.GridSettings(**{k: tuple(v) if isinstance(v, list) else v for k, v in (settings.get("grid") or {}).items()})
    # the noisy builds are for finalists (#222): only when the campaign turns them on
    bs = RA.BuildSettings(**(settings.get("builds") or {})) if settings.get("run_builds") else None
    return VE.measure_radius(spec, directory / "measured", gs, bs, until=until)


def _archive_terms(measured):
    return {k: measured.get(k) for k in ("z", "z_quarters", "green_mm", "second_mm", "green_by_placement", "floor_passed",
                                         "weakest", "z_rings", "overhang_steps", "stack_courses", "build_radius_mm")}


def _offer(run, rec):
    path = Path(run) / "archive.json"
    data = RN.read_json(path, {"members": [], "offers": []})
    offers = data.setdefault("offers", [])
    for previous in offers:
        if previous["name"] == rec["name"]:
            return {key: saved for key, saved in previous.items() if key not in {"name", "time"}}
    arc = AR.BandArchive(data["members"])
    res = arc.offer(rec)
    data["members"] = arc.members
    offers.append({"name": rec["name"], **res, "time": RN.now()})
    RN.write_json(path, data)
    return res


if __name__ == "__main__":
    sys.exit(main())
