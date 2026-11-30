"""The verifier (#165): every number a designer claims is rerun, not taken on trust.

A claim (``claim.json``) lists numbers as {what, path, value}, where ``path`` names the number in the
verifier's own measurement (dotted keys, for example ``z_quarters.corbel_reach`` or
``gate.overhang_n``). ``measure_radius`` measures the candidate itself (the drop cache only reads
drops the engine simulated for the same geometry), and ``compare`` checks each claim against it. A
number the measurement does not have is a mismatch.
"""
import json
import math
from pathlib import Path
import time

from brixzle.director.run import write_json


def lookup(obj, path):
    for key in path.split("."):
        if isinstance(obj, dict) and key in obj:
            obj = obj[key]
        else:
            return None
    return obj


def _same(a, b, tol):
    if isinstance(a, (int, float)) and isinstance(b, (int, float)) and not isinstance(a, bool):
        return math.isclose(float(a), float(b), rel_tol=0.0, abs_tol=tol)
    return a == b


def compare(claim, measured, tol=1e-6):
    rows = []
    for n in claim.get("numbers", []):
        m = lookup(measured, n["path"])
        rows.append({**n, "measured": m, "match": m is not None and _same(n["value"], m, tol)})
    bad = sum(not r["match"] for r in rows)
    return {"ok": bad == 0, "mismatches": bad, "numbers": rows}


# --- the error-radius stage (#206) ---


def _part(path, fn):
    """Read a saved part of a measurement, or compute and save it (a cut-off step resumes here)."""
    path = Path(path)
    if path.exists():
        return json.loads(path.read_text())
    from brixzle.tools import core as TC
    rec = TC._finite(fn())
    write_json(path, rec)
    return rec


STAGES = ("check", "gate", "screen", "grid")  # cheapest first; ``until`` names the last one to run (#221)


def measure_radius(spec, out_dir, grid_settings=None, build_settings=None, workers=None, until="grid"):
    """The candidate's measurement for the error-radius goal (#206; the grid since #208; scored as Z on
    four quarters since #222; in stages since #221), cheapest first, up to ``until``:

    1. ``check``: the family contract and rule margins (``check_family``), and the gripper interface
       (``engine/gripper_spec.target_check``), reported but not enforced while R10 is deferred;
    2. ``gate``: the MVP build with ideal placement, a stack of 3 and an overhang of at least 3;
    3. ``screen``: the quarter screen (``engine/quick_check.quarter_screen``), all 40 random drops in
       the 16 mm disc on the stack and overhangs 1-3, with no early stop (#221); fewer than 32
       seated is the violation ``screen``. ``screen_z`` is its Z;
    4. ``grid``: the grid score (``engine/gridscore.grid_search``) on the four quarters, run whether
       or not the screen passed (the round loop grids its winners, #221): ``z``, the mean of each
       quarter's Z in the 16 mm disc, ``z_quarters``, ``z_rings`` (Z16, Z28, Z40), ``green_mm`` as a
       diagnostic, the jam analysis (``grid/jams.json``) and one map per placement;
    5. ``builds``: only with ``until="grid"`` and ``build_settings`` (finalists, #222): the noisy tower
       and corbel at a fixed 16 mm of error, only for a brick that passed the gate.

    ``z`` is the grid's Z once gridded, else the screen's. A brick that fails the check or the gate
    stops there. Each part is saved as it finishes (``check.json``, ``gate.json``, ``screen.json``,
    ``grid/grid.json``, ``builds.json``), and ``measured.json`` records the last stage run
    (``until``): asking again for that stage or an earlier one returns it, and a later one resumes
    from the saved parts. Every result is simulated, uncalibrated contact."""
    from brixzle.tools import check_family as CF
    from brixzle.engine import gridscore as GS
    from brixzle.engine import gripper_spec as GSP
    from brixzle.engine import quick_check as QC
    from brixzle.engine import radius as RA
    from brixzle.engine import structure_gate as SG
    from brixzle.requirements import deferred_ids
    from brixzle.tools import core as TC

    if until not in STAGES:
        raise ValueError(f"until must be one of {STAGES}, got {until!r}")
    out_dir = Path(out_dir)
    done = out_dir / "measured.json"
    if done.exists():
        prev = json.loads(done.read_text())
        if STAGES.index(prev.get("until", "grid")) >= STAGES.index(until):
            return prev
    out_dir.mkdir(parents=True, exist_ok=True)
    TC.cache_on()
    t0 = time.time()
    gs = grid_settings or GS.GridSettings()
    bs = build_settings  # None: no noisy builds (#222)
    root, module = TC._root_module(spec)
    seconds = {}
    want = STAGES.index(until)

    def timed(name, fn):
        def run():
            t = time.time()
            rec = fn()
            seconds[name] = round(time.time() - t, 1)
            return rec
        return run

    def check():
        chk = CF.check_in_subprocess(root, module)
        rec = {k: chk.get(k) for k in ("ok", "violations", "mass_g", "error", "size_mm") if k in chk}
        rec["broken"] = sorted({b for part in (chk.get("parts") or {}).values() for b in part.get("broken", [])})
        if chk.get("ok") or not chk.get("violations"):
            try:
                fam = TC.load(spec)
                rec["gripper"] = GSP.target_check(fam, fam.defaults)
            except Exception as e:  # a family that cannot even be loaded has failed the check already
                rec["gripper"] = {"violations": [f"{type(e).__name__}: {e}"[:300]]}
        return rec

    measured = {"stage": "radius", "score": "grid", "label": RA.LABEL, "spec": spec}
    measured["check_family"] = _part(out_dir / "check.json", timed("check", check))
    violations = []
    if measured["check_family"].get("ok") is not True:
        violations.append("check_family")
    if "R10" not in deferred_ids() and (measured["check_family"].get("gripper") or {}).get("violations"):
        violations.append("gripper_interface")  # R10 deferred since 2026-11-29: reported in check.json only
    reached = "check"
    if "check_family" not in violations and want >= STAGES.index("gate"):
        fam = TC.load(spec)
        p = fam.defaults

        def gate():
            g = SG.run_gate(fam, p, SG.MVP, runs=str(out_dir / "runs"), workers=workers)
            return {k: g[k] for k in ("passed", "overhang_n", "builds", "seconds", "run")}

        measured["gate"] = _part(out_dir / "gate.json", timed("gate", gate))
        reached = "gate"
        if not measured["gate"].get("passed"):
            violations.append("mvp_gate")
        elif want >= STAGES.index("screen"):
            measured["screen"] = _part(out_dir / "screen.json", timed("screen", lambda: QC.quarter_screen(
                fam, p, early_stop=False)))
            reached = "screen"
            if not measured["screen"].get("passed"):
                violations.append("screen")
            if want >= STAGES.index("grid"):
                measured["grid"] = _part(out_dir / "grid" / "grid.json", timed("grid", lambda: GS.write_grid(
                    GS.grid_search(fam, p, gs, workers=workers), out_dir / "grid", getattr(fam, "name", None))))
                reached = "grid"
                if measured["grid"].get("error"):
                    violations.append("placements")
                if bs is not None:
                    measured["builds"] = _part(out_dir / "builds.json", timed("builds", lambda: RA.noisy_builds(
                        fam, p, None, bs, workers=workers)))
    g = measured.get("grid") or {}
    b = measured.get("builds") or {}
    greens = {pl: v["green_mm"] for pl, v in (g.get("placements") or {}).items()}
    order = sorted(greens.values())
    sc = measured.get("screen") or {}
    z = g.get("z") if g else sc.get("z")  # the grid's Z once gridded, else the screen's
    measured.update(z=z, screen_z=sc.get("z"), screen_passed=bool(sc.get("passed")),
                    z_quarters=g.get("z_quarters") or {}, z_rings=g.get("z_rings") or {},
                    green_mm=g.get("green_mm", 0.0), floor_passed=bool(g.get("floor_passed")),
                    weakest=g.get("weakest"), green_by_placement=greens,
                    second_mm=order[1] if len(order) > 1 else (order[0] if order else 0.0),
                    build_radius_mm=b.get("radius_mm"), maps=g.get("maps", []), jams=g.get("jams_file"),
                    overhang_steps=b.get("overhang_steps", 0.0), stack_courses=b.get("stack_courses", 0.0),
                    violations=violations, until=until, reached=reached, stage_seconds=seconds,
                    seconds=round(time.time() - t0, 1))
    write_json(done, measured)
    return measured


def refusal(measured):
    """Why a candidate did not pass the rules and the MVP gate, in words a designer can act on (#221);
    "" if it passed both."""
    out = []
    chk = measured.get("check_family") or {}
    if chk.get("ok") is not True:
        if chk.get("error"):
            out.append(f"check_family error: {chk['error']}")
        for v in chk.get("violations") or []:
            out.append(f"contract: {v}")
        if chk.get("broken"):
            out.append(f"broken rule margins (negative): {', '.join(chk['broken'])}")
        if not out:
            out.append("check_family did not pass")
    gate = measured.get("gate")
    if gate is not None and not gate.get("passed"):
        out.append(f"MVP gate failed: overhang {gate.get('overhang_n')} of the 3 needed, with a stack of 3 "
                   f"(ideal placement, free drop; builds in {gate.get('run')})")
    return "\n".join(f"- {line}" for line in out)
