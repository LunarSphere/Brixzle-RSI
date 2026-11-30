"""The round loop's rules (#221): best of 5, then 3 revisions of the winner, repeated.

    Round 1:   ``candidates`` new designs, each from its own director brief (a distinct mechanism)
    Round 2+:  the champion and ``candidates - 1`` new designs
    each new design is reworked until the rules and the MVP gate pass (``attempts``), then screened
    with all 40 drops; the candidates are ranked (``rank``), the winner is gridded, and it gets
    ``revisions`` one-change revisions, each screened and gridded. The champion is the best of the
    winner and its revisions (``champion``). The run stops at Z = 1 on the grid, after
    ``max_iterations`` designs that passed the screen, or after ``max_rounds`` rounds (``stop_reason``).

Ranking compares the best measurement two designs share: passing the screen first; two gridded
designs by grid Z (``archive.better``: Z16, then within 0.02 Z28, then Z40); otherwise by the
screen's Z over all 40 drops; then more seated, then fewer jams; a full tie keeps the earlier
design. Every result is simulated, uncalibrated contact.
"""
from functools import cmp_to_key
import json
from pathlib import Path

from brixzle.director import archive as AR

DEFAULTS = {"candidates": 5, "revisions": 3, "attempts": 5, "max_rounds": 6, "max_iterations": 12,
            "seeds": [], "designer_workers": 2}
MAX_UNITS = 3
Z_ONE = 1.0 - 1e-9


def record(n, out):
    """The ranking record of iteration ``n`` from verify's output (or its ``measured``)."""
    sc = out.get("screen") or {}
    outcomes = sc.get("outcomes") or {}
    return {"iteration": int(n), "spec": out.get("spec"), "screen_passed": bool(out.get("screen_passed")),
            "screen_z": out.get("screen_z"), "seated": int(sc.get("seated") or 0),
            "jammed": int(outcomes.get("jammed") or 0), "gridded": bool(out.get("gridded")),
            "z": out.get("z"), "z_rings": out.get("z_rings") or {}, "z_nominal": out.get("z_nominal"),
            "z_corner": out.get("z_corner"), "violations": list(out.get("violations") or [])}


def _num(v, default=-2.0):
    return default if v is None else float(v)


def _cmp(a, b):
    """-1 if ``a`` ranks above ``b``."""
    if a["screen_passed"] != b["screen_passed"]:
        return -1 if a["screen_passed"] else 1
    if a["gridded"] and b["gridded"] and a.get("z") is not None and b.get("z") is not None:
        if AR.better(a, b):
            return -1
        if AR.better(b, a):
            return 1
    for key, sign in (("screen_z", 1), ("seated", 1), ("jammed", -1)):
        x, y = _num(a.get(key)), _num(b.get(key))
        if abs(x - y) > 1e-9:
            return -1 if (x - y) * sign > 0 else 1
    return -1 if a["iteration"] < b["iteration"] else (1 if a["iteration"] > b["iteration"] else 0)


def rank(records):
    """The records best first."""
    return sorted(records, key=cmp_to_key(_cmp))


def champion(winner, revisions):
    """The best of the round's winner and its revisions."""
    return rank([winner, *revisions])[0]


def iterations(records):
    """An iteration is a design that passed the screen (maintainer, 2026-11-30)."""
    return sum(1 for r in records if r["screen_passed"])


def stop_reason(records, rounds_done, settings):
    """Why the run stops now, or "": Z = 1 on the grid, the iteration cap, or the round cap."""
    s = {**DEFAULTS, **(settings or {})}
    best = [r for r in records if r["gridded"] and _num(r.get("z")) >= Z_ONE]
    if best:
        return f"Z = 1 on the grid (iteration {best[0]['iteration']})"
    if iterations(records) >= s["max_iterations"]:
        return f"{s['max_iterations']} iterations (designs that passed the screen)"
    if rounds_done >= s["max_rounds"]:
        return f"{s['max_rounds']} rounds"
    return ""


def brief_problems(path, count):
    """Why the director's round briefs (``{"briefs": [{"mechanism", "brief"}, ...]}``) are refused, or ""."""
    try:
        briefs = json.loads(Path(path).read_text())["briefs"]
    except (OSError, ValueError, KeyError, TypeError) as e:
        return f"cannot read {path} as {{\"briefs\": [{{\"mechanism\": ..., \"brief\": ...}}, ...]}}: {e}"
    if not isinstance(briefs, list) or len(briefs) != count:
        return f"write exactly {count} briefs, one per new design; got {len(briefs) if isinstance(briefs, list) else briefs!r}"
    names = []
    for k, b in enumerate(briefs):
        if not isinstance(b, dict) or not str(b.get("brief") or "").strip():
            return f"brief {k} needs a brief: what to design and why"
        names.append(" ".join(str(b.get("mechanism") or "").lower().split()))
        if not names[-1]:
            return f"brief {k} needs a mechanism: the capture idea it tries, in a few words"
    if len(set(names)) != len(names):
        return f"the mechanisms must be distinct, one capture idea per design; got {names}"
    return ""


def revision_problems(decision):
    """Why a revision brief (``{"brief", "may_change"}``) is refused, or "": one change of 1 to 3 units."""
    mc = decision.get("may_change") or []
    if not isinstance(mc, list) or not 1 <= len(mc) <= MAX_UNITS:
        return f"may_change must name 1 to {MAX_UNITS} units (one change), got {mc!r}"
    if not str(decision.get("brief") or "").strip():
        return "a revision needs a brief: the one change, the placement it is aimed at and the rule it rests on"
    return ""


def report_md(state, records, overlap=None):
    """``round-RR/report.md``: every candidate's screen and grid Z, the winner, the revisions, the
    champion and the runner-up, the 3D overlap and the times."""
    by = {r["iteration"]: r for r in records}

    def row(n, what):
        r = by.get(n)
        if r is None:
            return f"| iter-{n:02d} | {what} | dropped (did not pass the rules and the gate) | – | – | – |"
        z = f"{r['z']:.3f}" if r["gridded"] and r.get("z") is not None else "–"
        if r["gridded"] and r.get("z_corner") is not None:  # the two maps (#239)
            z += f" ({r['z_nominal']:.3f} / {r['z_corner']:.3f})"
        sz = "–" if r.get("screen_z") is None else f"{r['screen_z']:.3f}"
        return (f"| iter-{n:02d} | {what} | {'passed' if r['screen_passed'] else 'failed'} ({r['seated']}/40) | {sz} | "
                f"{z} | {', '.join(r['violations']) or '–'} |")

    lines = [f"# Round {state['round']}", "", "All numbers are simulated, uncalibrated contact.", "",
             "| design | role | screen | screen Z | grid Z (nominal / corner) | violations |", "|---|---|---|---|---|---|"]
    lines += [row(n, "champion" if n == state.get("carried") else "candidate") for n in state.get("candidates", [])]
    lines += [row(n, f"revision {k + 1}") for k, n in enumerate(state.get("revisions", []))]
    ranking = state.get("ranking", [])
    lines += ["", f"Winner: iter-{state['winner']:02d}." if state.get("winner") is not None else "", ""]
    if len(ranking) > 1:
        lines.append(f"Runner-up: iter-{ranking[1]:02d}.")
    if state.get("champion") is not None:
        lines.append(f"Champion: iter-{state['champion']:02d}.")
    if state.get("first_pass"):
        lines += ["", f"**The champion passed the screen for the first time (iter-{state['champion']:02d}): "
                      "worth a print and a hand drop.**"]
    if overlap:
        lines += ["", "3D overlap (voxel IoU of the seated brick, reported, not enforced):", ""]
        lines += [f"- iter-{int(a):02d} vs iter-{int(b):02d}: {v:.2f}" for (a, b), v in overlap]
    if state.get("seconds"):
        lines += ["", "Wall-clock (s): " + ", ".join(f"{k} {v:g}" for k, v in state["seconds"].items())]
    return "\n".join(line for line in lines if line is not None) + "\n"
