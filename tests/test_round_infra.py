"""Issue #221, the pieces under the round loop: the workers cap, the full 40-drop screen, verify in
stages, and refusal reasons that reach the designer."""

import json
from pathlib import Path

import pytest

from brixzle.engine import quick_check as QC


# --- BRIXZLE_WORKERS caps every pool ---


def test_the_cpu_limit_follows_its_environment_variable(monkeypatch):
    import os
    from brixzle.workers import cpu_limit

    monkeypatch.delenv("BRIXZLE_WORKERS", raising=False)
    assert cpu_limit() == (os.cpu_count() or 1)
    monkeypatch.setenv("BRIXZLE_WORKERS", "2")
    assert cpu_limit() == 2
    monkeypatch.setenv("BRIXZLE_WORKERS", "0")
    with pytest.raises(ValueError):
        cpu_limit()


def test_a_drop_pool_is_capped_by_the_limit(monkeypatch):
    from brixzle.engine import box_search as BS
    from wedge.family import FAMILY as WEDGE

    monkeypatch.setenv("BRIXZLE_WORKERS", "2")
    monkeypatch.delenv("BRIXZLE_DROP_CACHE", raising=False)
    from brixzle.engine.sim import trials as T
    pool = BS.DropPool(WEDGE, WEDGE.defaults, T.TrialConfig(), workers=8)
    try:
        assert pool.workers == 2
    finally:
        pool.close()


def test_designers_get_the_workers_cap(tmp_path):
    from brixzle.director import drive as DR

    assert DR.role_env(tmp_path, workers=2)["BRIXZLE_WORKERS"] == "2"
    assert "BRIXZLE_WORKERS" not in DR.role_env(tmp_path) or DR.role_env(tmp_path)["BRIXZLE_WORKERS"] != "2"


# --- the screen can run all 40 drops ---


def _rows(outcomes):
    return [{"outcome": o} for o in outcomes]


def test_the_screen_stops_at_the_ninth_failure_by_default():
    res = QC.tally(_rows(["jammed"] * 40))
    assert res["dropped"] == 9 and res["stopped_early"]


def test_without_early_stop_the_screen_judges_every_drop():
    res = QC.tally(_rows(["jammed"] * 30 + ["seated"] * 10), early_stop=False)
    assert res["dropped"] == 40 and not res["stopped_early"] and res["seated"] == 10 and not res["passed"]
    assert QC.tally(_rows(["seated"] * 32 + ["fell"] * 8), early_stop=False)["passed"]


def test_quarter_screen_passes_early_stop_through():
    outcomes = iter(["jammed"] * 40)
    res = QC.quarter_screen(None, None, drop=lambda k, pl, x, y: next(outcomes), early_stop=False)
    assert res["dropped"] == 40 and res["z"] == -1.0


# --- verify in stages ---


def _fakes(monkeypatch, gate=True, screen=False):
    from brixzle.engine import gridscore as GS
    from brixzle.engine import gripper_spec as GSP
    from brixzle.engine import structure_gate as SG
    from brixzle.tools import check_family as CF
    from brixzle.tools import core as TC

    calls = {"screen": 0, "grid": 0, "early_stop": []}
    monkeypatch.setattr(CF, "check_in_subprocess", lambda root, module: {"ok": True, "violations": [], "mass_g": 9.0})
    monkeypatch.setattr(TC, "load", lambda spec: type("F", (), {"defaults": None, "name": "fake"})())
    monkeypatch.setattr(GSP, "target_check", lambda fam, p: {"violations": []})
    monkeypatch.setattr(SG, "run_gate", lambda *a, **k: {"passed": gate, "overhang_n": 3 if gate else 1, "builds": [],
                                                         "seconds": 1, "run": "r"})

    def screen_fn(fam, p, **k):
        calls["screen"] += 1
        calls["early_stop"].append(k.get("early_stop", True))
        return {"passed": screen, "z": 0.1, "seated": 20, "failed": 20, "dropped": 40, "outcomes": {"jammed": 5}}

    monkeypatch.setattr(QC, "quarter_screen", screen_fn)
    fake = GS.search(lambda pts: ["seated" if abs(x) < 10 else "jammed" for _, x, _ in pts], GS.GridSettings())

    def grid(fam, p, s, workers=None):
        calls["grid"] += 1
        return {**fake, "drops_rows": [], "jams": None}

    monkeypatch.setattr(GS, "grid_search", grid)
    monkeypatch.setattr(GS, "write_grid", lambda res, out, name=None: (Path(out).mkdir(parents=True, exist_ok=True), res)[1])
    return calls


def test_verify_stops_at_the_gate_when_asked(tmp_path, monkeypatch):
    from brixzle.director import verify as VE

    calls = _fakes(monkeypatch)
    m = VE.measure_radius("x:y", tmp_path / "measured", until="gate")
    assert m["until"] == "gate" and "gate" in m and "screen" not in m and calls["screen"] == 0


def test_verify_resumes_from_a_finished_stage_and_runs_the_full_screen(tmp_path, monkeypatch):
    from brixzle.director import verify as VE

    calls = _fakes(monkeypatch)
    VE.measure_radius("x:y", tmp_path / "measured", until="gate")
    m = VE.measure_radius("x:y", tmp_path / "measured", until="screen")
    assert m["until"] == "screen" and calls["screen"] == 1 and calls["early_stop"] == [False]
    assert m["z"] == 0.1 and "screen" in m["violations"] and calls["grid"] == 0
    again = VE.measure_radius("x:y", tmp_path / "measured", until="gate")  # a finished stage is never re-run
    assert again["until"] == "screen" and calls["screen"] == 1


def test_until_grid_grids_a_design_that_failed_the_screen(tmp_path, monkeypatch):
    from brixzle.director import verify as VE

    calls = _fakes(monkeypatch, screen=False)
    m = VE.measure_radius("x:y", tmp_path / "measured", until="grid")
    assert calls["grid"] == 1 and m["grid"] and "screen" in m["violations"]  # still recorded as failing it
    assert m["z"] == m["grid"]["z"] and m["screen_z"] == 0.1


def test_a_refusal_names_what_failed(tmp_path, monkeypatch):
    from brixzle.director import verify as VE

    _fakes(monkeypatch, gate=False)
    m = VE.measure_radius("x:y", tmp_path / "measured", until="gate")
    text = VE.refusal(m)
    assert "MVP gate" in text and "overhang 1" in text


# --- the CLI reports a candidate error as a reason ---


def _run_with_two_packages(tmp_path):
    from brixzle.director import run as RN

    run = tmp_path / "rsi" / "r"  # no init_run: it would lock the real checkout
    d = run / "iter-01"
    for name in ("one", "two"):
        (d / name).mkdir(parents=True)
        (d / name / "family.py").write_text("")
    RN.write_json(d / "brief.json", {"parent": ""})
    return run


@pytest.mark.parametrize("step", ["check", "verify"])
def test_two_packages_are_a_reason_not_a_traceback(tmp_path, capsys, step):
    from brixzle.director.__main__ import main

    run = _run_with_two_packages(tmp_path)
    assert main([step, "--run", str(run), "--iter", "1"]) == 1
    out = json.loads(capsys.readouterr().out)
    assert out["ok"] is False and "one" in out["reason"] and "two" in out["reason"]


def test_the_driver_keeps_stderr_on_a_refusal(tmp_path, monkeypatch):
    import subprocess
    from brixzle.director import drive as DR

    done = subprocess.CompletedProcess([], 1, stdout="", stderr="Traceback ...\nValueError: boom")
    monkeypatch.setattr(DR.subprocess, "run", lambda *a, **k: done)
    d = DR.Driver(tmp_path, checkout=Path("."), roles=DR.load_roles())
    rc, out = d._cli(["check", "--run", str(tmp_path)])
    assert rc == 1 and "boom" in out["stderr"]
