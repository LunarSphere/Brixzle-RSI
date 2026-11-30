"""Issue #235: the noisy builds and the r90 radius search are gone; the MVP gate and the grid stay."""

import inspect
import json
from pathlib import Path

SRC = Path(__file__).resolve().parents[1] / "src" / "brixzle"
GONE = ("noisy_builds", "BuildSettings", "run_builds", "noisy_corbel", "build_radius_mm", "radius_search",
        "RadiusSettings", "overhang_steps", "stack_courses", "replay_failures")


def test_no_noisy_build_or_r90_name_is_left_in_the_source():
    hits = [f"{p.relative_to(SRC)}: {name}" for p in SRC.rglob("*.py") for name in GONE if name in p.read_text()]
    assert hits == []
    assert not (SRC / "engine" / "objective.py").exists()


def test_measure_radius_takes_no_build_settings():
    from brixzle.director import verify as VE

    assert "build_settings" not in inspect.signature(VE.measure_radius).parameters


def test_the_engine_names_the_grid_and_screen_use_stay():
    from brixzle.engine import radius as RA

    assert RA.QUARTERS == ("full", "corbel_reach", "corbel_reach2", "corbel_reach3")
    assert {"full", "corbel_reach3", "plus_bare"} <= set(RA.PLACEMENTS) and RA.LABEL and RA._ideal_cfg(False)


def test_an_old_goal_with_build_settings_is_still_measured(tmp_path, monkeypatch):
    from brixzle.director import __main__ as DM
    from brixzle.director import verify as VE

    (tmp_path / "goal.json").write_text(json.dumps({"settings": {"run_builds": True, "builds": {"builds": 3}, "grid": {}}}))
    seen = {}
    monkeypatch.setattr(VE, "measure_radius", lambda spec, out, gs, until="grid": seen.update(spec=spec, until=until) or {})
    DM._measure(tmp_path, "ab", tmp_path / "iter-01", "screen")
    assert seen == {"spec": "ab", "until": "screen"}


def test_a_new_run_has_no_build_settings(tmp_path):
    from brixzle.director import run as RN

    assert not {"builds", "run_builds"} & set(RN.RADIUS_DEFAULTS)
