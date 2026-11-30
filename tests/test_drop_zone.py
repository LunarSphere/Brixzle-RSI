"""Issue #239: the drop-zone error model. The drone aims at the centre of a drop zone and drops; it may be
off by up to 40 mm in x, y or height, tilted up to 5 deg and yawed up to 5 deg (maintainer, 2026-11-30)."""
import dataclasses
import math
from pathlib import Path

import pytest

from brixzle.engine import gridscore as GS
from brixzle.engine import quick_check as QC
from brixzle.engine import radius as RA
from brixzle.engine import zscore as ZS
from brixzle.engine.sim import trials as T

ROOT = Path(__file__).resolve().parents[1]


def test_the_aim_is_the_centre_and_a_drop_carries_its_tilt_and_yaw():
    from brixzle.engine import structure_gate as SG

    cfg = RA._ideal_cfg()
    assert cfg.error.aim_bias == 0.0 and SG._cfg(SG.MVP).error.aim_bias == 0.0  # the score and the gate
    assert cfg.held is False
    s = ZS._sample(cfg, {"x": 1.0, "y": -2.0, "z": 3.0, "t": 4.0, "roll": -1.5, "yaw": 2.5})
    assert (s["dx"], s["dy"], s["aim"]) == (1.0, -2.0, 0.0)
    assert (s["pitch"], s["roll"], s["yaw"]) == (4.0, -1.5, 2.5)
    assert s["clear"] == pytest.approx(T.ErrorModel().clearance[0] + 3.0)
    assert ZS._sample(cfg, {"x": 0.0, "y": 0.0, "z": 0.0, "t": 0.0})["roll"] == 0.0


def test_the_drop_zone_bounds():
    assert RA.CLEAR_MIN_MM == T.ErrorModel().clearance[0] == 5.0
    assert (RA.HEIGHT_MAX_MM, RA.TILT_MAX_DEG, RA.YAW_MAX_DEG) == (40.0, 5.0, 5.0)
    nominal, corner = RA.release("nominal"), RA.release("corner")
    assert nominal == {"z": pytest.approx(6.21, abs=0.01), "t": 0.0, "roll": 0.0, "yaw": 0.0}  # 11.2 mm clear
    assert corner == {"z": 35.0, "t": 5.0, "roll": 0.0, "yaw": 5.0}  # 40 mm clear
    with pytest.raises(ValueError):
        RA.release("held")


def test_the_corner_pitch_drops_the_reaching_end():
    """The corbel placements reach toward +x (trials._EDGE_LAYOUTS), and a positive pitch about +y
    turns +x downward (trials.release_pose: Rotation.from_euler('xyz', [roll, pitch, yaw]))."""
    from scipy.spatial.transform import Rotation

    tip = Rotation.from_euler("xyz", [0.0, RA.release("corner")["t"], 0.0], degrees=True).apply([1.0, 0.0, 0.0])
    assert tip[2] < 0
    for case in ("plus_anchored", "plus_cantilever", "plus_cantilever3"):
        placed, target, _ = T._EDGE_LAYOUTS[case]
        assert target.i0 > max(b.i0 for b in placed if b.course == target.course - 1)


def test_the_screen_samples_the_whole_drop_zone():
    poses = QC.quarter_poses(seed=3)
    assert poses == QC.quarter_poses(seed=3) and poses != QC.quarter_poses(seed=4)
    assert len(poses) == 40 and [p["placement"] for p in poses[:4]] == list(RA.QUARTERS)
    for p in poses:
        assert math.hypot(p["x"], p["y"]) <= QC.SCREEN_RADIUS_MM + 1e-9
        assert 0.0 <= p["z"] <= RA.HEIGHT_MAX_MM - RA.CLEAR_MIN_MM
        assert math.hypot(p["t"], p["roll"]) <= RA.TILT_MAX_DEG + 1e-9 and abs(p["yaw"]) <= RA.YAW_MAX_DEG
    span = lambda k: max(p[k] for p in poses) - min(p[k] for p in poses)  # noqa: E731
    assert span("z") > 20 and span("yaw") > 6 and max(math.hypot(p["t"], p["roll"]) for p in poses) > 3


def test_the_screen_drops_each_pose_as_sampled():
    seen = []
    res = QC.quarter_screen(None, None, seed=1, drop=lambda k, pose: seen.append(pose) or "seated", early_stop=False)
    assert res["passed"] and len(seen) == 40 and seen == QC.quarter_poses(seed=1)
    assert {"z", "t", "roll", "yaw"} <= set(res["drops"][0])


def test_the_grid_has_no_held_release_and_two_maps():
    assert "held" not in {f.name for f in dataclasses.fields(GS.GridSettings)}
    assert GS.GridSettings().maps == ("nominal", "corner")
    with pytest.raises(ValueError):
        GS.GridSettings(maps=("nominal", "sideways"))


def _fake(z, ring28, quarters):
    return {"z": z, "z_rings": {"16": z, "28": ring28, "40": ring28}, "z_quarters": quarters, "green_mm": 3.0,
            "weakest": "full", "order": ["full"], "placements": {"full": {"green_mm": 3.0}}, "drops": 10,
            "rounds": [], "drops_rows": [{"slice": "full"}], "jams": None, "settings": {}, "seconds": 1.0,
            "release_z_mm": 0.0}


def test_the_score_is_the_mean_of_the_nominal_and_corner_maps():
    nominal = _fake(0.6, 0.2, {"full": 1.0, "corbel_reach": 0.2})
    corner = _fake(0.2, -0.2, {"full": 0.6, "corbel_reach": -0.2})
    out = GS.combine_maps(nominal, corner)
    assert out["z"] == pytest.approx(0.4) and out["z_nominal"] == 0.6 and out["z_corner"] == 0.2
    assert out["z_rings"]["28"] == pytest.approx(0.0)
    assert out["z_quarters"] == pytest.approx({"full": 0.8, "corbel_reach": 0.0})
    assert out["corner"]["z"] == 0.2 and "drops_rows" not in out["corner"]
    assert out["corner_drops_rows"] == [{"slice": "full"}] and out["drops"] == 20


def test_the_rules_and_docs_name_the_drop_zone_not_the_old_aim():
    rules = (ROOT / "src/brixzle/rules/design_rules.md").read_text()
    assert "## DR20." not in rules and "target box" not in rules and "held release" not in rules.lower()
    req = (ROOT / "docs/requirements.md").read_text()
    assert "stops at the 9th failure" not in req and "5° tilt" in req and "40 mm" in req
    for f in ("docs/campaign-206-goal.txt", ".claude/agents/rsi-designer.md"):
        assert "tilt" in (ROOT / f).read_text(), f


def test_the_corner_map_skips_the_jam_analysis_unless_asked(monkeypatch):
    seen = []

    def one(family, p, s, release, workers=None, noise=True, jams=True):
        seen.append((release, jams))
        return _fake(0.5, 0.0, {"full": 0.5})

    monkeypatch.setattr(GS, "_grid_one", one)

    class Fam:
        pass

    GS.grid_search(Fam(), None, GS.GridSettings())
    GS.grid_search(Fam(), None, GS.GridSettings(corner_jams=True))
    assert seen == [("nominal", True), ("corner", False), ("nominal", True), ("corner", True)]
