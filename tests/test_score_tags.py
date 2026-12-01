"""Issue #242: scores are tagged by the rules they were measured under (#239's drop zone or #222), the
round report shows the nominal and corner maps, and the designer has a quick corner check."""
from pathlib import Path

from brixzle.director import library as LB
from brixzle.director import rounds as RD
from brixzle.engine import quick_check as QC
from brixzle.engine import radius as RA

ROOT = Path(__file__).resolve().parents[1]


def _grid(z, corner=None):
    g = {"z": z, "z_quarters": {"full": z}, "z_rings": {"16": z}, "green_mm": 1.0, "weakest": "full",
         "placements": {"full": {"green_mm": 1.0, "rings": {"16": {"Z": z}}}}}
    if corner is not None:
        g.update(z_nominal=z, z_corner=corner, corner={"z": corner})
    return g


def test_an_entry_is_tagged_by_the_score_its_grid_was_measured_under():
    assert LB.RULES == "239"
    assert LB.entry_from("a", "a", "o", _grid(-0.3, corner=-0.35))["rules"] == "239"
    assert LB.entry_from("b", "b", "o", _grid(0.7))["rules"] == "222"


def test_the_index_puts_the_drop_zone_scores_first_and_apart(tmp_path):
    LB.write_entry(tmp_path, LB.entry_from("old", "old", "o", _grid(0.7)), files={})
    LB.write_entry(tmp_path, LB.entry_from("new", "new", "o", _grid(-0.3, corner=-0.35)), files={})
    index = (tmp_path / "INDEX.md").read_text()
    assert index.index("[new](new/card.md)") < index.index("[old](old/card.md)")  # though -0.3 < 0.7
    assert "#239" in index and "not comparable" in index


def test_a_design_record_is_judged_under_the_drop_zone():
    from brixzle.director import decide as DE

    assert DE.RULES_VERSION == "239"


def test_verify_summary_carries_the_nominal_and_corner_z(tmp_path, monkeypatch):
    from brixzle.director import __main__ as DM

    src = (ROOT / "src/brixzle/director/__main__.py").read_text()
    assert '"z_nominal": m.get("z_nominal")' in src and '"z_corner": m.get("z_corner")' in src
    r = RD.record(1, {"gridded": True, "z": -0.32, "z_nominal": -0.3, "z_corner": -0.35, "screen": {}})
    table = RD.report_md({"round": 1, "candidates": [1]}, [r])
    assert "-0.320 (-0.300 / -0.350)" in table
    assert DM  # imported


def test_the_corner_check_drops_key_points_at_both_releases():
    seen = []
    assert set(QC.corner_check(None, None, drop=lambda pose: "seated")["releases"]) == {"corner"}  # the default
    res = QC.corner_check(None, None, drop=lambda pose: seen.append(pose) or "seated", releases=("nominal", "corner"))
    assert res["seconds"] >= 0 and set(res["releases"]) == {"nominal", "corner"}
    assert len(seen) == 2 * len(RA.QUARTERS) * len(QC.KEY_POINTS)
    corner = [p for p in seen if p["z"] == RA.release("corner")["z"]]
    assert corner and all(p["t"] == RA.TILT_MAX_DEG and p["yaw"] == RA.YAW_MAX_DEG for p in corner)
    assert {(p["x"], p["y"]) for p in seen} == set(QC.KEY_POINTS)
    assert res["releases"]["corner"]["full"]["seated"] == len(QC.KEY_POINTS)


def test_the_designer_is_told_about_the_corner_check_and_not_to_read_the_engine():
    text = (ROOT / ".claude/agents/rsi-designer.md").read_text()
    assert "quick_check --corner" in text and "engine's source" in text
