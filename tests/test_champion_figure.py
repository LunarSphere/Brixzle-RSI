"""Issue #247: clean_results' figure for a drop-zone champion: the module's front view beside the
overhang maps (nominal and worst-corner rows; stack and overhangs 1-3), with the picked drop videos
numbered on the maps."""
import importlib.util
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("champion_figure", ROOT / "clean_results/scripts/champion_figure.py")
CF = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(CF)


def _cells(outcome_at_aim):
    out = []
    for i in range(-6, 7):
        for j in range(-6, 7):
            out.append({"x_mm": 7.5 * i, "y_mm": 7.5 * j, "size_mm": 7.5,
                        "outcome": outcome_at_aim if (i, j) == (0, 0) else ("seated" if i * i + j * j < 9 else "fell")})
    return out


def _grid():
    pl = {name: {"rings": {"16": {"Z": 0.9}}, "cells": _cells("seated")} for name in CF.PLACEMENTS}
    corner = {name: {"rings": {"16": {"Z": 0.8}}, "cells": _cells("jammed" if name == "corbel_reach" else "seated")}
              for name in CF.PLACEMENTS}
    return {"z": 0.85, "z_nominal": 0.9, "z_corner": 0.8, "placements": pl, "corner": {"placements": corner}}


def _rows():
    rows = []
    for release in ("nominal", "corner"):
        for pl in CF.PLACEMENTS:
            for x in (-30.0, 0.0, 7.5, 30.0):
                jam = release == "corner" and pl == "corbel_reach" and x == 0.0
                rows.append({"slice": pl, "edge_case": pl, "release": release, "x_mm": x, "y_mm": 0.0,
                             "dx_mm": x, "dy_mm": 0.0, "outcome": "jammed" if jam else "seated",
                             "sample": {"dx": x, "dy": 0.0}})
    return rows


def test_picks_cover_the_stack_and_each_overhang_inside_the_disc_and_show_a_jam():
    picks = CF.pick_drops(_rows(), seed=0)
    assert [p["k"] for p in picks] == [1, 2, 3, 4, 5]
    assert {p["slice"] for p in picks} == set(CF.PLACEMENTS)
    assert all(p["x_mm"] ** 2 + p["y_mm"] ** 2 <= CF.DISC_MM ** 2 for p in picks)
    assert any(p["outcome"] == "jammed" for p in picks)
    assert CF.pick_drops(_rows(), seed=0) == picks  # seeded


def test_picks_without_a_jam_fall_back_to_a_seated_drop():
    rows = [r for r in _rows() if r["outcome"] != "jammed"]
    picks = CF.pick_drops(rows, seed=0)
    assert len(picks) == 5 and all(p["outcome"] == "seated" for p in picks)


def test_the_figure_draws_both_releases_for_every_placement(tmp_path):
    out = CF.figure(_grid(), front=None, title="demo", mass_g=12.3, picks=CF.pick_drops(_rows()), out=tmp_path / "f.png")
    assert out.exists() and out.stat().st_size > 10_000
    assert CF.panel_titles(_grid())[("corner", "corbel_reach")].startswith("overhang 1")
