"""Issue #221: ranking a round, choosing the champion, the stop rules and the director's round briefs."""

import json

import pytest

from brixzle.director import rounds as RD


def rec(n, passed=False, screen_z=0.0, seated=20, jammed=5, z=None, rings=None):
    """A candidate's record as the driver builds it from verify's output."""
    gridded = z is not None
    return {"iteration": n, "screen_passed": passed, "screen_z": screen_z, "seated": seated, "jammed": jammed,
            "gridded": gridded, "z": z if gridded else screen_z, "z_rings": rings or ({"16": z, "28": z, "40": z} if gridded else {})}


def order(records):
    return [r["iteration"] for r in RD.rank(records)]


def test_a_design_that_passed_the_screen_beats_every_one_that_did_not():
    assert order([rec(1, screen_z=0.7, z=0.9), rec(2, passed=True, screen_z=0.6, z=0.2)]) == [2, 1]


def test_passers_rank_by_grid_z():
    assert order([rec(1, True, 0.9, z=0.5), rec(2, True, 0.8, z=0.7)]) == [2, 1]


def test_a_grid_tie_goes_to_z28_then_z40():
    a = rec(1, True, z=0.50, rings={"16": 0.50, "28": 0.30, "40": 0.1})
    b = rec(2, True, z=0.51, rings={"16": 0.51, "28": 0.40, "40": 0.1})  # Z16 within 0.02: Z28 decides
    assert order([a, b]) == [2, 1]


def test_with_no_passer_the_screen_z_ranks_then_seated_then_fewer_jams():
    assert order([rec(1, screen_z=-0.2), rec(2, screen_z=0.1), rec(3, screen_z=-0.5)]) == [2, 1, 3]
    assert order([rec(1, screen_z=0.0, seated=10), rec(2, screen_z=0.0, seated=12)]) == [2, 1]
    assert order([rec(1, screen_z=0.0, seated=10, jammed=6), rec(2, screen_z=0.0, seated=10, jammed=2)]) == [2, 1]


def test_two_gridded_designs_that_failed_the_screen_compare_on_the_grid():
    assert order([rec(1, screen_z=0.4, z=-0.2), rec(2, screen_z=0.1, z=0.3)]) == [2, 1]


def test_a_full_tie_keeps_the_earlier_design():
    assert order([rec(4, screen_z=0.0), rec(2, screen_z=0.0)]) == [2, 4]


def test_the_champion_is_the_best_of_the_winner_and_its_revisions():
    winner = rec(3, z=0.1)
    revs = [rec(6, z=0.05), rec(7, z=0.3), rec(8, passed=True, screen_z=0.8, z=0.25)]
    assert RD.champion(winner, revs)["iteration"] == 8  # passing the screen first
    assert RD.champion(winner, [rec(6, z=0.05)])["iteration"] == 3
    assert RD.champion(winner, [])["iteration"] == 3


# --- the stop rules ---


def test_the_run_stops_at_z_1_then_iterations_then_rounds():
    s = {"max_iterations": 12, "max_rounds": 6}
    assert "Z = 1" in RD.stop_reason([rec(1, True, 1.0, z=1.0)], rounds_done=1, settings=s)
    many = [rec(k, True, 0.9, z=0.5) for k in range(12)]
    assert "12 iterations" in RD.stop_reason(many, rounds_done=2, settings=s)
    assert "6 rounds" in RD.stop_reason([rec(1, screen_z=0.1)], rounds_done=6, settings=s)
    assert RD.stop_reason([rec(1, screen_z=0.1)], rounds_done=5, settings=s) == ""


def test_an_iteration_is_a_design_that_passed_the_screen():
    assert RD.iterations([rec(1, True), rec(2), rec(3, True)]) == 2


def test_the_round_settings_have_the_agreed_defaults():
    assert RD.DEFAULTS == {"candidates": 5, "revisions": 3, "attempts": 5, "max_rounds": 6, "max_iterations": 12,
                           "seeds": [], "designer_workers": 2}


# --- the director's round briefs ---


def _briefs(tmp_path, briefs):
    p = tmp_path / "briefs.json"
    p.write_text(json.dumps({"briefs": briefs}))
    return p


def test_round_briefs_need_the_right_count_and_distinct_mechanisms(tmp_path):
    ok = [{"mechanism": f"m{k}", "brief": "b"} for k in range(4)]
    assert RD.brief_problems(_briefs(tmp_path, ok), 4) == ""
    assert "4" in RD.brief_problems(_briefs(tmp_path, ok[:3]), 4)
    dup = ok[:3] + [{"mechanism": " M0 ", "brief": "b"}]
    assert "distinct" in RD.brief_problems(_briefs(tmp_path, dup), 4)
    assert "brief" in RD.brief_problems(_briefs(tmp_path, ok[:3] + [{"mechanism": "m9", "brief": ""}]), 4)
    assert "cannot read" in RD.brief_problems(tmp_path / "missing.json", 4)


def test_a_revision_is_one_change_of_one_to_three_units():
    assert RD.revision_problems({"brief": "lower the lip", "may_change": ["lip_h"]}) == ""
    assert "1 to 3" in RD.revision_problems({"brief": "b", "may_change": []})
    assert "1 to 3" in RD.revision_problems({"brief": "b", "may_change": ["a", "b", "c", "d"]})
    assert "brief" in RD.revision_problems({"may_change": ["a"]})


def test_a_record_comes_from_verify_output():
    out = {"screen_passed": False, "screen_z": -0.1, "z": 0.2, "z_rings": {"16": 0.2}, "gridded": True,
           "screen": {"seated": 14, "outcomes": {"jammed": 9, "fell": 17, "seated": 14}}, "spec": "r/iter-03:x"}
    r = RD.record(3, out)
    assert r == {"iteration": 3, "spec": "r/iter-03:x", "screen_passed": False, "screen_z": -0.1, "seated": 14,
                 "jammed": 9, "gridded": True, "z": 0.2, "z_rings": {"16": 0.2}, "z_nominal": None, "z_corner": None,
                 "violations": []}


# --- the 3D overlap, reported in the round report ---


def test_the_3d_overlap_of_a_brick_with_itself_is_one_and_with_another_less():
    from pathlib import Path
    from brixzle.director import novelty as NV

    root = Path(__file__).parent / "fixtures"
    pairs = dict(NV.overlaps({1: f"{root}:wedge", 2: f"{root}:wedge", 3: f"{root}:pyramid"}))
    assert pairs[(1, 2)] == pytest.approx(1.0)
    assert 0.0 <= pairs[(1, 3)] < 0.9 and set(pairs) == {(1, 2), (1, 3), (2, 3)}
