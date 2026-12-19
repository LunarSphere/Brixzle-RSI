import numpy as np
import pytest
from pilot7d import Shoe, rig, run, sample


def test_two_independent_full_residuals():
    rows = list(sample("confirm"))
    assert len(rows) == 100
    for side in ("pick", "place"):
        radial = [np.hypot(p[side + "_x_mm"], p[side + "_y_mm"]) for p in rows]
        assert sum(np.isclose(radial, 20)) == 20
        assert max(radial) <= 20.0001
    assert rows[0]["pick_x_mm"] != rows[0]["place_x_mm"]
    with pytest.raises(ValueError):
        Shoe(spring=-1)


def test_shoe_is_sprung_and_never_steered():
    s = Shoe()
    m = rig(s)[0][0]
    assert m.nu == 0
    assert m.joint("compress").stiffness[0] > 0
    assert m.joint("stroke").limited[0]
    r = run(next(iter(sample("axes"))), s)
    assert r["inputs"]["pick_x_mm"] == 20
    assert r["view"]["approaches"][0]["last_mm"][0] > 18
    assert r["pilot_mm"][1] > 0
    assert r["pilot_touched"]


def test_returns_empty_at_the_previous_relift():
    from pilot7d import variants

    r = run(next(sample("pilot")), *variants()["return"])
    assert r["outcome"] == "pass" and r["log"]["withdraw"]["hang_mm"] > 30


def test_delayed_compression_corrects_forward_error():
    from pilot7d import staged

    p = next(sample("axes"))
    r = run(p, *staged()["glide"])
    assert r["outcome"] == "pass" and not r["forbidden"]
    assert r["inputs"] == p and not r["unstable"]


def test_extended_settle_keeps_the_original_camera_thresholds():
    from pilot7d import progressive

    p = list(sample("pilot"))[12]
    r = run(p, *progressive()["flat"])
    assert r["outcome"] == "pass"
    assert r["log"]["withdraw"]["seat_mm"] <= 1.5
    assert r["inputs"]["duration"] == p["duration"]


def test_follower_has_a_continuous_telescope_and_both_stops():
    from frame7d import assembly, check, guide

    shapes = assembly()
    assert all(s.isValid() and len(s.Solids()) == 1 for s in shapes)
    result = check()
    assert result["overlap_mm3"] < 1e-4
    assert result["moving_g"] < 1.2
    assert result["min_engagement_mm"] > 4
    assert guide().frame


def test_connected_guide_has_solid_contact_pads_and_no_power():
    from frame7d import guide

    m = rig(guide())[0][0]
    assert m.nu == 0 and m.nq == 16
    assert m.geom("pilot_beam").id > 0
    assert m.body("shuttle").mass[0] > 0
    assert m.joint("compress").range[1] == pytest.approx(0.023)


def test_release_screen_respects_stack_and_never_masks_instability():
    from frame7d import guide
    from pilot7d import tuned

    p = next(sample("place"))
    r = run(p, guide(), tuned())
    assert not r["unstable"]
    assert r["inputs"]["place_x_mm"] == 20.0
    assert r["outcome"] == "pass"
    assert r["view"]["approaches"][-1]["last_mm"][0] > 17
    assert r["before_release"]["seat_mm"] < 1.5
    assert r["name"] == "G7D/connected"


def test_spring_and_motion_ranges_fail_closed():
    from pilot7d import Motion

    for values in [
        {"fraction": 1.3},
        {"approach": 2.0, "glide": 4.0},
        {"reverse": 0.031},
    ]:
        with pytest.raises(ValueError):
            Motion(**values)


@pytest.mark.parametrize("stage", ["confirm", "edge"])
def test_archived_trials_match_parameters_and_scores(stage):
    import gzip
    import json
    from dataclasses import asdict

    from frame7d import guide
    from pilot7d import HERE, stats, tuned

    path = HERE / "results" / stage
    with gzip.open(path / "rows.jsonl.gz", "rt") as stream:
        rows = list(map(json.loads, stream))
    assert [r["inputs"] for r in rows] == list(sample(stage))
    saved = json.loads((path / "summary.json").read_text())
    assert not saved["recenter"]
    assert saved["groups"]["shallow"] == {
        "shoe": asdict(guide()),
        "motion": asdict(tuned()),
        **json.loads(json.dumps(stats(rows), allow_nan=False)),
    }
    for r in rows:
        assert r["name"] == "G7D/connected"
        if r["outcome"] == "pass":
            assert not r["forbidden"] and not r["unstable"] and r["pilot_touched"]
            assert r["log"]["withdraw"]["seat_mm"] <= 1.5
