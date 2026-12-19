"""G7B regression tests, including checks on what the controller can observe."""

import numpy as np
import pytest
from design7b import S, G, DESIGN, family, parts, feet, collision, brick


def test_mouth_and_index():
    a, b = DESIGN.slots
    assert a.rear > b.rear >= 10
    assert all(s.offsets(28)[1] <= -1.8 for s in (a, b))
    assert family(DESIGN).lattice(S.P).U_mm == 58
    assert S.P.H0 == 11
    shape = brick(DESIGN)
    assert len(shape.Solids()) == 1 and shape.isValid()
    from scipy.spatial import ConvexHull

    # Compare the wing cuts at the same floor. The inherited convex keel
    # fills shell voids and its proxy volume changes with the heel trim.
    from dataclasses import replace
    from design7b import BASE

    control = replace(DESIGN, slots=BASE.slots)
    before = sum(ConvexHull(q).volume for q in collision(control, S.P, "A"))
    after = sum(ConvexHull(q).volume for q in collision(DESIGN, S.P, "A"))
    assert before - after == pytest.approx(brick(control).Volume() - shape.Volume(), abs=0.1)
    assert abs(shape.BoundingBox().zmin - DESIGN.floor) < 0.001
    assert np.vstack(collision(DESIGN, S.P, "A"))[:, 2].min() == pytest.approx(DESIGN.floor)


def test_fit_and_budget():
    shapes = parts(DESIGN)
    assert all(s.isValid() and len(s.Solids()) == 1 for s, n in shapes.values())
    assert sum(s.Volume() * n for s, n in shapes.values()) * 0.00124 + 0.3 <= 5
    assert min(p.bounds[1] for p in feet(DESIGN, False)) < 32


def test_independent_disturbances():
    from panel7b import samples

    rows = list(samples(40, 100, 701))
    assert len(rows) == 100
    for prefix in ("pick", "place"):
        r = np.array([np.hypot(p[prefix + "_x_mm"], p[prefix + "_y_mm"]) for p in rows])
        assert max(r) <= 40.0001 and sum(np.isclose(r, 40)) == 20
        assert max(abs(p[prefix + "_z_mm"]) for p in rows) > 35
    assert rows[0]["pick_x_mm"] != rows[0]["place_x_mm"]


def test_vision_fails_closed():
    from sight7b import assess

    assert assess([]) != "lift"
    assert assess([None] * 5) != "lift"


def test_lateral_capture_mouth():
    from design7b import FLANK, funnels

    fins = funnels(FLANK)
    assert len(fins) == 2
    assert max(p.bounds[2] for p in fins) >= 70
    assert min(p.bounds[1] for p in fins) > FLANK.floor + 10
    assert parts(FLANK)["fork"][0].isValid()


def test_seat_requires_delayed_view():
    from sight7b import seated

    assert not seated([], np.zeros(3))
    assert not seated([None] * 6, np.zeros(3))
    assert not seated([dict(wing_mm=[58, 0, 0])] * 5, np.zeros(3))
    assert seated([dict(wing_mm=[0.1, 0.2, 0.1])] * 5, np.zeros(3))


def test_passive_carriage_and_combo_have_free_lateral_joints():
    from design7b import FLOAT, COMBO
    from run7b import rig

    for d in (FLOAT, COMBO):
        m = rig(d)[0][0]
        assert m.nq == 16 and m.nu == 0
        assert m.joint("float_x").range[1] == pytest.approx(0.04)
        assert m.joint("float_y").range[0] == pytest.approx(-0.04)


def test_plate_and_stroke():
    from verify7b import audit

    check = audit()
    assert check["max_joint_overlap_mm3"] < 1e-3
    assert check["max_overlap_mm3"] < 1e-3
    assert check["table_to_fork_mm"] > 0


def test_faults_fail_closed():
    from sight7b import Cameras, assess

    for args in [dict(loss=2), dict(lag_ms=-1), dict(noise=np.nan)]:
        with pytest.raises(ValueError):
            Cameras(args)
    frames = [dict(ms=k * 32, offsets_mm=[[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]) for k in range(5)]
    assert assess(frames) == "lift"
    assert assess(frames[:3] + [None] * 2) == "hold"
    for r in frames:
        r["offsets_mm"][1][2] = 4.5
    assert assess(frames) == "unload"
    assert assess([frames[0]] * 5) == "hold"


def test_return_really_releases_the_load():
    from run7b import run, A

    r = run(DESIGN, dict(A.level(), place_x_mm=40.0, camera_seed=41), "gate", "return")
    assert r["outcome"] == "outside stack" and r["pickup"]["ok"]
    assert r["clean"] and not r["view"]["retained"] and r["backout"]["returned"]
    assert abs(r["backout"]["brick_z_mm"]) < 1


def test_camera_dropout_prevents_commit():
    from run7b import run, A

    for faults in [dict(loss=1), dict(disagree_mm=15), dict(lag_ms=500)]:
        r = run(DESIGN, dict(A.level(), **faults), "gate", "return")
        assert r["outcome"] != "pass" and r["view"]["decision"] != "lift"
        assert not r["forbidden"]


def test_seat_visibility_loss_returns_without_a_second_attempt():
    from run7b import run, A

    r = run(DESIGN, dict(A.level(), loss=0.35, camera_seed=725101), "gate", "paired")
    assert r["outcome"] == "seat veto"
    assert r["backout"]["returned"] and r["clean"] and not r["view"]["retained"]


def test_uneven_proof_never_lifts():
    from panel7b import samples
    from run7b import run

    row = list(samples(20, 100, 726120))[96]
    r = run(DESIGN, row, "gate", "paired")
    assert r["view"]["decision"] != "lift"
    assert not r["forbidden"] and r["clean"]


def test_reach_screen_and_optical_landmarks():
    from screen7b import screen

    result = screen()
    assert result["opposite_guide_gap_mm"] > 0
    assert result["required_toe_travel_mm"] > result["short_arm_swing_mm"]
    assert result["outer_funnel_delta_g"] > result["allowance_g"]
    assert max(result["surface_error_mm"].values()) < 0.2


def test_bench_observations_require_calibration_freshness_and_agreement():
    from bench7b import fit, decide
    from sight7b import FORK, WING, BOARD

    marks = np.array([[0, 0, 0], [120, 0, 0], [0, 90, 0], [120, 90, 0.0]]) * 0.001
    rig = fit(marks + [0, 0, 0.1], marks)
    with pytest.raises(ValueError):
        fit(marks[:2], marks[:2])
    with pytest.raises(ValueError):
        fit(marks * 0, marks)
    frames = []
    for i in range(5):
        t = i * 0.032
        frames.append(
            dict(
                d455_s=t,
                d405_s=t,
                lighthouse_s=t,
                d455_m=(BOARD + G.ZERO) * 0.001 + [0, 0, 0.1],
                fork_m=FORK * 0.001 + [0, 0, 0.1],
                wing_m=WING * 0.001 + [0, 0, 0.1],
                lighthouse_m=G.ZERO * 0.001,
            )
        )
    assert decide(frames, rig, rig, 0.17) == "lift"
    assert decide(frames, rig, rig, 0.6) == "hold"
    assert decide(frames[:-2] + [None, None], rig, rig, 0.17) == "hold"
    for f in frames:
        f["lighthouse_m"] = np.zeros(3)
    assert decide(frames, rig, rig, 0.17) == "hold"
    for f in frames:
        f["lighthouse_m"] = G.ZERO * 0.001
        f["d405_s"] += 0.08
    assert decide(frames, rig, rig, 0.17) == "hold"


def test_ungated_diagnostic_keeps_residual_and_proof_camera():
    from run7b import run, A

    r = run(DESIGN, dict(A.level(40, 0), camera_seed=41), "open", "paired")
    assert r["outcome"] != "outside mouth" and r["view"]["decision"] != "lift"
    assert r["view"]["approaches"][0]["last_mm"][0] > 38
    assert r["view"]["observations"]


def test_bench_radius_is_fresh_and_disc_weighted():
    from panel7b import jobs

    small = list(jobs("bench"))
    assert len(small) == 100 and sum(q["boundary"] for q in small) == 20
    assert {p["radius"] for p in small} == {5}
    assert not {p["jitter"] for p in small}.intersection(p["jitter"] for p in jobs("final"))


def test_square_abort_leaves_the_brick_aligned():
    from panel7b import jobs
    from run7b import run

    row = list(jobs("bench"))[21]
    r = run(DESIGN, row, "gate", "square")
    assert r["outcome"] == "visual unload"
    assert r["clean"] and r["backout"]["angle_deg"] < 2


def test_invalid_proof_observations_cannot_approve_lift():
    from sight7b import assess

    frames = [dict(ms=i * 32, offsets_mm=np.zeros((2, 3))) for i in range(5)]
    for bad in [
        dict(ms=float("nan"), offsets_mm=np.zeros((2, 3))),
        {},
        dict(ms=128, offsets_mm=[None]),
    ]:
        assert assess(frames[:4] + [bad]) == "hold"
