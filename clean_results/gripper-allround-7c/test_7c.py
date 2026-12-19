"""Mechanical-only approach. Cameras may reject or abort, never steer."""

import pytest
import numpy as np
from guides7c import Guide, drops, profiles, trial


def test_wing_reach_and_table_clearance():
    guide = Guide()
    profiles_yz = profiles(guide)
    assert len(profiles_yz) >= 2
    assert max(q.bounds[2] for q in profiles_yz) >= 70
    assert min(q.bounds[1] for q in profiles_yz) > 8
    with pytest.raises(ValueError):
        Guide(slope=-1)


def test_no_tracking_or_center_reset():
    for row in drops([40], 8):
        assert np.hypot(row["pick_x_mm"], row["pick_y_mm"]) == pytest.approx(40.0)
    r = trial(Guide(), next(drops([40], 8)))
    assert "track" not in r["name"]
    assert r["view"]["approaches"][0]["last_mm"][0] > 38.0


def test_roof_guides_are_closed_and_actually_modeled():
    from guides7c import lips, extra
    from scipy.spatial import ConvexHull

    g = Guide(half_width=7, camber=0.65, root=58, slope=0.92, height=0.62)
    shell = lips(g)
    assert len(shell) == 4
    assert all(np.min(v[:, 2]) > 12 for v in shell)
    assert sum(ConvexHull(v).volume for v in shell) == pytest.approx(4 * 7 * 0.62 * (71 - 29.7))
    assert all(piece.isValid() and len(piece.Solids()) == 1 for piece in extra(g))
    with pytest.raises(ValueError):
        trial(g, next(drops([0], 1)), mode="track")


def test_longitudinal_guide_faces_point_outward():
    from guides7c import skids

    g = Guide(span=36, ramp=0.77)
    first, second = (skids(g, rear)[0] for rear in (False, True))
    assert first.bounds[0] == -36 and first.bounds[2] <= 0
    assert second.bounds[2] == 36 and second.bounds[0] > 0
    for v in (first, second):
        assert v.is_valid and v.bounds[1] > 10


def test_lite_crossbar_and_first_pair_masses():
    from guides7c import assembly, added_g

    g = Guide(half_width=6, offset=12.4, root=56, slope=0.99, height=0.46, lite=True)
    pieces = assembly(g)
    assert len(pieces) == 12
    assert all(s.isValid() and len(s.Solids()) == 1 for s in pieces)
    assert added_g(g) + 4.8416 <= 5
    assert pieces[1].BoundingBox().ylen < 1.5


def test_flat_collector_has_no_center_seam():
    from guides7c import lips

    g = Guide(half_width=7, offset=12.4, root=56, slope=0.99, height=0.46, lite=True)
    assert len(lips(g)) == 2
    assert all(np.ptp(v[:, 0]) == pytest.approx(14) for v in lips(g))


def test_production_trial_is_a_veto_only_and_clears_low_start():
    from guides7c import FINAL, run, M

    for x, y in [(0.0, 40.0), (40.0, 0.0)]:
        row = dict(M.A.level(x, y), phase="pickup", pick_z_mm=-40.0, camera_seed=732)
        r = run(row)
        assert r["inputs"] == row
        approach = r["view"]["approaches"][0]
        np.testing.assert_allclose(approach["last_mm"][:2], [x, y], atol=2.0)
        if x == 40:
            assert r["outcome"] == "outside mouth" and r["clean"]
        else:
            assert r["outcome"] != "outside mouth"
    assert FINAL.lite


def test_printed_brackets_and_plates_fit():
    from guides7c import FINAL, assembly
    from build7c import components

    parts = components()
    assert sum(n for q, n in parts.values()) == 12
    for q, n in parts.values():
        assert q.isValid() and len(q.Solids()) == 1
    assert sum(s.Volume() * n for s, n in parts.values()) == pytest.approx(
        sum(s.Volume() for s in assembly(FINAL)), abs=0.01
    )


def test_mount_retains_the_bosses_and_loses_the_outer_flats():
    from guides7c import light_parts

    mount = light_parts()["mount"][0]
    assert mount.Volume() * 0.00126 < 0.67
    assert mount.isValid() and len(mount.Solids()) == 1
    for y in (-15, 15):
        assert mount.isInside((4.5, y, 102.0))
        assert not mount.isInside((2, y, 102.0))
        assert not mount.isInside((6, y, 100.0))


def test_scored_panels_preserve_full_offsets_and_separate_diagnostics():
    from panel7c import plans

    jobs = list(plans("matched"))
    assert len(jobs) == 300
    assert {p["radius"] for p in jobs} == {20, 30, 40}
    assert sum(p["boundary"] for p in jobs) == 60
    assert all(p["phase"] == "cycle" for p in jobs)
    for phase in ("pickup", "release"):
        rows = list(plans(phase))
        assert len(rows) == 49 and all(r["phase"] == phase for r in rows)
    with pytest.raises(ValueError):
        list(plans("track"))


def test_exported_geometry_and_clearances():
    from verify7c import audit

    a = audit()
    assert a["max_joint_overlap_mm3"] < 1.0e-4
    assert a["max_overlap_mm3"] < 1.0e-4 and a["table_to_fork_mm"] > 0


def test_late_yaw_relaxation_allows_lateral_pickup_without_camera_steering():
    from guides7c import run, M
    from panel7c import plans

    for p in [
        dict(M.A.level(0.0, 40.0), phase="pickup", camera_seed=732),
        dict(list(plans("matched"))[1], phase="pickup"),
    ]:
        # This isolates timing under the original wider approach limits.
        r = run(p, soft=True, guard=False)
        assert r["outcome"] == "pass" and not r["forbidden"]
        assert r["inputs"] == p
        assert r["motion"]["xy_gain_fraction"] == 0.5


def test_held_out_bench_and_boundary_trials_are_never_recentred():
    from panel7c import plans

    for stage, prior in [("fresh", "matched"), ("near", "bench")]:
        rows = list(plans(stage))
        assert len(rows) == len(list(plans(prior)))
        assert {r["seed"] for r in rows}.isdisjoint(r["seed"] for r in plans(prior))
        for row in rows:
            if row["boundary"]:
                for side in ("pick", "place"):
                    assert np.hypot(row[side + "_x_mm"], row[side + "_y_mm"]) == pytest.approx(
                        row["radius"]
                    )


def test_placement_decision_never_steers_or_erases_out_of_range_offset():
    from guides7c import run, M

    row = dict(M.A.level(), place_y_mm=-40.0, camera_seed=732)
    r = run(row, soft=True)
    assert r["outcome"] == "outside stack"
    assert r["inputs"] == row
    assert r["view"]["approaches"][-1]["last_mm"][1] == pytest.approx(-40.0, abs=2)
    assert r["clean"] and r["backout"]["returned"] and not r["forbidden"]


def test_blade_has_a_printable_rib_outside_the_contact_face():
    from guides7c import FINAL, ribs, lips
    from build7c import components

    body, n = components()["blade"]
    assert n == 2 and body.BoundingBox().zlen == pytest.approx(2.4)
    assert len(ribs(FINAL)) == 2
    for rib, blade in zip(ribs(FINAL), lips(FINAL)):
        assert np.ptp(rib[:, 0]) >= 0.44
        assert np.min(abs(rib[:, 1])) == pytest.approx(31.5)
        assert abs(rib[:, 1]).max() < abs(blade[:, 1]).max()
        expected = FINAL.root + FINAL.height - (abs(rib[:, 1]) - 29.7) * FINAL.slope
        np.testing.assert_allclose(rib[::2, 2], expected[::2])
        assert np.all(rib[1::2, 2] > expected[1::2])


def test_guard_requires_paired_toe_overlap_and_rejects_stale_data():
    from guards7c import assess, within_mouth

    good = [dict(ms=i * 32, offsets_mm=[[0.3, 0, 0], [0.2, 0, 0]]) for i in range(5)]
    assert assess(good) == "lift"
    assert assess(good[:-2] + [None, None]) == "hold"
    for q in good:
        q["offsets_mm"][1][0] = -1.8
    assert assess(good) == "unload"
    assert within_mouth(0, 40, 0)
    assert not within_mouth(0, 40, 4)
    assert not within_mouth(4, 20, 0)
    assert not within_mouth(float("nan"), 0, 0)
    assert not within_mouth(0, 12, None)


def test_proof_refuses_the_previous_partial_grip():
    from panel7c import plans
    from guides7c import run

    row = list(plans("fresh"))[42]
    r = run(row, guard=True, screen=True)
    assert r["outcome"] == "visual unload" and r["clean"]
    assert r["view"]["decision"] == "unload"
    assert r["inputs"] == row


def test_guard_scoring_has_an_independent_panel():
    from panel7c import plans

    hold = list(plans("guard-check"))
    assert len(hold) == 300
    assert len({r["seed"] for r in hold + list(plans("fresh")) + list(plans("matched"))}) == 9
    assert sum(r["boundary"] for r in hold) == 60
    assert list(plans("guard-fresh")) == list(plans("fresh"))


def test_extended_capture_reserves_one_mm_for_measurement_error():
    from guards7c import within_mouth

    assert not within_mouth(1.55, -27.78, -0.49)
    assert within_mouth(0.1, 40.0, 0.8)
    assert within_mouth(4, 5, 4)


def test_final_guard_clears_earlier_disturbed_brick_and_has_new_seeds():
    from panel7c import plans
    from guides7c import run

    rows = list(plans("confirm"))
    assert len(rows) == 300
    assert not {p["seed"] for p in rows}.intersection(p["seed"] for p in plans("guard-check"))
    rejected = run(list(plans("fresh"))[111])
    assert rejected["outcome"] == "outside mouth" and rejected["clean"]


def test_operating_limits_preserve_level_side_entry_and_block_skew():
    from guides7c import run, M
    from panel7c import plans

    aligned = run(dict(M.A.level(0.0, 40.0), phase="pickup", camera_seed=732))
    assert aligned["outcome"] == "pass" and not aligned["forbidden"]
    skew = run(dict(list(plans("matched"))[1], phase="pickup"))
    assert skew["outcome"] == "outside mouth" and skew["clean"]


def test_control_brick_keeps_allround_pitch_and_asymmetric_mouth():
    from guides7c import B, S

    assert B.family(B.SADDLE).lattice(S.P).U_mm == 58 and S.P.H0 == 11
    assert [b - a for a, b in (s.offsets(28) for s in B.SADDLE.slots)] == pytest.approx(
        [12.45, 8.95]
    )
    assert B.brick(B.SADDLE).BoundingBox().zmin == pytest.approx(4.0, abs=0.001)


def test_archived_counts_preserve_refusals_and_measured_offsets():
    from analyze7c import checked, scan
    from guides7c import HERE

    result = checked("confirm", HERE / "results")
    assert len(result) == 300
    assert sum(r["inputs"]["boundary"] for r in result) == 60
    stats = scan(result)
    assert stats["outside_mouth"] + stats["other_outcomes"] == len(result)
    assert stats["ok"] + stats["clean_misses"] + stats["unclean_misses"] == len(result)
    assert stats["boundary_lifted"] == sum(
        bool(r["pickup"] and r["pickup"]["ok"]) and r["inputs"]["boundary"] for r in result
    )
