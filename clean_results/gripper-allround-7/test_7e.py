import numpy as np
import pytest
from rigid7e import B, Rails, assembly, brick_design, program, run, samples, scene


def test_rigid_guide_and_brick_are_physical():
    r = Rails()
    m = scene(r)[0][0]
    assert m.nu == 0 and m.nq == 14 and m.njnt == 2
    assert all(s.isValid() and len(s.Solids()) == 1 for s in assembly(r))
    assert brick_design(r).slots != B.SADDLE.slots
    assert len(assembly(r)) == 8
    assert np.isclose(B.C.PEAKS[1] - B.C.PEAKS[0], 58)
    with pytest.raises(ValueError):
        Rails(slope=float("nan"))


def test_no_live_recentering():
    row = next(samples("axes"))
    result = run(row, Rails(), program())
    assert result["inputs"] == row
    assert result["view"]["approaches"][0]["last_mm"][0] > 18
    assert not result["unstable"]


def test_folded_guides_are_passive_and_contact_is_audited():
    from arms7e import Flex, pilot

    f = Flex()
    m = scene(f)[0][0]
    assert m.nu == 0 and m.nq == 18
    assert np.all(m.jnt_stiffness[2:] > 0)
    assert all(m.joint(i).type[0] == 3 for i in range(2, 6))
    trial = run(next(samples("axes")), f, pilot())
    assert trial["arm_contacts"]
    assert len(trial["excursion_deg"]) == 4
    with pytest.raises(ValueError):
        Flex(root=-1)


def test_swing_has_one_unpowered_axle_and_resistance():
    from arms7e import Swing

    s = Swing()
    m = scene(s)[0][0]
    assert m.nq == 15 and m.nu == 0
    assert m.joint("arm_swing").limited[0]
    assert m.dof_frictionloss[-1] > 0
    assert m.body("arm_swing").mass[0] > 0
    assert s.tip()[2] > 0


def test_outer_return_ramp_is_integral_and_clears_the_held_brick():
    from rigid7e import feet

    r = Rails(original=True, tail=34)
    assert max(q.bounds[2] for q in feet(r, True)) == 34.0
    parts = assembly(r)
    assert all(len(q.Solids()) == 1 and q.isValid() for q in parts)
    assert parts[-1].intersect(B.brick(brick_design(r))).Volume() < 1e-5


def test_bench_project_uses_the_simulated_rails():
    from build7e import components, finalist
    from rigid7e import G

    r = finalist()
    fixed = assembly(r)
    items = components(r)
    assert sum(n for _, n in items.values()) == 8
    for i, name in enumerate(
        ("mount", "spine", "fork", "fork", "guide", "guide", "heel", "heel")
    ):
        assert items[name][0].Volume() == pytest.approx(fixed[i].Volume())
    assert G.WEB >= 1.2


def test_reinforced_spine_keeps_the_matching_fork_lap():
    from build7e import components

    r = Rails(original=True, reinforced=True)
    assert components(r)["spine"][0].BoundingBox().zlen == pytest.approx(2.4)
    assert components(r)["fork"][0].Volume() == pytest.approx(
        B.parts(B.SADDLE)["fork"][0].Volume()
    )


def test_fixed_settling_motion_does_not_use_pose():
    from rigid7e import rock

    with pytest.raises(ValueError):
        rock(0.5, 0.3)
    assert rock(0.06, 0.2) == 0.0
    assert rock(0.06, 0.7) == pytest.approx(0.06)
    assert rock(0.06, 0.90) == pytest.approx(-0.06)
    assert rock(0.06, 1.45) == 0.0


def test_camera_can_cancel_but_cannot_retarget_the_sweep():
    from rigid7e import allow_sweep

    assert not allow_sweep([None, None, [0, 0, 0]])
    assert not allow_sweep([[-20.0, 2.0, 4.0]] * 4)
    assert not allow_sweep([[2.0, 19.0, 5.0]] * 4)
    assert allow_sweep([[12.0, -3.0, 6.0]] * 3 + [None])


@pytest.mark.parametrize("stage", ["confirm", "edge", "fresh"])
def test_final_evidence(stage):
    import gzip
    import json
    from dataclasses import asdict

    from rigid7e import HERE, final, stats

    r, m = final()
    path = HERE / "results" / stage
    summary = json.loads((path / "summary.json").read_text())
    with gzip.open(path / "rows.jsonl.gz", "rt") as f:
        rows = list(map(json.loads, f))
    assert len(rows) == (24 if stage == "fresh" else 100) and not summary["recenter"]
    assert [item["inputs"] for item in rows] == list(samples(stage))
    assert summary["groups"]["rigid"] == {
        "rails": asdict(r),
        "motion": asdict(m),
        **json.loads(json.dumps(stats(rows), allow_nan=False)),
    }
    assert r.sliced_g == json.loads((HERE / "audit.json").read_text())["brick_g"]
    for item in rows:
        if item["outcome"] != "pass":
            assert item["clean"] and not item["forbidden"]
        if item["outcome"] == "pass":
            assert (
                item["pickup"]["ok"] and not item["forbidden"] and not item["unstable"]
            )
            assert item["log"]["withdraw"]["seat_mm"] <= 1.5
            assert item["log"]["withdraw"]["angle_deg"] <= 2.0
            assert item["log"]["withdraw"]["hang_mm"] > 30
        for side in ("pick", "place"):
            norm = np.hypot(*(item["inputs"][f"{side}_{k}_mm"] for k in "xy"))
            assert norm <= 20.00001
            if stage in ("fresh", "edge"):
                assert norm == pytest.approx(20.0)


def test_missing_paired_frames_can_wait_without_regripping():
    from rigid7e import final

    p = next(samples("probe"))
    r = run(p, *final())
    assert r["proof_extra_ms"] in (32, 64, 96)
    assert r["outcome"] == "pass" and r["view"]["decision"] == "lift"


def test_abort_frees_all_hooks_after_a_rejected_seat():
    from rigid7e import final

    row = list(samples("confirm"))[29]
    trial = run(row, *final())
    assert trial["outcome"] == "seat veto"
    assert trial["clean"]
    assert trial["backout"]["withdrawal_mm"] > 80


def test_fresh_edge_cases_use_new_random_inputs():
    panel = list(samples("fresh"))
    assert len(panel) == 24
    seen = {
        row["camera_seed"]
        for name in ("confirm", "edge", "check", "pilot", "probe")
        for row in samples(name)
    }
    for row in panel:
        assert row["camera_seed"] not in seen
        for side in ("pick", "place"):
            assert np.hypot(row[side + "_x_mm"], row[side + "_y_mm"]) == pytest.approx(
                20.0
            )


@pytest.mark.parametrize(
    ("initial", "stage"), [("first", "confirm"), ("limit", "edge")]
)
def test_abort_change_preserves_first_attempt_outcomes(initial, stage):
    import gzip
    import json

    from rigid7e import HERE

    def read(name):
        with gzip.open(HERE / "results" / name / "rows.jsonl.gz", "rt") as f:
            return list(map(json.loads, f))

    for old, new in zip(read(initial), read(stage), strict=True):
        for key in (
            "inputs",
            "outcome",
            "trace",
            "sweep",
            "before_release",
            "pickup",
            "forbidden",
            "unstable",
        ):
            assert old[key] == new[key], key
        if new["outcome"] != "pass":
            assert new["clean"]
