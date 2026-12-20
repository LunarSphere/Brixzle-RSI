import pytest
from joints7f import Fit, assembled, joint_report, parts, reference


def test_flat_parts_and_deeper_bonds():
    items = parts()
    assert sum(q for _, q in items.values()) == 8
    for body, _ in items.values():
        assert body.isValid() and len(body.Solids()) == 1
    old, new = joint_report(reference()), joint_report(assembled())
    assert len(old) == len(new) == 7
    for name, joint in new.items():
        assert joint["wall_mm2"] >= 2 * old[name]["wall_mm2"]
        assert joint["seat_mm2"] > 0
        assert joint["gap_mm"] == pytest.approx(0.15)
    for g in (0, float("nan"), 1):
        with pytest.raises(ValueError):
            Fit(g)


def test_unchanged_lower_profiles():
    from joints7f import C

    limit = C.cq.Workplane("XY").box(300, 300, 100).translate((0, 0, 17)).val()
    for a, b in zip(assembled()[2:], reference()[2:], strict=True):
        assert a.cut(b).intersect(limit).Volume() == pytest.approx(0, abs=1e-6)
        assert b.cut(a).intersect(limit).Volume() == pytest.approx(0, abs=1e-6)


def test_dry_fit_set_includes_each_mating_pair():
    from joints7f import coupons

    sample = coupons()
    assert set(sample) == {"mount", "spine", "stub", "fork", "guide", "heel"}
    for name, (s, n) in sample.items():
        assert n == 1 and s.isValid() and len(s.Solids()) == 1
        assert s.Volume() < parts()["spine" if name == "stub" else name][0].Volume()
    assert sum(s.Volume() for s, _ in sample.values()) < 1000


def test_assembly_has_a_path_to_every_stop():
    from verify7f import path_checks

    result = path_checks()
    assert len(result) == 7
    for step in result.values():
        assert step["max_interference_mm3"] < 0.0001
        assert step["past_stop_mm3"] > 0.05


def test_project_has_separate_fit_air_and_brick_plates(tmp_path):
    from build7f import export, inspect_project

    plates = inspect_project(export(tmp_path))["plates"]
    assert [len(p["objects"]) for p in plates] == [6, 8, 1]
    assert all(
        p["watertight"] and p["islands"] == 1 for pl in plates for p in pl["objects"]
    )


def test_sideways_motion_blocked_and_coupon_joints_match():
    from verify7f import coupon_report, location_checks

    blocked = location_checks()
    assert set(blocked) == {"guide_L", "guide_R", "heel_L", "heel_R"}
    assert all(min(v) > 0.1 for v in blocked.values())
    full = joint_report(assembled())
    short = coupon_report()
    assert len(short) == 4
    for name, metrics in short.items():
        assert metrics == full[name]


def test_mount_remains_captive_after_seating():
    from verify7f import retainer_checks

    result = retainer_checks()
    assert retainer_checks(sample=True) == pytest.approx(result, abs=1e-4)
    assert result["entry_mm3"] < 0.0001
    assert result["slide_mm3"] < 0.0001
    assert result["pull_off_mm3"] > 1
    assert result["overslide_mm3"] > 0.1
    assert result["blocked_direct_entry_mm3"] > 1


def test_mount_only_sample_is_print_ready():
    from build7f import mount_pair
    from joints7f import C, coupons

    pair = mount_pair()
    bodies = pair.split()
    assert len(bodies) == 2
    assert all(b.is_volume and abs(b.bounds[0, 2]) < 1e-6 for b in bodies)
    assert sorted(b.volume for b in bodies) == pytest.approx(
        sorted(C.D.to_mesh(coupons()[k][0]).volume for k in ("mount", "spine"))
    )
