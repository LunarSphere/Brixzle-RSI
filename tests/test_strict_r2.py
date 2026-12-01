"""Issue #220: strict R2 footprint, D10 capture bounds as a rule, R9 at 40 g and R10 deferred (2026-11-29)."""

from dataclasses import replace

import pytest

from brixzle.families import builders as B
from brixzle.families import contract as C
from brixzle.families import registry
from brixzle.families import rules as R
from brixzle.requirements import load_requirements
from wedge.family import FAMILY as WEDGE


def _footprint(family):
    return [v for v in C.check_family(family, samples=0) if v.check == "footprint"]


def _with_cells(dU=0.0, dD=0.0):
    """The wedge with its declared cells shrunk; the solid and the seat poses are unchanged."""
    def lattice(p):
        lat = WEDGE.lattice(p)
        return replace(lat, U_mm=lat.U_mm - dU, D_mm=lat.D_mm - dD)
    return replace(WEDGE, lattice=lattice)


# --- R2: the solid stays inside its two cells in x and y ---


def test_a_brick_inside_its_cells_passes():
    assert _footprint(WEDGE) == []


def test_a_brick_that_overruns_its_cells_along_x_fails():
    # Cells 1 mm short: the solid, two pitches long, reaches 2 mm past them.
    (v, *_) = _footprint(_with_cells(dU=1.0))
    assert "R2" in v.message and "x" in v.message


def test_a_brick_that_overruns_its_depth_fails():
    (v, *_) = _footprint(_with_cells(dD=2.0))  # 1 mm past each side
    assert "R2" in v.message and "y" in v.message


def test_an_overrun_within_the_tolerance_passes():
    assert C.FOOTPRINT_TOL_MM == 0.5
    assert _footprint(_with_cells(dU=0.2)) == []   # 0.4 mm past one end
    assert _footprint(_with_cells(dD=0.8)) == []   # 0.4 mm past each side


def test_reaching_below_the_course_is_allowed():
    import numpy as np
    from brixzle.families.interface import Placement

    fam = registry.get("fable_gentle")
    p = fam.defaults
    lowest = min(float(np.min(v[:, 2])) for v in C._placed(fam, p, Placement(1, 0, 1)))
    assert lowest < fam.lattice(p).H0_mm  # gentle's hooks reach into the course below
    C._check_footprint(fam, p)  # raises on an overrun


# --- D10: capture is bounded by U/2 along x and D/2 across ---


def _capture(U, D):
    p = replace(WEDGE.defaults, U=U, D=D)
    return R.margins(WEDGE, p, "A", B.sim_bodies(WEDGE, p, "A"))


def test_capture_bounds_are_half_the_cell_less_the_floor():
    from brixzle.engine.gridscore import GridSettings

    assert R.RuleSettings().capture_floor_mm == GridSettings().floor_mm == 16.0
    m = _capture(U=22.0, D=36.0)
    assert m["R11.capture_x"] == pytest.approx(11.0 - 16.0)
    assert m["R11.capture_y"] == pytest.approx(18.0 - 16.0)
    m = _capture(U=36.0, D=22.0)
    assert m["R11.capture_x"] == pytest.approx(2.0) and m["R11.capture_y"] == pytest.approx(-5.0)


def _broken(name):
    from brixzle.tools.check_family import broken_margins

    fam = registry.get(name)
    p = fam.defaults
    return sorted({k for part in fam.parts
                   for k in broken_margins(R.margins(fam, p, part, B.sim_bodies(fam, p, part)))})


@pytest.mark.parametrize("name, expect", [
    ("ab", ["R11.capture_x", "R11.capture_y"]),  # U = D = 25 mm: 12.5 mm to the next seat or a fall
    ("fable_twinhook4", ["R11.capture_y"]),  # D = 30 mm: 15 mm to a fall
    ("fable_gentle", []),                    # D = 32 mm: exactly at the floor
    ("fable_allround", []),                  # U = 58, D with its wings 56 mm
])
def test_the_references_break_only_d10(name, expect):
    assert _broken(name) == expect


def test_allround_declares_its_wings_in_its_cell_depth():
    fam = registry.get("fable_allround")
    p = fam.defaults
    assert fam.lattice(p).D_mm == pytest.approx(p.D + 2 * p.wing) == pytest.approx(56.0)
    assert _footprint(fam) == []


# --- R9 at 40 g, R10 deferred ---


def test_r9_caps_a_brick_at_40_g():
    r9 = {r.id: r for r in load_requirements()}["R9"]
    assert "40 g" in r9.text and r9.status == "active"
    assert R.RuleSettings().mass_max == 40.0
    from brixzle.engine.gripper_spec import SPEC
    assert SPEC.brick_max_g == 40.0


def test_r10_is_active_again_with_only_the_payload_reported():
    """Deferred in #220; active again in #240, with its payload a suggestion."""
    from brixzle.tools.check_family import broken_margins

    assert {r.id: r.status for r in load_requirements()}["R10"] == "active"
    assert broken_margins({"R10.within_payload": -3.0, "R10.grippable": -1.0, "R9.mass_max": 1.0}) == ["R10.grippable"]
    assert broken_margins({"R9.mass_max": -1.0}) == ["R9.mass_max"]


def test_a_brick_with_no_grip_feature_is_refused():
    assert [v for v in C.check_family(replace(WEDGE, pickup=lambda p, part: ()), samples=0) if v.check == "pickup"]


def test_the_gripper_interface_is_reported_not_a_violation(tmp_path, monkeypatch):
    from brixzle.director import verify as VE
    from brixzle.engine import gripper_spec as GSP
    from brixzle.engine import quick_check as QC
    from brixzle.engine import structure_gate as SG
    from brixzle.tools import check_family as CF
    from brixzle.tools import core as TC

    monkeypatch.setattr(CF, "check_in_subprocess", lambda root, module: {"ok": True, "violations": [], "mass_g": 9.0})
    monkeypatch.setattr(TC, "load", lambda spec: type("F", (), {"defaults": None, "name": "fake"})())
    monkeypatch.setattr(GSP, "target_check", lambda fam, p: {"violations": ["A: no magnet target"]})
    monkeypatch.setattr(SG, "run_gate", lambda *a, **k: {"passed": True, "overhang_n": 3, "builds": [], "seconds": 1,
                                                         "run": "r"})
    monkeypatch.setattr(QC, "quarter_screen", lambda fam, p, **k: {"passed": False, "z": 0.1, "dropped": 12})
    m = VE.measure_radius("x:y", tmp_path / "measured", until="screen")
    assert m["violations"] == ["screen"]  # not gripper_interface: R10 is deferred
    assert m["check_family"]["gripper"]["violations"] == ["A: no magnet target"]
