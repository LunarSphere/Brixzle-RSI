"""The whole corbel (#210): later corbel bricks in the grid, build failures replayed and reduced,
builds at a fixed 16 mm, and the second-weakest tie-break. Sim results: simulated, uncalibrated contact."""
from brixzle.director import archive as AR
from brixzle.engine import radius as RA
from brixzle.engine.sim import trials as T
from brixzle.families.interface import Placement


def _lat():
    from brixzle.families import registry
    fam = registry.get("ab")
    return fam.lattice(fam.defaults)


def test_the_back_brick_layout_lands_across_the_back_and_the_cantilevered_reach():
    assert "back_cantilever" in T.EDGE_CASES
    placed, target, base = T.edge_layout(_lat(), "back_cantilever")
    assert target == Placement(2, 0)
    assert Placement(1, -1) in placed and Placement(1, 1) in placed  # the two bricks it spans
    assert Placement(0, 0) in placed and Placement(0, -2) in placed
    assert base == (-3, 2)


def test_the_grid_scores_the_back_brick_and_the_second_reach():
    assert RA.PLACEMENTS["corbel_back"] == "back_cantilever"
    assert RA.PLACEMENTS["corbel_reach2"] == "plus_cantilever"


def _rec(name, green, second):
    return {"name": name, "z": 0.5, "z_rings": {"16": 0.5, "28": 0.2, "40": 0.1}, "green_mm": green,
            "second_mm": second, "violations": []}


def test_a_z_tie_goes_to_the_second_weakest_placement():
    # #222: with Z tied, the green zones weakest first decide
    arc = AR.BandArchive()
    assert arc.offer(_rec("wellkey", 3.75, 8.75))["kept"]
    res = arc.offer(_rec("foldrail", 3.75, 16.25))
    assert res["kept"] and res["replaced"] == ["wellkey"]
    assert not arc.offer(_rec("x", 3.75, 16.0))["kept"]
    assert not arc.offer(_rec("y", 3.75, 16.0))["kept"]
