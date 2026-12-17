"""Tests of the fork-and-bore brick variants (gripper 3: funnel, gripper 4: plain) and their fork (#249).

Run: uv run pytest clean_results/gripper-allround-3 -q
"""
from pathlib import Path
import sys

import numpy as np
import pytest

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))

ALLOWED_BRICK_G = 28.0       # the 22-allround brick is 24.65 g; bosses and funnels may add a little
BORE_D = 1.6


@pytest.fixture(scope="module")
def bricks():
    import g3_brick as G
    return {"funnel": G.build("funnel"), "plain": G.build("plain")}


def _y_clear(mesh, x, z, r, y0=-28.0, y1=28.0, n=12):
    """True if rays along Y around a circle of radius r at (x, z) hit nothing between y0 and y1."""
    ang = np.linspace(0, 2 * np.pi, n, endpoint=False)
    origins = np.array([[x + r * np.cos(a), y0 - 1.0, z + r * np.sin(a)] for a in ang] + [[x, y0 - 1.0, z]])
    dirs = np.tile([0.0, 1.0, 0.0], (len(origins), 1))
    locs, idx, _ = mesh.ray.intersects_location(origins, dirs, multiple_hits=True)
    return not any(y0 <= p[1] <= y1 for p in locs)


def test_both_variants_have_two_1p6_mm_bores_that_straddle_the_centre_of_mass(bricks):
    for name, b in bricks.items():
        assert len(b.bores) == 2, name
        assert all(f.size_mm == pytest.approx((BORE_D, BORE_D)) for f in b.bores), name
        xs = sorted(f.x_mm for f in b.bores)
        assert xs[0] < b.com_mm[0] < xs[1], name
        assert xs[1] - xs[0] >= 50.0, name                       # a wide span carries the brick level


def test_bores_pass_clear_through_the_brick_and_a_1_2_mm_tine_fits(bricks):
    for name, b in bricks.items():
        for f in b.bores:
            assert _y_clear(b.mesh, f.x_mm, f.z_mm, 0.55), f"{name}: a 1.1 mm circle does not pass the bore at x={f.x_mm}"
            # the bore is really only 1.6 mm: a 2.4 mm circle must hit material
            assert not _y_clear(b.mesh, f.x_mm, f.z_mm, 1.2), f"{name}: the bore is wider than 1.6 mm at x={f.x_mm}"


def test_bricks_are_one_watertight_solid_inside_the_two_cells_and_light_enough(bricks):
    for name, b in bricks.items():
        assert b.mesh.is_watertight, name
        assert b.n_solids == 1, name
        assert b.mass_g <= ALLOWED_BRICK_G, (name, b.mass_g)
        assert b.mass_g > 24.0, (name, b.mass_g)                  # it did gain the bosses
        assert np.abs(b.mesh.vertices[:, 1]).max() <= 28.0 + 1e-6  # R2: the 56 mm cell depth
        assert np.abs(b.mesh.vertices[:, 0]).max() <= 58.0 + 1e-6  # R2: inside two 58 mm cells


def test_only_the_funnel_variant_has_a_horn_in_front_of_each_bore(bricks):
    plain, funnel = bricks["plain"], bricks["funnel"]
    assert plain.mesh.bounds[0][1] >= -28.0
    for f in funnel.bores:
        # at the mouth (y = -15.8) the clear opening is a cone: a 6.4 mm circle passes ...
        assert _y_clear(funnel.mesh, f.x_mm, f.z_mm, 3.2, y0=-16.2, y1=-15.8), f"mouth too small at x={f.x_mm}"
        # ... and the horn really is there: a 9 mm circle is blocked
        assert not _y_clear(funnel.mesh, f.x_mm, f.z_mm, 4.5, y0=-16.2, y1=-15.8), f"no horn at x={f.x_mm}"
    for f in plain.bores:
        assert _y_clear(plain.mesh, f.x_mm, f.z_mm, 4.5, y0=-28.0, y1=-10.5)   # nothing in front of the plain face
    assert funnel.mass_g > plain.mass_g


def test_bricks_stack_without_the_tubes_or_horns_touching_the_course_below_or_above():
    """Course 1 sits H0 = 11 mm above course 0 at the same x (seat_pose): the shapes must not overlap."""
    import cadquery as cq
    from brixzle.families import builders as B
    import g3_brick as G
    for variant in ("plain", "funnel"):
        fam = G.build(variant).family
        p, part = fam.defaults, fam.parts[0]
        shape = B.solid(fam, p, part)
        assert shape.intersect(shape.translate(cq.Vector(0, 0, p.H0))).Volume() < 0.5, variant


def test_bore_walls_and_the_contract_pass_for_both_variants():
    import g3_brick as G
    from brixzle.tools import check_family as CF
    for module in ("rsi_g3_funnel", "rsi_g3_plain"):
        res = CF.check(HERE, module, samples=1)
        assert res["ok"], (module, res.get("violations") or res.get("error"), res)
        margins = res["parts"]["A"]["margins"]
        assert margins["R13.bore_wall"] >= 0, (module, margins["R13.bore_wall"])
        assert margins["R9.mass_max"] > 0


def test_the_original_allround_family_is_untouched():
    from brixzle.families.fable_allround.family import FAMILY
    p, part = FAMILY.defaults, FAMILY.parts[0]
    assert all(f.kind == "opening" for f in FAMILY.pickup(p, part))


# ---- the fork ----------------------------------------------------------------------------------------------------------------------

@pytest.fixture(scope="module")
def fork():
    import g3_fork as F
    return F


def test_fork_parameters_are_validated(fork):
    with pytest.raises(ValueError):
        fork.Params(tine_d=1.7)                    # would not go in a 1.6 mm bore
    with pytest.raises(ValueError):
        fork.Params(leaf_t=0.5)                    # not printable in TPU
    with pytest.raises(ValueError):
        fork.Params(hole_d=1.3)                    # a press fit needs the hole under the tine
    with pytest.raises(ValueError):
        fork.Params(tine_z=float("nan"))


def test_tines_go_into_the_bores_with_clearance_and_sit_at_the_bore_pitch(fork, bricks):
    p = fork.Params()
    assert p.tine_d < BORE_D - 0.3                 # at least 0.15 mm all round
    b = bricks["funnel"]
    ys = sorted(f.x_mm for f in b.bores)
    assert (ys[1] - ys[0]) / 2 == pytest.approx(p.tine_y)
    assert p.tip_x > 10.0                          # the tine tip is through the brick's front face
    for t in fork.tine_solids(p):
        assert t.isValid() and t.Volume() > 0


def test_fork_parts_are_watertight_single_solids_with_printable_leaves(fork):
    import design as D
    for name, (solid, count, dens) in fork.printed(fork.Params()).items():
        assert len(solid.Solids()) == 1, name
        m = D.to_mesh(solid)
        assert m.is_watertight, name
        assert m.volume > 0
    assert fork.min_leaf_mm() >= 0.8


def test_the_brick_hangs_clear_of_the_guards_and_the_fork_clears_the_drone_and_the_brick(fork, bricks):
    c = fork.clearance(fork.Params(), bricks["funnel"].mesh)
    assert c["brick top (wing) under the guards"] >= 3.0, c
    assert c["frame to drone, away from the pads (z < -5.5)"] >= 1.0, c
    for k, v in c.items():
        if k.endswith("to brick"):
            assert v >= 2.5, (k, v)
        if k.endswith("to drone") and "frame" not in k:
            assert v >= 1.0, (k, v)


def test_brick_plus_gripper_stay_within_40_g(fork, bricks):
    m = fork.mass_table(fork.Params())
    for name, b in bricks.items():
        assert b.mass_g + m["total"] <= 40.0, (name, b.mass_g, m["total"])


def test_stage_stiffness_prediction_is_finite_and_the_sag_is_small(fork):
    s = fork.stage_stiffness(fork.Params())
    assert all(np.isfinite(v) and v > 0 for v in s.values())
    assert s["sag_mm_per_tine_at_0.125N"] < 4.0     # the weight must not drop the brick by more than the flexure's travel


# ---- the station and the predicted capture ------------------------------------------------------------------------------------------

@pytest.fixture(scope="module")
def station():
    import g3_station as S
    solid, z0, mesh = S.build()
    return S, solid, z0, mesh


def _inside(mesh, pts):
    return int(mesh.contains(pts).sum())


def test_station_is_one_watertight_solid_and_the_gates_sit_on_the_bore_axes(station):
    S, solid, z0, mesh = station
    assert len(solid.Solids()) == 1 and mesh.is_watertight
    import g3_brick as G
    from brixzle.families import builders as B
    mesh = B._mesh(S.gates_and_board()[0])           # the neck test is against the gates, not the nest's hulls
    for x in G.BORE_X:
        # a ray along y down each bore axis passes the gate's neck (a 5 mm circle round the axis is clear) ...
        ang = np.linspace(0, 2 * np.pi, 8, endpoint=False)
        o = np.array([[x + 2.4 * np.cos(a), -45.0, G.BORE_Z + 2.4 * np.sin(a)] for a in ang])
        locs, _, _ = mesh.ray.intersects_location(o, np.tile([0, 1.0, 0], (len(o), 1)), multiple_hits=True)
        assert len(locs) == 0, f"the neck is blocked at x={x}"
        # ... and the gate really is there: a ring 8 mm out is hit
        o = np.array([[x, -45.0, G.BORE_Z + 8.0]])
        locs, _, _ = mesh.ray.intersects_location(o, np.array([[0, 1.0, 0]]), multiple_hits=True)
        assert len(locs) >= 1


def test_the_brick_sits_in_the_station_and_lifts_straight_out(station, bricks):
    """Exact CAD overlap volumes. At the seat the base's convex pieces (gripper 1's nest) overshoot the true shape a little
    (under 120 mm^3, about 0.1 mm over the contact area); 10 mm up there must be none."""
    import cadquery as cq
    from brixzle.families import builders as B
    S, solid, z0, mesh = station
    for name, b in bricks.items():
        shape = B.solid(b.family, b.family.defaults, b.family.parts[0])
        assert shape.intersect(solid).Volume() < 120.0, name
        for lift in (10.0, 60.0):
            assert shape.translate(cq.Vector(0, 0, lift)).intersect(solid).Volume() == pytest.approx(0.0, abs=1e-6), (name, lift)


def test_the_inserted_fork_clears_the_station(station, fork):
    import cadquery as cq
    S, solid, z0, mesh = station
    p = fork.Params()

    def to_brick_frame(shape):           # drone frame -> brick frame: x_b = 3.2 - y_d, y_b = x_d, z_b = z_d - tine_z + bore z
        return (shape.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 90).translate(cq.Vector(3.2, 0, 0))
                .translate(cq.Vector(0, 0, -p.tine_z + fork.BRICK_BORE_Z)))

    for n, (s, c, d) in fork.printed(p).items():
        assert to_brick_frame(s).intersect(solid).Volume() == pytest.approx(0.0, abs=1e-6), n
    gates, _ = S.gates_and_board()
    for i, tine in enumerate(fork.tine_solids(p)):
        assert to_brick_frame(tine).intersect(gates).Volume() == pytest.approx(0.0, abs=1e-6), f"tine {i}"


def test_fork_and_brick_agree_on_where_the_bores_are(fork):
    import g3_brick as G
    assert fork.BRICK_BORE_Z == G.BORE_Z
    assert fork.BRICK_X_MID == pytest.approx(sum(G.BORE_X) / 2)
    assert fork.BRICK_BORE_Y == pytest.approx((G.BORE_X[1] - G.BORE_X[0]) / 2)


def test_capture_prediction_orders_plain_horn_gate_and_needs_a_soft_stage(fork):
    import g3_capture as C
    r = C.report(fork.Params())
    assert r["plain_bore_geometric_mm"] == pytest.approx(0.2)
    assert r["horn_geometric_mm"] > 3 > r["plain_bore_geometric_mm"]
    assert r["gate_geometric_mm"] > 20
    assert r["rigid_tine_straight_tilt_limit_deg"] < 2.0               # why the stage must rotate: 5 deg of tilt does not go through
    table = C.stiffness_table(fork.Params())
    caps = [row["gate_capture_mm"] for row in table]
    assert caps == sorted(caps)                                       # a softer stage never captures less
    assert all(np.isfinite(v) for row in table for v in row.values())


# ---- the coupons -----------------------------------------------------------------------------------------------------------------------

def test_coupons_are_watertight_single_solids_and_the_gauge_has_the_right_holes():
    import g3_coupon as C
    from brixzle.families import builders as B
    for n, (s, mat) in C.printed().items():
        assert len(s.Solids()) == 1, n
        assert B._mesh(s).is_watertight, n
    bar = C.gauge_bar()
    assert C.HOLES == [1.4, 1.5, 1.6, 1.7, 1.8, 1.9, 2.0]
    import trimesh
    m = B._mesh(bar)
    for i, d in enumerate(C.HOLES):
        x = (i - 3) * 10.0
        ok = lambda r: not any(abs(p[0] - x) < 5 for p in m.ray.intersects_location(
            [[x + r * np.cos(a), -30, 6.0 + r * np.sin(a)] for a in np.linspace(0, 6.28, 8, endpoint=False)],
            [[0, 1.0, 0]] * 8, multiple_hits=True)[0])
        assert ok(d / 2 - 0.05) and not ok(d / 2 + 0.1), d
    assert min(C.LEAF_T) >= 0.8
