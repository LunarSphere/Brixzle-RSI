"""Tests of the weight-locked tongs (#249). Run: uv run pytest clean_results/gripper-allround -q"""
from dataclasses import replace
import math
from pathlib import Path
import sys

import numpy as np
import pytest
from shapely.geometry import Polygon

sys.path.insert(0, str(Path(__file__).parent))
import design as D  # noqa: E402

P = D.Params()


def test_bad_parameters_are_refused():
    for bad in (dict(open_deg=0), dict(arm_t=1.0), dict(nuts=0), dict(pin_z=float("nan")), dict(finger_in=29.0)):
        with pytest.raises(ValueError):
            replace(P, **bad)


def test_brick_and_gripper_stay_within_40_g():
    m = D.mass_table(P)
    assert m["brick"] == pytest.approx(24.65, abs=0.05)
    assert m["total"] <= 40.0 and m["gripper"] == pytest.approx(sum(m["parts"].values()))


def test_every_printed_part_is_one_watertight_solid_with_sound_walls():
    for name, (solid, _) in D.printed_parts(P).items():
        assert len(solid.Solids()) == 1, name
        assert D.to_mesh(solid).is_watertight, name
        assert D.min_wall(name, P) >= 1.2, name


def test_the_load_locks_the_arms_and_no_load_opens_them():
    b = D.balance(P)
    assert b["opening_g_mm"] > 5                                # empty: the tail opens the arm...
    assert b["opening_at_stop_g_mm"] > 0                        # ...and holds it on the open stop
    assert b["lock_g_mm"] > 4*b["opening_g_mm"]                 # loaded: the brick's weight wins (no friction needed)


def test_an_open_finger_is_clear_of_the_wing_and_a_closed_one_is_under_it():
    wing = D.wing_section()                                     # the wing tip's YZ outline at a peak, +y side
    tip_y = wing.bounds[2]
    closed, opened = D.arm_polygon(P, 0.0), D.arm_polygon(P, P.open_deg)
    assert closed.intersection(wing).area < 0.05
    low = closed.intersection(Polygon([(0, 0), (tip_y, 0), (tip_y, 62), (0, 62)]))
    assert tip_y - low.bounds[0] >= 3.0                         # engagement under the wing
    assert opened.distance(wing) >= 2.0


def test_the_gripper_clears_the_drone_at_every_arm_angle():
    for deg in (0.0, P.open_deg/2, P.open_deg):
        assert D.drone_clearance(P, deg) >= 1.0, deg


def test_the_brick_hangs_under_the_guards_and_the_com_under_the_drone():
    assert D.brick_top_z(P) <= -15.3 - 8.0
    com = D.combined_com(P)
    assert abs(com[0]) < 0.5 and abs(com[1]) < 0.1


def test_moving_parts_do_not_meet_each_other():
    for deg in (0.0, 10.0, 20.0, P.open_deg):
        assert D.self_overlap_mm3(P, deg) < 0.5, deg


# --- the pickup station -------------------------------------------------------------------------
import station as S  # noqa: E402

SP = S.StationParams()


def _blocked(deg, u):
    from shapely import affinity
    a = affinity.translate(D.arm_polygon(P, deg), 0, u - .02)
    return any(a.intersection(w).area > .02 for w in (D.wing_section(), affinity.translate(D.wing_section(), 0, -D.seat_drop(P))))


def test_arms_cannot_open_while_carrying_and_swing_free_3_mm_lower():
    assert all(_blocked(t, 0.0) for t in (3.0, 5.0, 8.0))
    assert not any(_blocked(float(t), -3.0) for t in np.arange(0, P.open_deg + .1, 2))


def test_the_see_saw_beats_the_tail_and_still_pushes_when_the_weight_arrives():
    assert S.snap_moment(P, SP) >= .5*D.balance(P)["opening_g_mm"]              # enough to close...
    landed = D.mass_table(P)["gripper"] + 39.7
    assert S.landing_resistance(P, SP, mu=.5) <= .6*landed                       # ...and the drone's weight still wins
    closed, opened = (P.zp + D._r(-P.push_y, P.push_z, t)[1] - P.rod_d/2 for t in (0.0, P.open_deg))
    assert SP.lever_top >= closed                                # it reaches a closed arm at the carrying height
    first = SP.lever_top - opened                                # gripper height at first touch...
    assert not _blocked(P.open_deg, first) and first < 15


def test_the_stub_stays_over_its_see_saw_at_every_arm_angle():
    for t in np.arange(0, P.open_deg + 2.1, 2):
        y = -D._r(-P.push_y, P.push_z, float(t))[0]
        assert abs(y - SP.lever_y) <= SP.lever_w/2 - 2.0, t       # 2 mm for the landing and for yaw
    assert P.stub_x - SP.lever_x[0] >= 8.0 and SP.lever_x[0] > D.BRICK.U


def test_the_station_leaves_the_brick_and_the_fingers_free():
    parts = S.pieces(P, SP)
    for name in ("walls",):
        for q in parts[name]:
            inside_wing = (np.abs(q[:, 1]).min() < 28.3) and q[:, 0].min() < 58 and q[:, 0].max() > -58 and q[:, 2].min() < 64
            assert not inside_wing, name
    assert max(np.abs(q[:, 1]).max() for q in parts["nest"]) <= SP.nest_y + 1e-6


def test_station_parts_are_watertight_and_do_not_stand_on_each_other():
    for name, (solid, _) in S.printed_parts(P, SP).items():
        assert len(solid.Solids()) == 1, name
        assert D.to_mesh(solid).is_watertight, name
    foot = S.footprints(P, SP)
    for i, (a, x) in enumerate(foot):
        for b, y in foot[i + 1:]:
            assert x.intersection(y).area < 1e-6, (a, b)


def test_the_nest_lets_the_brick_lift_straight_out():
    """The teeth lean 23 deg: in a real seat the brick must slide sideways as it lifts, which the ribs forbid."""
    pieces = [q + [D.BRICK.U, 0, 0] for q in S.nest(SP)[0]]
    from brixzle.families.interface import Placement
    seat = np.array(D.FAMILY.seat_pose(D.BRICK, Placement(0, 0))[0])
    pts = D.brick_body().mesh.vertices
    for up in (.5, 2., 4., 8., 15.):
        assert not D.B.inside_any(pts + seat + [0, 0, up], pieces, tol=-.05).any(), up


# --- one run of each flight test (about 40 s) ---------------------------------------------------

def test_it_picks_up_carries_and_places_in_the_sim():
    import sim as M
    st = M.Sim(P, "station"); r = st.pickup(18., -14., 4.)
    assert r["ok"] and r["lifted_mm"] > 100
    s = M.Sim(P, "overhang2"); r = s.place(9., -8., 3.)
    assert r["outcome"] == "seated" and r["away_mm"] > 100
    assert s.carry(.5, 0.)["ok"] and s.carry(1.5, 0.)["ok"]
    assert not s.carry(1., .6, 90.)["ok"]                        # a known limit: a hard sideways pull opens the arms


# --- the printed base ---------------------------------------------------------------------------

def test_the_printed_base_has_a_pocket_for_every_station_part_and_fits_the_bed():
    solid = S.base_plate(P, SP); b = solid.BoundingBox()
    assert len(solid.Solids()) == 1 and D.to_mesh(solid).is_watertight
    assert max(b.xlen, b.ylen) <= 250
    z0 = S.nest(SP)[1]; mesh = D.to_mesh(solid)
    for name, q in S.footprints(P, SP):                            # every part stands on the pocket's floor, at its own height
        pts = [[x, y, z0 + 50] for x, y in (q.centroid.coords[0], *q.buffer(-.5).exterior.coords)]
        hit = mesh.ray.intersects_location(pts, [[0, 0, -1]]*len(pts), multiple_hits=False)[0]
        assert len(hit) == len(pts) and np.allclose(hit[:, 2], z0, atol=1e-3), name


def test_printed_station_parts_stand_inside_their_pockets():
    parts = S.printed_parts(P, SP); foot = dict(S.footprints(P, SP))
    for name in ("nest", "see-saw-stand"):
        b, q = parts[name][0].BoundingBox(), foot[name].bounds
        assert b.xmin >= q[0] - .01 and b.xmax <= q[2] + .01 and b.ymin >= q[1] - .01 and b.ymax <= q[3] + .01, name


def test_a_rough_surface_pickup_that_used_to_jam_now_works():
    """Seed 3000, friction 0.5: with the see-saw's pivot at x = 90 it tilted about 28 deg and one pair never closed."""
    import sim as M
    r = M.Sim(P, "station", friction=.5).pickup(14.301, -14.142, -.151, climb=.05)
    assert r["ok"], r


def test_position_noise_is_seeded_and_off_by_default():
    import sim as M
    assert M.Drone().noise_mm == (0.0, 0.0)
    quiet = M.position_noise(M.Drone(), seed=1, n=5, dt=.1)
    assert not quiet.any()
    noisy = M.Drone(noise_mm=(5.0, 1.0))
    a, b = M.position_noise(noisy, 1, 20000, .01), M.position_noise(noisy, 1, 20000, .01)
    assert np.array_equal(a, b) and not np.array_equal(a, M.position_noise(noisy, 2, 20000, .01))
    assert a.std(0) == pytest.approx([5.0, 5.0, 1.0], rel=.25)
