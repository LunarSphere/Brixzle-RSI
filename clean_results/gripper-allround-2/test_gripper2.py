"""Tests of gripper 2 and of the tilted baseline run of gripper 1 (#249). Run: uv run pytest clean_results/gripper-allround-2 -q"""
import json
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))


def test_error_samples_stay_inside_the_brick_window_and_the_tilt_cone():
    import g2_evaluate as E
    s = np.array(E.window_samples(200, seed=3))
    assert s.shape == (200, 6)
    assert np.abs(s[:, 0]).max() <= 29 and np.abs(s[:, 1]).max() <= 28          # along, across (mm)
    assert np.abs(s[:, 2]).max() <= 5                                            # yaw (deg)
    assert 5 <= s[:, 3].min() and s[:, 3].max() <= 40                            # release height (mm)
    assert np.hypot(s[:, 4], s[:, 5]).max() <= 5 + 1e-9                          # pitch and roll together (deg)
    assert np.hypot(s[:, 4], s[:, 5]).max() > 4                                  # and it really reaches the edge
    assert E.window_samples(5, seed=3) == E.window_samples(5, seed=3) != E.window_samples(5, seed=4)
    d = np.array(E.disc_samples(200, 30, seed=3))
    assert np.hypot(d[:, 0], d[:, 1]).max() <= 30 and np.hypot(d[:, 4], d[:, 5]).max() <= 5 + 1e-9


def test_gripper_1_baseline_accepts_tilt_and_starts_the_drone_tilted():
    import g2_sim as G
    s = G.Sim(where="stack")
    s.place(0., 0., 0., roll=5., pitch=0., t_max=.01)
    assert np.degrees(np.linalg.norm(s.pose()[1].as_rotvec())) == pytest.approx(5., abs=.6)
    p = G.Sim(where="station")
    p.pickup(0., 0., 0., roll=0., pitch=4., t_max=.01)
    assert np.degrees(np.linalg.norm(p.pose()[1].as_rotvec())) == pytest.approx(4., abs=.6)


def test_tab_sim_builds_and_runs_a_seated_pickup(tmp_path, monkeypatch):
    import g2_tabs as G

    monkeypatch.setattr(G, "RUNS", tmp_path)
    sim = G.TabSim()
    for side in "PM":
        arm = sim.m.geom(f"{side}0_0")
        for station in range(2):
            tab = sim.m.geom(f"tab_{side}{station}")
            assert tab.bodyid == arm.bodyid
            assert tab.contype == arm.contype
            assert tab.conaffinity == arm.conaffinity

    result = sim.pickup_seated(dy=0)
    assert {
        "sink_mm", "arms_stall_deg", "arms_climb_5_deg", "arms_climb_12_deg",
        "hang_off_mm", "hang_deg", "lifted_mm", "lifted",
    } <= result.keys()
    [saved] = tmp_path.glob("gripper2-*-tabs-*/result.json")
    assert json.loads(saved.read_text()) == result


def test_the_mip_graph_is_a_connected_graph_with_the_papers_states():
    import g2_mip as G
    g = G.mip_graph()
    assert g.states == ["open", "closed", "holding"] and len(g.transitions) == 3
    assert {s.name for s in g.springs} == {"k_b", "k_theta", "k_s1", "k_s2"}
    assert g.to_dict()["transitions"][0]["threshold_N"] == pytest.approx(.42)


def test_eq_8_is_the_derivative_of_the_beam_and_tube_energy():
    """The printed F_d (eq. 8) must be dE/dd of E_b + E_t (eqs. 2, 3): the one self-check the paper's equations allow."""
    import g2_mip as G
    d = np.linspace(0., 12e-3, 241); th0, gam, kb = np.radians(25.), .85, 800.
    f = G.downward_force(d, kb, th0, gam)
    de = np.gradient(G.beam_and_tube_energy(d, kb, th0, gam), d)
    assert np.allclose(f[2:-2], de[2:-2], rtol=2e-3, atol=2e-3)


def test_the_embedded_graph_solver_traces_a_slider_crank():
    import g2_graph as GR
    g = GR.Graph("crank", [GR.Joint("O", "ground"), GR.Joint("C", "revolute"), GR.Joint("P", "prismatic", slide=((0., 0.), (0., 1.)))],
                 [GR.Link("crank", "O", "C", 10.), GR.Link("rod", "C", "P", 30.)]).validate()
    e = GR.Embedding(g, {"O": (20., 0.), "C": (20., 10.), "P": (0., 10.)})
    out = e.trace(lambda a: {"C": (20. + 10*np.sin(a), 10*np.cos(a))}, np.radians([0., 30., 60.]))
    assert all(w < 1e-6 for _, w in out)
    assert out[1][0]["P"][0] == pytest.approx(0., abs=1e-6)              # P stays on its guide
    assert out[1][0]["P"][1] == pytest.approx(10*np.cos(np.radians(30.)) + np.sqrt(900 - (20 + 10*np.sin(np.radians(30.)))**2), abs=1e-4)


def test_ring_pad_contact_sink_falls_as_the_arm_opens():
    """Predicted, quasi-static 2D: the nut ring on the tail touches the brick sooner when the arm is open, so sinking closes it."""
    import g2_padkin as K
    c = dict(K.curve(K.pad_points(-10., 0., 3.)))
    assert c[30.0] == pytest.approx(6.7, abs=.3) and c[0.0] == pytest.approx(14.1, abs=.3)
    assert all(a > b for a, b in zip(list(c.values())[:-1], list(c.values())[1:]))


def test_config_map_has_a_closed_window_and_a_beam_stop():
    """Predicted, quasi-static 2D: the closed arm is free for 0 mm of sink and collides by 12 mm (the beam lands on the wing rim)."""
    import design as D
    import g2_config as C
    pcs = D.arm_pieces(C.P)[:3]
    assert C.free(pcs, 0., 0.) and C.free(pcs, 0., 6.) and not C.free(pcs, 0., 12.)
    assert not C.free(pcs, 0., -5.) and C.free(pcs, 30., -5.)          # closed fingers land on the wing top; open ones clear it


def test_toggle_torque_is_bistable_with_a_barrier_between_the_stops():
    import g2_toggle as T
    t = T.Toggle(-.311, -14.808, -1.49, -3.719, .216, 18.022)
    p = T.profile(t)
    assert 15 < p["barrier_deg"] < 25 and p["closed_hold"] > 1 and p["open_hold"] > 1
    assert t.torque(5.) < 0 < t.torque(28.)                           # closes below the barrier, opens above it


def test_ideal_plunger_latch_and_lost_motion_cam_pick_up_and_place_at_no_error():
    """Simulated, uncalibrated contact, ideal plunger, latch and cam, no position error, one parameter set: it closes on the brick,
    lifts it, and after the carried brick is set on the stack it opens and the drone flies away from a seated brick."""
    import g2_plunger as P
    from g2_tabs import Flight
    cfg = dict(c=-.5, B=3.5, latch=3., r_close=.3, r_open=2.5)
    r = P.PlungerSim(P.Plunger(**cfg)).pickup_seated(save=False, t_max=12)
    assert r["lifted_mm"] > 30 and r["hang_off_mm"] < 6 and r["hang_deg"] < 8
    q = P.PlungerSim(P.Plunger(start_latched=True, **cfg), where="stack").place(t_max=14, fl=Flight(unload_s=.5))
    assert q["outcome"] == "seated" and q["away_mm"] > 100


def test_station_with_ideal_plunger_picks_up_30_mm_off():
    """Simulated, uncalibrated contact, ideal plunger, latch and cam, a stiffer attitude loop (a guess): gripper 1's station centres the drone
    and the plunger closes the arms; the brick is lifted and hangs near where the fingers carry it."""
    import g2_plunger as P
    import g2_sim as G
    s = P.PlungerSim(P.Plunger(c=-.5, B=3.5, latch=3., r_close=.8, r_open=2.5), where="station", station=G.S.StationParams(down=-8.), drone=G.Drone(att=(.2, 4e-3)))
    r = P.station_pickup(s, dx=-30)
    assert r["ok"] and r["hang_off_mm"] < 3 and r["rest"] == 3.0


def test_plunger_group_fits_the_mass_budget():
    import g2_weight as W
    t = W.totals()
    assert 1.0 < t["extra_g"] < 3.5                      # a guessed part list, not a design: only the order of magnitude is checked
    assert t["gripper_g"] <= t["gripper_limit_g"] and t["total_g"] <= 40.0



def test_confirm_9400_record_matches_its_summary():
    """The recorded fresh-seed confirm (simulated, uncalibrated contact, ideal plunger): the summary counts equal the per-sample rows."""
    r = json.loads((Path(__file__).parent/"results"/"confirm-9400.json").read_text())
    assert r["seed"] == 9400 and r["n"] == 48 and "ideal" in r["label"]
    for key, s in r["summary"].items():
        task, where = key.split(":")
        rows = [x for x in r["rows"] if x["task"] == task and x["where"] == where]
        assert s["n"] == len(rows) == 48 and s["ok"] == sum(x["ok"] for x in rows)
    assert [r["summary"][k]["ok"] for k in ("pickup:station", "place:stack", "place:overhang1", "place:overhang2", "place:overhang3")] == [42, 47, 46, 46, 48]


def test_confirm_9500_record_matches_its_summary():
    r = json.loads((Path(__file__).parent/"results"/"confirm-9500.json").read_text())
    assert r["seed"] == 9500 and r["n"] == 48 and r["plunger"]["open_after_unlatch"] is True
    for key, s in r["summary"].items():
        task, where = key.split(":")
        rows = [x for x in r["rows"] if x["task"] == task and x["where"] == where]
        assert s["n"] == len(rows) == 48 and s["ok"] == sum(x["ok"] for x in rows)
    assert [r["summary"][k]["ok"] for k in ("pickup:station", "place:stack", "place:overhang1", "place:overhang2", "place:overhang3")] == [43, 45, 45, 44, 44]


def test_confirm_9600_record_matches_its_summary():
    r = json.loads((Path(__file__).parent/"results"/"confirm-9600.json").read_text())
    assert r["seed"] == 9600 and r["n"] == 48 and r["plunger"]["k_stop"] == 300
    for key, s in r["summary"].items():
        task, where = key.split(":")
        rows = [x for x in r["rows"] if x["task"] == task and x["where"] == where]
        assert s["n"] == len(rows) == 48 and s["ok"] == sum(x["ok"] for x in rows)
    assert [r["summary"][k]["ok"] for k in ("pickup:station", "place:stack", "place:overhang1", "place:overhang2", "place:overhang3")] == [46, 44, 44, 44, 45]


def test_gripper1_baseline_9600_record_matches_its_summary():
    r = json.loads((Path(__file__).parent/"results"/"g1-baseline-9600.json").read_text())
    assert r["seed"] == 9600 and r["n"] == 48 and "gripper 1" in r["label"]
    for key, s in r["summary"].items():
        task, where = key.split(":")
        rows = [x for x in r["rows"] if x["task"] == task and x["where"] == where]
        assert s["n"] == len(rows) == 48 and s["ok"] == sum(x["ok"] for x in rows)
    assert [r["summary"][k]["ok"] for k in ("pickup:station", "place:stack", "place:overhang1", "place:overhang2", "place:overhang3")] == [48, 46, 43, 44, 44]


def test_confirm_9700_and_its_gripper1_baseline_match_their_summaries():
    for name, label, counts in (("confirm-9700.json", "ideal", [45, 44, 46, 46, 46]), ("g1-baseline-9700.json", "gripper 1", [48, 44, 43, 44, 46])):
        r = json.loads((Path(__file__).parent/"results"/name).read_text())
        assert r["seed"] == 9700 and r["n"] == 48 and label in r["label"]
        for key, s in r["summary"].items():
            task, where = key.split(":")
            rows = [x for x in r["rows"] if x["task"] == task and x["where"] == where]
            assert s["n"] == len(rows) == 48 and s["ok"] == sum(x["ok"] for x in rows)
        assert [r["summary"][k]["ok"] for k in ("pickup:station", "place:stack", "place:overhang1", "place:overhang2", "place:overhang3")] == counts
