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


# --- the energy store and the memory question (goal of 2026-12-16, steps 1 and 2) ----------------------------------------------------

def test_press_work_and_the_chosen_toggle_spring():
    import g2_energy as E
    w = E.press_work_mJ()
    assert w["brick weight (placement unload, as simulated)"]["work_mJ"] == pytest.approx(.556, abs=.01)           # the figure in ITERATIONS.md
    assert w["drone + gripper, motors off (pickup landing)"]["work_mJ"] == pytest.approx(1.16, abs=.02)
    n = E.toggle_numbers()
    assert 4. < n["barrier_deg"] < 8.                                       # over-centre, near the closed end
    assert 0.3 < n["closed_hold_Nmm"] <= .5 + .01                           # the soft hold the sim assumed (at most 0.5 mN m)
    assert n["open_hold_Nmm"] > .9                                          # it pushes the arms open
    assert n["spring_len_mm"][1] < E.CHOSEN.L0 - 4                          # a compression spring (never stretched) with room to move, not the rejected extension spring
    assert n["to_close_barrier_mJ"] < w["drone + gripper, motors off (pickup landing)"]["work_mJ"]       # the landing press can charge it


def test_a_push_toggle_without_memory_squeezes_the_arm():
    import g2_prong as P
    s = P.scan(n=600, seed=1)
    assert s["both"] > 0 and s["squeezed_when_both"] == s["both"]           # whenever one stroke can close an open arm and open a closed one, it jams the arm between the prongs
    assert s["closes_open_arm"] < s["opens_closed_arm"]


def test_the_plunger_sim_adds_the_toggle_torque_and_counts_cam_work():
    import g2_plunger as P
    sim = P.PlungerSim(P.Plunger(toggle=(8, 6, 5, 3, .05, 10.), drive_until=True, hold_Nm=0.), where="stack")
    assert sim._tg is not None and sim._tg_barrier == pytest.approx(5.9, abs=.2) and sim.cam_work == 0.
    assert P.PlungerSim(P.Plunger(), where="stack")._tg is None


R = Path(__file__).parent/"results"


@pytest.mark.parametrize("name, expect", [
    ("tg-K1-k1", {"pickup:station": 23, "place:stack": 24, "place:overhang1": 23, "place:overhang2": 22, "place:overhang3": 23}),
    ("tg-K1-k2", {"pickup:station": 24, "place:stack": 23, "place:overhang1": 22, "place:overhang2": 22, "place:overhang3": 23}),
    ("tg-K1-Tc2-To1", {"pickup:station": 24, "place:stack": 14, "place:overhang1": 9, "place:overhang2": 8, "place:overhang3": 6}),
    ("tg-K1-To2-ut0.5", {"place:stack": 23, "place:overhang1": 23, "place:overhang2": 22, "place:overhang3": 23}),
    ("tg-K1-To1.6-ut0.7", {"place:stack": 23, "place:overhang1": 21, "place:overhang2": 19, "place:overhang3": 20}),
])
def test_recorded_toggle_runs_match_iterations_md(name, expect):
    r = json.loads((R/f"{name}.json").read_text())
    assert {k: v["ok"] for k, v in r["summary"].items()} == expect and all(v["n"] == 24 for v in r["summary"].values()) and r["seed"] == 9200
    assert r["plunger"]["toggle"] == [8, 6, 5, 3, .05 if name != "tg-K1-k2" else .1, 10.0]
    assert "uncalibrated" in r["label"] and all("cam_work_mJ" in x for x in r["rows"])


@pytest.mark.parametrize("name,expect", [
    ("rt-tip-A", {"pickup:station": 0, "place:stack": 13, "place:overhang1": 16, "place:overhang2": 15, "place:overhang3": 16}),
    ("rt-tip-K2d", {"pickup:station": 0, "place:stack": 11, "place:overhang1": 15, "place:overhang2": 11, "place:overhang3": 11}),
    ("rt-tip-D1", {"pickup:station": 18, "place:stack": 13, "place:overhang1": 17, "place:overhang2": 14, "place:overhang3": 18}),
])
def test_recorded_release_toggle_runs_match_iterations_md(name, expect):
    r = json.loads((R/f"{name}.json").read_text())
    assert {k: v["ok"] for k, v in r["summary"].items()} == expect and all(v["n"] == 24 for v in r["summary"].values()) and r["seed"] == 9200
    assert r["kind"] == "tip" and r["plunger"]["release_toggle"] is True and "uncalibrated" in r["label"]


def test_the_press_limited_cam_run_used_the_caps_in_the_text():
    r = json.loads((R/"tg-K1-Tc2-To1.json").read_text())
    assert r["plunger"]["T_Nm"] == .002 and r["plunger"]["T_open_Nm"] == .001
    ut = json.loads((R/"tg-K1-To2-ut0.5.json").read_text())["flight"]
    assert ut["unload_thrust"] == .5 and ut["unload_s"] == .8


def test_the_flight_has_an_unload_thrust_that_defaults_to_the_hover_thrust():
    import g2_sim as G
    assert G.Flight().unload_thrust == 1. and G.Flight(unload_thrust=.5).unload_thrust == .5


# --- the fallback: gripper 1 with the rubber-band plate (gripper 2's mount) --------------------------------------------------------------

def test_the_rubber_band_plate_has_no_hole_under_3_mm_and_fits_the_drone():
    import g2_mount as M
    c = M.checks()
    assert c["smallest_hole_mm"] >= 3. and c["thinnest_wall_mm"] >= .8                     # no printed hole under 3 mm; every wall at least 0.8 mm
    assert c["plate_to_frame_mm"] > 1.0                                                    # the plate body clears the Crazyflie frame mesh (the pads touch it on purpose)
    assert abs(c["pad_top_z"] - c["board_underside_z"]) < .1 and c["bounds_mm"][0][2] == -5. # the pads end 0.05 mm under the board
    assert c["mass_g"] == pytest.approx(1.95, abs=.02)


def test_the_fallback_weight_is_computed_from_the_cad_and_is_inside_both_limits():
    import g2_fallback as F
    t = F.mass_table()
    assert t["gripper_ok"] and t["total_ok"]
    assert t["gripper_g"] == pytest.approx(12.77, abs=.05) and t["total_g"] == pytest.approx(37.42, abs=.05)
    assert t["parts_g"]["plate"] == pytest.approx(1.95, abs=.02)


def test_the_fallback_files_exist_and_the_3mf_holds_the_new_plate():
    import zipfile
    d = Path(__file__).parent/"fallback-g1"
    for n in ("gripper-plate", "gripper-arm", "gripper-hub", "gripper-spine", "base-plate", "base-rib", "base-nest", "base-see-saw", "base-see-saw-stand"):
        assert list((d/"stl").glob(f"{n}-x*.stl")) and list((d/"step").glob(f"{n}-x*.step")), n
    z = zipfile.ZipFile(d/"gripper1-rubberband-and-base.3mf")
    cfg = z.read("Metadata/model_settings.config").decode()
    assert "gripper-plate" in cfg and cfg.count("<plate>") == 4
    for n in ("ASSEMBLY.md", "SHOPPING_LIST.md", "BENCH_PLAN.md", "REPORT.md"):
        assert (Path(__file__).parent/n).exists(), n


@pytest.mark.parametrize("seed, expect", [(9800, [48, 46, 45, 44, 44]), (9900, [47, 46, 45, 43, 45])])
def test_recorded_fallback_runs_match_the_report(seed, expect):
    r = json.loads((R/f"fallback-rubberband-{seed}.json").read_text())
    assert r["plate"] == "rubberband" and r["seed"] == seed and r["n"] == 48 and "uncalibrated" in r["label"]
    order = ["pickup:station", "place:stack", "place:overhang1", "place:overhang2", "place:overhang3"]
    assert [r["summary"][k]["ok"] for k in order] == expect
    assert r["flight"] == {"unload_s": .8, "creep": .02, "creep_s": .3} and r["drone"]["att"] == [.2, .004]


def test_the_report_pools_the_two_seeds_as_the_result_files_do():
    import g2_evaluate as E
    tot = {}
    for seed in (9800, 9900):
        for k, v in json.loads((R/f"fallback-rubberband-{seed}.json").read_text())["summary"].items():
            tot[k] = tot.get(k, 0) + v["ok"]
    assert tot == {"pickup:station": 95, "place:stack": 92, "place:overhang1": 90, "place:overhang2": 87, "place:overhang3": 89}
    text = (Path(__file__).parent/"REPORT.md").read_text()
    for ok in tot.values():
        assert f"{ok}/96" in text
    assert E.wilson(90, 96)[0] == pytest.approx(.870, abs=.001)


# --- the heart-cam latch (g2_heart) --------------------------------------------------------------------------------------------------------

def test_the_heart_track_toggles_on_every_full_press():
    import g2_heart as H
    assert [s for s, _, _ in H.cycle(cycles=6)] == ["L", "E", "L", "E", "L", "E"]


def test_the_heart_track_toggles_only_near_the_end_of_the_stroke():
    import g2_heart as H
    th = H.thresholds_coarse(H.Track())
    assert th["E"] is not None and th["L"] is not None
    assert min(th.values()) >= 2.6 and max(th.values()) <= H.B_STROKE - .1        # above a settle spike (the sim's peaks reach r 2.3), below the stop
    for k, stay in ((0, "E"), (1, "L")):
        for r in (1.0, 2.0, 2.4):
            assert H._after(H.Track(), k, r) == stay, (k, r)


def test_the_follower_rests_in_the_pocket_after_the_latching_press():
    import g2_heart as H
    f = H.Follower(H.Track(), -2.1); H.press(f, H.B_STROKE)
    assert abs(f.p[1] - H.s_of_r(H.L_REST)) < .05 and H.r_of_s(f.p[1]) > H.L_REST - .03        # the plunger cannot extend below L while latched


def test_the_heart_track_is_printable():
    import g2_heart as H
    p = H.printed(); c = H.clearances()
    assert min(p["left_channel"], p["right_channel"], p["pocket"]) >= 1.0 and min(p["left_lobe"], p["right_lobe"]) >= .8 and p["pocket_depth"] >= .8
    assert c["over_ridge"] >= .5 and c["pocket_gap"] >= .6 and c["ceiling_to_wall"] >= .5


def test_the_heart_track_survives_a_tip_that_starts_off_centre():
    import g2_heart as H
    r = H.robustness(trials=4)
    assert r["full"] == 1. and r["short"] == 1.


@pytest.mark.parametrize("name,expect,B", [
    ("heart-1", {"pickup:station": 22, "place:stack": 23, "place:overhang1": 20, "place:overhang2": 21, "place:overhang3": 20}, 2.3),
    ("heart-5", {"pickup:station": 24, "place:stack": 24, "place:overhang1": 22, "place:overhang2": 21, "place:overhang3": 21}, 3.0),
])
def test_recorded_heart_runs_match_iterations_md(name, expect, B):
    r = json.loads((R/f"{name}.json").read_text())
    assert {k: v["ok"] for k, v in r["summary"].items()} == expect and all(v["n"] == 24 for v in r["summary"].values()) and r["seed"] == 9200
    assert r["kind"] == "kin" and r["plunger"]["heart"] is True and r["plunger"]["B"] == B and r["plunger"].get("dwell_s", 0.) == 0. and "uncalibrated" in r["label"]


def test_the_chosen_track_is_the_one_in_the_heart_5_run():
    import dataclasses
    import g2_heart as H
    r = json.loads((R/"heart-5.json").read_text())
    assert all(abs(r["plunger"]["heart_track"][k] - v) < 1e-9 for k, v in dataclasses.asdict(H.Track()).items())


# --- the heart-cam latch as CAD (g2_latch_cad) ---------------------------------------------------------------------------------------------

def test_the_lobe_slot_matches_the_cam_events():
    import g2_latch_cad as C
    lt = C.lobe_travel()
    assert C.slot_height() == pytest.approx(lt["full"] + 2.0 + C.R_CLOSE - C.R_OPEN)           # two rod radii plus the lost motion between the closing and opening events
    assert lt["close_drive"] <= 3.0 - C.R_CLOSE - .15                                           # the stroke after the closing event (B 3.0) takes an open arm past the toggle barrier with 0.15 mm to spare (0.18 mm with the stock Lee spring, whose barrier is only 4 deg; 0.72 mm with the custom one)
    assert lt["z_closed"] - lt["z_open"] == pytest.approx(lt["full"])
    y0, y1 = C.lobe_y_range()
    assert min(abs(y0), abs(y1)) - 1.2 - 1.15 >= 1.0                                            # at least 1 mm of yoke between a slot and the rod's bore


def test_the_lobe_rods_clear_the_other_arms_and_the_hubs():
    import g2_latch_cad as C
    assert C.lobe_clearance() >= .3                                                             # shapely, over the arm's whole travel
    import design as D
    assert C.arm_profile2().geom_type == "Polygon" and C.arm_profile2().area > D.arm_profile(D.Params()).area


def test_the_track_maps_to_the_rockers_arc():
    import math
    import g2_latch_cad as C
    x, z = C.polar(0.0, 0.0)
    assert math.hypot(x - C.PIV[0], z - C.PIV[1]) == pytest.approx(C.R_OUT)
    x1, z1 = C.polar(0.0, 26.0*math.radians(10.0))                                              # 10 deg of arc: the tip's start is 10 deg from straight down, so this is straight down
    assert x1 == pytest.approx(C.PIV[0]) and z1 == pytest.approx(C.PIV[1] - C.R_OUT)
    for r in (0.0, 1.5, 3.0):                                                                   # the rocker's angle gives the track's s: s = 26 atan(r / 4) mm
        assert math.radians(C.phi_of_r(r))*C.R_OUT == pytest.approx(__import__("g2_heart").s_of_r(r))


def test_recorded_latch_checks_have_no_collisions_and_the_weight_is_known():
    r = json.loads((R/"latch"/"latch-checks.json").read_text())
    assert all(v == [] for k, v in r["interference"].items() if k != "pressed to the stop, open")      # the one listed state is the slot working: the plunger at the stop with the arms still open
    assert r["interference"]["pressed to the stop, open"] and all(h[0].endswith("lobe rod") and h[1] == "latch/yoke" for h in r["interference"]["pressed to the stop, open"])
    assert r["sweep"] == []
    assert min(v for k, v in r["brick_clearance_mm"].items()) >= 1.0
    assert r["lobe_clearance_mm"] >= .3 and "predicted" in r["label"] and "not weighed" in r["label"]
    assert 11.5 < r["mass_total_g"] < 12.5                                                      # no steel nuts on the heart gripper (14.96 g with them; iteration 53)


def test_the_latch_files_are_exported():
    for n in ("g2_spine", "g2_heart_plate", "g2_rocker", "g2_tpu_strip", "g2_yoke", "g2_tip_ball"):
        assert (R/"latch"/f"{n}.stl").stat().st_size > 1000
        if n != "g2_heart_plate":
            assert (R/"latch"/f"{n}.step").stat().st_size > 1000


@pytest.mark.parametrize("name,seed,expect", [
    ("heart-confirm-9810", 9810, {"pickup:station": 45, "place:stack": 47, "place:overhang1": 44, "place:overhang2": 45, "place:overhang3": 44}),
    ("heart-confirm-9910", 9910, {"pickup:station": 46, "place:stack": 44, "place:overhang1": 45, "place:overhang2": 46, "place:overhang3": 44}),
    ("g1-baseline-9810", 9810, {"pickup:station": 48, "place:stack": 44, "place:overhang1": 42, "place:overhang2": 44, "place:overhang3": 44}),
    ("g1-baseline-9910", 9910, {"pickup:station": 48, "place:stack": 45, "place:overhang1": 42, "place:overhang2": 43, "place:overhang3": 44}),
])
def test_recorded_heart_confirms_and_their_gripper1_baselines_match_iterations_md(name, seed, expect):
    r = json.loads((R/f"{name}.json").read_text())
    assert r["seed"] == seed and {k: v["ok"] for k, v in r["summary"].items()} == expect and all(v["n"] == 48 for v in r["summary"].values()) and "uncalibrated" in r["label"]
    text = (R/"ITERATIONS.md").read_text()
    if name.startswith("heart"):
        assert r["plunger"]["heart"] is True and r["plunger"].get("dwell_s", 0.) == 0.
        pooled = {k: sum(json.loads((R/f"heart-confirm-{s}.json").read_text())["summary"][k]["ok"] for s in (9810, 9910)) for k in expect}
        assert list(pooled.values()) == [91, 91, 89, 91, 88] and all(f"| {v} (" in text for v in pooled.values())


def test_the_heart_assembly_video_moves_the_arms_with_the_slot():
    import g2_heart_assembly_video as V
    pr = V.press_profile()
    assert pr[0][1] == 30. and pr[-1][1] == 30. and max(r for r, _, _ in pr) <= 3.0 + 1e-9
    latched = [a for r, a, lab in pr if lab.startswith("Latched")]
    assert latched and all(a == 0. for a in latched)                                           # closed while carrying
    first_close = next(i for i, (r, a, _) in enumerate(pr) if a < 30.)
    assert pr[first_close][0] > 0.3                                                            # nothing moves before the slot's lower face meets the rod
    assert V.arm_push_deg(1.5, True) == pytest.approx(14.9, abs=.3) and V.arm_push_deg(1.0, False) > 5.9        # mid-stroke and the opening push


def test_the_heart_sim_video_clips_come_from_the_recorded_run():
    import g2_heart_sim_video as S
    res, cl = S.clips()
    assert len(cl) == 6 and res["seed"] == 9810
    pk, ok1, bad1 = S.pick(res["rows"])
    assert pk["ok"] and ok1["ok"] and not bad1["ok"] and bad1["where"] == "overhang1"


# --- the over-centre springs as buildable parts (g2_toggle_cad, g2_latch_cad; heart gripper 2 v2) -------------------------------------------

def test_the_first_toggle_spring_could_not_be_built_and_the_chosen_one_can():
    import g2_energy as EN
    import g2_toggle_cad as T
    k1 = EN.CHOSEN                                                                              # K1: A (8, 6), B (5, 3), 10 mm free: post A in the tie rod's path, spring at its solid length
    assert T.evaluate(k1.a_y, k1.a_z, k1.b_y, k1.b_z, k1.k, k1.L0) is None
    ay, az = T.CHOSEN["a"]
    m = T.tie_pivot(ay, az, T.CHOSEN["k"], T.CHOSEN["L0"], solid=T.CHOSEN["solid"], od=T.CHOSEN["od"])
    assert m is not None and 3.5 <= m["barrier"] <= 5.0 and 0.3 <= m["closed_hold"] <= 0.45 and m["open_hold"] >= 0.6 and m["to_close_mJ"] <= 0.4
    assert m["min_len"] >= T.CHOSEN["solid"] + 1.0 and m["max_len"] <= T.CHOSEN["L0"] - 0.4 and m["swing"] <= 28.0
    assert T.STOCK_TOGGLE["part"] == "CI 008C 05" and T.STOCK_TOGGLE["k"] == pytest.approx(0.159, abs=0.001) and T.STOCK_TOGGLE["L0"] == 12.7          # a Lee Spring stock part (catalogue row, 2026-12-17)


def test_the_stock_toggle_still_toggles_over_the_catalogues_free_length_tolerance_and_a_10_percent_rate():
    import itertools
    import g2_toggle_cad as T
    from g2_toggle import Toggle
    ay, az = T.CHOSEN["a"]
    for ks, dl in itertools.product((0.9, 1.0, 1.1), (-0.5, 0.0, 0.5)):                          # Lee's free length tolerance is +-0.02 in (0.5 mm); the rate's +-10% is a guess
        t = Toggle(ay, az, *T.TIE, T.CHOSEN["k"]*ks, T.CHOSEN["L0"] + dl + T.SEAT); th = T.THS; E = t.energy(th); tau = t.torque(th)
        assert 3.5 <= th[int(E.argmax())] <= 5.0 and 0.2 <= -tau[0] <= 0.55 and tau[-1] >= 0.2                 # still over-centre: it holds closed and pushes open (the open hold drops to 0.22 at the short end)


def test_the_stock_return_spring_fits_the_press_window_at_the_toggles_hold_range():
    import g2_energy as EN
    import g2_latch_cad as C
    k = C.RET["k"]
    assert C.RET["part"] == "CI 008C 07" and k == pytest.approx(0.126, abs=0.001) and C.RET["L0"] == 15.88
    for hold in (0.25, 0.36, 0.49):                                                                                     # the toggle's closed hold over its tolerances
        lo, hi = EN.plunger_window(hold_Nmm=hold, preload_N=0.0)["lean"]["rate_range_N_per_mm"]
        assert lo <= 0.9*k and 1.1*k <= hi                                                                      # with the rate +-10% (predicted, quasi-static 2D, the drone leaning half its weight)
    gap = C.ret_top() - C.yoke_zc()
    assert 0 <= C.RET["L0"] - gap <= 0.2 and gap - 3.0 > C.RET["solid"]


def test_the_toggle_parts_exist_and_do_not_touch_anything_over_the_swing():
    import g2_latch_cad as C
    hits = C.toggle_interference(angles=(0.0, 9.0, 20.0, 30.0))
    assert hits == []
    names = {n for g in C.assembly2(deg=9.0).values() for n, _, _ in g}
    assert {"toggle ring P", "toggle ring M", "toggle spring P", "toggle spring M"} <= names
    sp, _ = C.spine_solid()
    assert sp.isValid() and sp.BoundingBox().ymax > 21.0 and sp.BoundingBox().ymin < -21.0      # the brackets reach out to both springs' fixed ends


def test_the_mass_table_counts_the_toggle_springs_rings_and_collars():
    import g2_latch_cad as C
    t = C.mass_table()
    assert any("toggle spring" in k for k in t) and any("collar" in k for k in t)
    assert sum(v for k, v in t.items() if "toggle" in k or "collar" in k) < 1.0               # grams: small parts


def test_recorded_latch_checks_include_the_toggle_springs_with_no_overlaps():
    r = json.loads((R/"latch"/"latch-checks.json").read_text())
    t = r["toggle"]
    assert t["interference"] == [] and t["angles_deg"] == [0.0, 9.0, 15.0, 22.0, 30.0] and "predicted" in t["label"]
    assert t["geometry"]["a"] == [19.0, 10.0] and t["geometry"]["L0"] == 12.7 and t["metrics"]["barrier"] == pytest.approx(4.0)
    assert 0.3 <= t["metrics"]["closed_hold"] <= 0.45 and t["metrics"]["open_hold"] >= 0.6
    assert any("toggle spring" in k for k in r["mass_g"]) and 11.5 < r["mass_total_g"] < 12.5
    for n in ("g2_toggle_ring", "g2_toggle_collar"):
        assert (R/"latch"/f"{n}.stl").stat().st_size > 1000


def test_the_new_toggle_run_on_the_old_seed_matches_iterations_md():
    r = json.loads((R/"toggle-tie-9810.json").read_text())
    assert r["seed"] == 9810 and r["plunger"]["toggle"] == [15.5, 10.0, 8.0, 3.5, 0.05, 14.2] and all(v["n"] == 48 for v in r["summary"].values()) and "uncalibrated" in r["label"]
    assert {k: v["ok"] for k, v in r["summary"].items()} == {"pickup:station": 46, "place:stack": 47, "place:overhang1": 45, "place:overhang2": 46, "place:overhang3": 44}
    old = json.loads((R/"heart-confirm-9810.json").read_text())                                        # same seed, same samples, the first (unbuildable) toggle
    assert old["plunger"]["toggle"] == [8, 6, 5, 3, 0.05, 10.0]
    assert "toggle-tie-9810" in (R/"ITERATIONS.md").read_text()


def test_the_heart_parts_table_lists_every_printed_part_and_the_carbon_fits_one_rod():
    t = json.loads((Path(__file__).parent/"heart-g2"/"parts.json").read_text())["parts"]
    assert {"arm", "hub", "spine", "mount-plate", "heart-plate", "rocker", "yoke", "tip-ball", "tpu-strip", "toggle-ring", "toggle-collar"} == set(t)
    assert t["arm"]["count"] == 4 and t["toggle-ring"]["count"] == 2 and t["toggle-collar"]["count"] == 4 and t["tpu-strip"]["material"] == "TPU"
    for n, v in t.items():
        assert (Path(__file__).parent/"heart-g2"/"stl"/f"{n}-x{v['count']}.stl").stat().st_size > 500
    import g2_latch_cad as C                                                                           # puts gripper 1's folder on the path
    import design as D
    rods = sum(l for _, l in D.rods(D.Params())) + sum(l for _, l in C.lobe_rods()) + 2*(14.0)
    assert rods < 1219                                                                                # one 48 in rod holds one gripper's rods several times over
    text = (Path(__file__).parent/"SHOPPING_LIST_BOTH.md").read_text()
    assert "680 mm" in text and "McMaster" in text and "DragonPlate" in text


def test_the_eval_can_run_without_the_steel_nuts_through_an_environment_variable():
    import os
    import subprocess
    code = "import g2_plunger_eval, design as D; print(D.mass_table(D.Params())['parts']['M4 nuts x4'])"
    here = Path(__file__).parent
    run = lambda env: float(subprocess.run([sys.executable, "-c", code], cwd=here, env={**os.environ, **env}, capture_output=True, text=True, check=True).stdout.split()[-1])
    assert run({}) == pytest.approx(4*0.73)                                           # default: gripper 1's nuts
    assert run({"G2_NUT_G": "0"}) == 0.0                                              # the run of the heart gripper without nuts (a weight diet: 2.92 g)


def test_the_return_spring_window_needs_the_drone_to_lean_on_the_plunger():
    import g2_energy as EN
    w = EN.plunger_window(hold_Nmm=0.555)                                                       # the chosen toggle spring's closed hold, predicted, quasi-static 2D
    assert w["open_force_N"] == pytest.approx(2*0.555/6.5, rel=1e-6)                           # two lobes, 6.5 mm horizontal lever at the closed end
    assert w["no_lean"]["rate_range_N_per_mm"] is None                                         # with the brick's weight alone no spring both opens the arms and lets the press reach the stop
    lo, hi = w["lean"]["rate_range_N_per_mm"]
    assert 0.05 < lo < hi < 0.2                                                                  # with half the drone's weight on the plunger there is a window, at a preload of 0.07 N
    soft = EN.plunger_window(hold_Nmm=0.44)                                                     # a 0.04 N/mm toggle spring: a softer hold, a smaller opening force
    assert soft["open_force_N"] < w["open_force_N"]


@pytest.mark.parametrize("name,seed,expect", [
    ("nonuts-9810", 9810, {"pickup:station": 46, "place:stack": 47, "place:overhang1": 47, "place:overhang2": 47, "place:overhang3": 45}),
    ("nonuts-9920", 9920, {"pickup:station": 47, "place:stack": 46, "place:overhang1": 46, "place:overhang2": 46, "place:overhang3": 45}),
])
def test_recorded_runs_without_the_steel_nuts_match_iterations_md(name, seed, expect):
    r = json.loads((R/f"{name}.json").read_text())
    assert r["seed"] == seed and {k: v["ok"] for k, v in r["summary"].items()} == expect and all(v["n"] == 48 for v in r["summary"].values()) and "uncalibrated" in r["label"]
    assert r["plunger"]["toggle"] == [15.5, 10.0, 8.0, 3.5, 0.05, 14.2] and name in (R/"ITERATIONS.md").read_text()
    pooled = [sum(json.loads((R/f"nonuts-{s_}.json").read_text())["summary"][k]["ok"] for s_ in (9810, 9920)) for k in expect]
    assert pooled == [93, 93, 93, 93, 90]


def test_the_parts_table_says_how_each_part_lies_and_only_the_spine_needs_real_support():
    t = json.loads((Path(__file__).parent/"heart-g2"/"parts.json").read_text())["parts"]
    assert all("orientation" in v and "overhang_area_mm2" in v and "NOT a slicer" in v["supports"] for v in t.values())
    assert t["spine"]["overhang_area_mm2"] > 100 and all(v["overhang_area_mm2"] < 50 for n, v in t.items() if n != "spine")
    import g2_latch_cad as C
    assert C.HEART_NUTS == 0 and not any(n.startswith("nut") for g in C.assembly2().values() for n, _, _ in g)


def test_the_slice_summary_agrees_with_the_cad_masses_and_the_project_file_exists():
    h = Path(__file__).parent/"heart-g2"
    r = json.loads((h/"slice-summary.json").read_text()); p1 = r["plate_1_pla_18_parts"]
    assert "not printed" in r["label"] and "02.09.02.65" in r["label"]
    assert p1["without_supports"]["support_features"] == 0 and p1["with_tree_supports_on_spine"]["support_features"] > 0
    assert p1["without_supports"]["filament_g"] == pytest.approx(r["cad_printed_pla_g_at_100pct"], rel=0.03)        # the slicer's mass is within 3% of the CAD's at 100% infill
    assert p1["with_tree_supports_on_spine"]["filament_g"] > p1["without_supports"]["filament_g"] + 1.0
    assert (h/"heart-gripper.3mf").stat().st_size > 50000
    lp = r["light_profile"]                                                                                         # the light print profile saves some PLA but only a little: the parts are thin
    assert 0.2 < lp["saving_vs_100pct_without_supports_g"] < 1.0
    assert lp["plate_1_pla_18_parts"]["without_supports"]["filament_g"] < p1["without_supports"]["filament_g"]


def test_the_pivot_screw_is_an_m2_by_6_with_its_head_on_the_wall():
    import g2_latch_cad as C
    s, _ = C.parts()["pivot screw"]
    bb = s.BoundingBox()
    assert bb.ymin == pytest.approx(C.Y_WALL[0] - 1.6, abs=0.01) and bb.ymax == pytest.approx(C.Y_ROCK[1] + 1.3, abs=0.01)
    assert C.Y_ROCK[1] + 1.3 - C.Y_WALL[0] == pytest.approx(5.6, abs=0.01) and C.Y_ROCK[1] + 1.3 - C.Y_WALL[0] <= 6.0       # shaft under the head: fits a 6 mm screw
    assert not C.sweep(rs=(0.0, 1.5, 3.0))                                                                                  # the head touches no other latch part over the stroke


# --- the stock-spring redesign (iteration 61) ----------------------------------------------------------------------------------------------

@pytest.mark.parametrize("name, seed, margin, expect", [
    ("stock-springs-9810", 9810, None, {"pickup:station": 46, "place:stack": 44, "place:overhang1": 42, "place:overhang2": 43, "place:overhang3": 42}),
    ("stock-springs-9920", 9920, None, {"pickup:station": 48, "place:stack": 41, "place:overhang1": 45, "place:overhang2": 44, "place:overhang3": 45}),
    ("stock-springs-open7-9810", 9810, 7.0, {"pickup:station": 46, "place:stack": 47, "place:overhang1": 47, "place:overhang2": 47, "place:overhang3": 47}),
    ("stock-springs-open7-9920", 9920, 7.0, {"pickup:station": 48, "place:stack": 45, "place:overhang1": 45, "place:overhang2": 45, "place:overhang3": 47})])
def test_recorded_stock_spring_runs_match_iterations_md(name, seed, margin, expect):
    r = json.loads((R/f"{name}.json").read_text())
    assert r["seed"] == seed and all(v["n"] == 48 for v in r["summary"].values()) and "uncalibrated" in r["label"]
    assert r["plunger"]["toggle"] == pytest.approx([19.0, 10.0, 8.0, 3.5, 0.15937, 14.9]) and r["plunger"].get("toggle_margin_open") == margin
    assert {k: v["ok"] for k, v in r["summary"].items()} == expect


def test_driving_the_opening_further_is_what_the_small_barrier_needed():
    short = [json.loads((R/f"stock-springs-{s}.json").read_text()) for s in (9810, 9920)]
    long_ = [json.loads((R/f"stock-springs-open7-{s}.json").read_text()) for s in (9810, 9920)]
    place = ("place:stack", "place:overhang1", "place:overhang2", "place:overhang3")
    tot = lambda rs: sum(r["summary"][k]["ok"] for r in rs for k in place)
    assert tot(long_) - tot(short) >= 15                                                     # 368 of 384 placements against 349
    import g2_latch_cad as C
    lt = C.lobe_travel()
    assert lt["open_drive_to_deg"] == pytest.approx(lt["barrier_deg"] + C.OPEN_MARGIN_DEG) and lt["open_drive"] < C.R_OPEN - 0.5      # the plunger's fall (2.1 mm) allows the longer drive


def test_the_return_spring_sits_in_a_counterbore_and_a_pocket_without_touching_anything():
    import g2_latch_cad as C
    sp, _ = C.spine_solid(); y, zc, _ = C.yoke_solid()
    spring = C.parts(0.0, 0.0)["return spring"][0]
    assert sp.intersect(spring).Volume() < 1e-3 and y.intersect(spring).Volume() < 1e-3                  # the tube sits in the pocket and the counterbore without cutting into either
    assert C.ret_top() - zc == pytest.approx(C.RET["L0"] - C.RET_SLACK)
