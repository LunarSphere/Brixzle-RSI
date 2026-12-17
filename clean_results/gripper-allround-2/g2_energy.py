"""Gripper 2, step 1 of the printable-design goal: the energy budget and the over-centre (toggle) spring that stores the opening energy (#249).

Predicted, quasi-static 2D; nothing here is a sim result. Uses `g2_toggle.Toggle` (a steel compression spring between a post on the hub and a
post on the arm: the arm has two stable ends). Run: .venv/bin/python clean_results/gripper-allround-2/g2_energy.py
"""
import itertools
import math

import numpy as np

from g2_toggle import Toggle

G = 9.81
DRONE_G, GRIPPER_G, BRICK_G = 39.7, 11.757, 24.654      # drone as in g2_sim.Drone, gripper 1 (design.py), the brick
STROKE_MM = 2.3                                         # plunger stroke B of the 9700 confirm
OPEN_DEG = 30.0
CHOSEN = Toggle(a_y=8., a_z=6., b_y=5., b_z=3., k=.05, L0=10.0)       # K1: steel compression spring, 0.05 N/mm, 10 mm free, squeezed to 4.2 to 5.2 mm (a rejected first pick was an extension spring that only changed length by 0.2 mm: far too sensitive to print tolerance)


def press_work_mJ():
    """What a press can put in: force over the stroke. Three forces: the brick's weight (the sim's 'unload': the thrust carries the empty
    drone, so only the brick's weight is left to push on the plunger), the drone and gripper with the motors off (the pickup landing), and
    all three with the motors off (a placement with the thrust cut, not simulated)."""
    s = STROKE_MM*1e-3
    f = {"brick weight (placement unload, as simulated)": BRICK_G*1e-3*G,
         "drone + gripper, motors off (pickup landing)": (DRONE_G + GRIPPER_G)*1e-3*G,
         "drone + gripper + brick, motors off": (DRONE_G + GRIPPER_G + BRICK_G)*1e-3*G}
    return {k: {"force_N": round(v, 3), "work_mJ": round(v*s*1e3, 3)} for k, v in f.items()}


def toggle_numbers(t=CHOSEN, hinges=2):
    """Predicted, quasi-static 2D. Energies in mJ for both hinges (N mm = mJ); torques in N mm per hinge (= mN m); positive torque opens."""
    ths = np.linspace(0, OPEN_DEG, 301); E, tau = t.energy(ths), t.torque(ths); i = int(np.argmax(E))
    return {"barrier_deg": float(ths[i]), "closed_hold_Nmm": float(-tau[0]), "open_hold_Nmm": float(tau[-1]),
            "to_open_barrier_mJ": float(hinges*(E[i] - E[0])), "to_close_barrier_mJ": float(hinges*(E[i] - E[-1])),
            "released_closed_to_open_mJ": float(hinges*(E[0] - E[-1])),
            "peak_torque_to_open_Nmm": float(-tau[:i+1].min()), "peak_torque_to_close_Nmm": float(tau[i:].max()),
            "spring_len_mm": [float(t.length(ths).min()), float(t.length(ths).max())]}


def search(hold=(.3, .6), barrier_deg=(6., 15.), min_len=4.):
    """Grid search for a toggle with a closed hold of 0.3 to 0.6 N mm (the sim's soft hold is at most 0.5 mN m) and the largest open torque."""
    ths = np.linspace(0, OPEN_DEG, 121); out = []
    for ay, az, by, bz, k, L0 in itertools.product([-8, -6, -3, 0, 3, 6, 8], [3, 5, 7, 9], [3, 5, 7, 9], [-3, -2, -1, 1, 2, 3], [.02, .05, .1, .2], np.arange(3, 16, .25)):
        t = Toggle(ay, az, by, bz, k, float(L0))
        if t.length(ths).min() < min_len:
            continue
        E, tau = t.energy(ths), t.torque(ths); i = int(np.argmax(E))
        if not (barrier_deg[0] <= ths[i] <= barrier_deg[1] and hold[0] <= -tau[0] <= hold[1]):
            continue
        out.append((float(tau[-1]), float(E[i] - E[-1]), t))
    return out


if __name__ == "__main__":
    for k, v in press_work_mJ().items():
        print(f"press: {k}: {v['force_N']} N over {STROKE_MM} mm = {v['work_mJ']} mJ")
    print(toggle_numbers())
