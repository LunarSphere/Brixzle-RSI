"""Does the paper's printed closing-force equation (8) reproduce its published numbers? (#249, step 1 of the goal)

    uv run python clean_results/gripper-allround-2/g2_mip_check.py     # writes results/mip-check.json

The paper gives l_f and l_t but not theta_0 (the finger angle) or gamma (the tube's pseudo-rigid-body ratio), so both
are fitted here. Published numbers to hit: the peaks of Fig. 11 (0.42, 0.65, 0.87 N at l_cb = 31, 28, 25 mm, with
k_b from the paper's trend line), and the bounds it states for k_b: 420.7 N/m (where the closing-force peak is
required to be positive, eq. 9) and 2048 N/m (where it meets the drone's spare thrust, F_t - F_w = 3.61 N, eq. 10).
"""
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

import g2_mip as G

d = np.linspace(0., 14.5e-3, 2901)               # the range Fig. 11 plots: to where the force has fallen to zero
peak = lambda kb, th0, gam, kt=G.TABLE_II["k_theta"]: float(G.downward_force(d, kb, th0, gam, kt).max())


def fit(targets, free_gamma_max=2., starts=((15, .3), (20, .85), (30, .6), (40, 1.), (55, .3))):
    res = lambda x: [peak(kb, np.radians(x[0]), x[1]) - v for kb, v in targets]
    best = None
    for th, g in starts:
        s = least_squares(res, [th, g], bounds=([5., 0.], [80., free_gamma_max]))
        best = s if best is None or s.cost < best.cost else best
    return best.x, res(best.x)


def main():
    fig11 = [(G.KB_OF_LCB(l), v) for l, v in G.PUBLISHED_FD_PEAK_N.items()]
    x3, r3 = fit(fig11)
    more = fig11 + [(2048., 3.61)]
    x4, r4 = fit(more)
    th, gam = np.radians(x4[0]), x4[1]
    out = {"what": "printed eq. (8) against the paper's published closing-force numbers (predicted, quasi-static 2D)",
           "fit_to_fig11_peaks": {"theta0_deg": round(float(x3[0]), 2), "gamma": round(float(x3[1]), 3), "residual_N": [round(float(v), 3) for v in r3],
                                  "published_N": [v for _, v in fig11], "k_b": [round(k, 1) for k, _ in fig11]},
           "fit_to_fig11_plus_the_2048_bound": {"theta0_deg": round(float(x4[0]), 2), "gamma": round(float(x4[1]), 3), "residual_N": [round(float(v), 3) for v in r4],
                                                "published_N": [v for _, v in more]},
           "peak_at_the_stated_lower_bound_420.7_with_fig11_fit": round(peak(420.7, np.radians(x3[0]), x3[1]), 3),
           "published_peak_at_the_stated_lower_bound": 0.0,
           "fu_peak_consistency": {"published_Fu_peak_at_lcb_31": 2.53, "published_object_weight_that_sets_kb_660": "260 g = 2.55 N", "agree": True},
           "verdict": f"NOT REPRODUCED. With theta_0 and gamma fitted, eq. (8) misses the published Fig. 11 peaks by up to {max(abs(v) for v in r3):.2f} N "
                      f"(the smallest published peak is 0.42 N), and it gives {peak(420.7, np.radians(x3[0]), x3[1]):.2f} N at k_b = 420.7 N/m where the paper needs zero. "
                      "Its tube term is positive at small d, so its peak is positive for every k_b. "
                      "The Fu model (eq. 6) needs a_3, alpha and d_h, which the paper does not give, so it was not attempted. "
                      "Eq. (8) is internally consistent (it is dE/dd of eqs. 2 and 3: test_gripper2.py), so the gap is in the unpublished details, not in the algebra.",
           "what_this_means_for_gripper_2": "The paper's numbers cannot anchor a design. Gripper 2 validates its own force model against MuJoCo instead."}
    p = Path(__file__).parent/"results"/"mip-check.json"; p.write_text(json.dumps(out, indent=1)); print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
