"""Every number the REPORT cites, computed in one go and written to a new runs/ directory (#249). Predicted or CAD numbers only: no sim, no print.

    uv run python clean_results/gripper-allround-3/g3_numbers.py
"""
import json
import time
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import g3_brick as GB  # noqa: E402
import g3_capture as C  # noqa: E402
import g3_fork as F  # noqa: E402
import g3_station as S  # noqa: E402
from brixzle.families import builders as B  # noqa: E402


def r(v):
    return {k: (round(x, 3) if isinstance(x, float) else x) for k, x in v.items()}


def main():
    t0 = time.time()
    run = HERE.parents[1] / "runs" / time.strftime("gripper3-numbers-%Y%m%d-%H%M%S")
    run.mkdir(parents=True, exist_ok=False)
    p = F.Params()
    out = {"source": "g3_numbers.py; CAD volumes x density (PLA 1.24, TPU 1.21 guess, steel 7.85 g/cm3), beam theory with E = 26 MPa (guess), no sim, nothing printed or weighed"}
    out["fork_mass_g"] = r(F.mass_table(p))
    out["stage_stiffness_predicted"] = r(F.stage_stiffness(p))
    out["bricks"] = {}
    for v in ("funnel", "plain"):
        b = GB.build(v)
        out["bricks"][v] = {"mass_g": round(b.mass_g, 2), "com_mm": [round(x, 2) for x in b.com_mm],
                            "with_fork_g": round(b.mass_g + out["fork_mass_g"]["total"], 2), "limit_g": 40.0}
    out["clearance_mm"] = r(F.clearance(p, GB.build("funnel").mesh))
    out["capture_predicted_quasi_static"] = r(C.report(p))
    out["capture_vs_stage_stiffness"] = C.stiffness_table(p)
    out["push_needed_N"] = {f"e={e}mm, k={k}N/m, {n}": round(C.push_needed_N(e, k, a), 2)
                            for e in (3.0, 20.0) for k in (116.0, 10.0) for n, a in (("horn", C.funnel_half_angle_deg()), ("gate", C.gate_half_angle_deg()))}
    solid, z0, mesh = S.build()
    out["station"] = {"mass_g_solid": round(mesh.volume * 1.24e-3, 1), "z_floor_mm": z0, "gate_mouth_r_mm": S.GATE_MOUTH_R, "gate_neck_r_mm": S.GATE_NECK_R}
    out["seconds"] = round(time.time() - t0, 1)
    (run / "numbers.json").write_text(json.dumps(out, indent=1))
    print(json.dumps(out, indent=1), "\nrun dir:", run)


if __name__ == "__main__":
    main()
