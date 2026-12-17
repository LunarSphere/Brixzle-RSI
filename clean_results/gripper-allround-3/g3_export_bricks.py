"""Export the two fork bricks (STL + STEP) and record their contract check in a new runs/ directory (#249).

    uv run python clean_results/gripper-allround-3/g3_export_bricks.py
"""
import json
import time
from pathlib import Path
import sys

import cadquery as cq

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import g3_brick as G  # noqa: E402
from brixzle.families import builders as B  # noqa: E402
from brixzle.tools import check_family as CF  # noqa: E402


def main():
    t0 = time.time()
    run = HERE.parents[1] / "runs" / time.strftime("gripper3-%Y%m%d-%H%M%S")
    run.mkdir(parents=True, exist_ok=False)
    out = HERE / "stls"
    out.mkdir(exist_ok=True)
    summary = {}
    for variant, module in (("funnel", "rsi_g3_funnel"), ("plain", "rsi_g3_plain")):
        b = G.build(variant)
        fam = b.family
        shape = B.solid(fam, fam.defaults, fam.parts[0])
        name = f"g3_brick_{variant}"
        b.mesh.export(out / f"{name}.stl")
        cq.exporters.export(cq.Workplane(obj=shape), str(out / f"{name}.step"))
        res = CF.check(HERE, module, samples=1)
        (run / f"check_{variant}.json").write_text(json.dumps(res, indent=1, default=str))
        m = res["parts"]["A"]["margins"]
        summary[variant] = {"ok": res["ok"], "mass_g": round(b.mass_g, 2), "com_mm": [round(v, 2) for v in b.com_mm],
                            "bores": [(f.x_mm, f.z_mm, f.size_mm[0]) for f in b.bores],
                            "R13.bore_wall": m.get("R13.bore_wall"), "R9.mass_max": m.get("R9.mass_max"),
                            "violations": res["violations"], "error": res["error"]}
    summary["seconds"] = round(time.time() - t0, 1)
    (run / "summary.json").write_text(json.dumps(summary, indent=1, default=str))
    print(json.dumps(summary, indent=1, default=str), "\nrun dir:", run)


if __name__ == "__main__":
    main()
