# From clean_results/gripper-allround/design.py @ c6a0d10 (gripper 1): mass_table(), export(). Changed: the plate is gripper 2's rubber-band plate.
"""The fallback deliverable: gripper 1 (unchanged arms, hubs, spine, rods, nuts) with gripper 2's rubber-band mount plate, and gripper 1's pickup base (#249).

Real parts only: printed masses are CAD volumes times PLA density (1.24 g/cm^3, as gripper 1's design.py); nuts, rods and bands are supplier or
guessed figures, named below. Writes STL and STEP files for every printed part to fallback-g1/.
"""
import json
from pathlib import Path
import sys

import cadquery as cq

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"gripper-allround"))
import design as D  # noqa: E402
import station as S  # noqa: E402
import g2_mount as MT  # noqa: E402

OUT = Path(__file__).parent/"fallback-g1"
LIMIT_G, BRICK_LIMIT_G = 15.3, 40.0


def gripper_parts(p=D.Params()):
    return {**D.printed_parts(p), "plate": (MT.plate_solid(), 1)}


def mass_table(p=D.Params()):
    parts = {f"{n} x{k}" if k > 1 else n: k*s.Volume()*D.PLA for n, (s, k) in gripper_parts(p).items()}
    parts[f"M4 nuts x{4*p.nuts} (0.73 g each, Fabory DIN 934)"] = 4*p.nuts*D.NUT_G
    parts["carbon rods, 2 mm: pin, 2 ties (stubs too)"] = sum(3.141592653589793*p.rod_d**2/4*n*D.CARBON for _, n in D.rods(p))
    parts["2 rubber bands (guess, to be weighed)"] = 2*MT.BAND_G
    g = sum(parts.values()); b = D.brick_body().mass_g
    return {"parts_g": {k: round(v, 3) for k, v in parts.items()}, "gripper_g": round(g, 3), "limit_g": LIMIT_G, "gripper_ok": g <= LIMIT_G, "brick_g": round(b, 3),
            "total_g": round(g + b, 3), "total_limit_g": BRICK_LIMIT_G, "total_ok": g + b <= BRICK_LIMIT_G}


def export(p=D.Params()):
    (OUT/"step").mkdir(parents=True, exist_ok=True); (OUT/"stl").mkdir(parents=True, exist_ok=True)
    for name, (s, k) in {**{f"gripper-{n}": v for n, v in gripper_parts(p).items()}, **{f"base-{n}": v for n, v in S.printed_parts(p, S.StationParams()).items()},
                         "base-plate": (S.base_plate(p, S.StationParams()), 1)}.items():
        cq.exporters.export(cq.Workplane(obj=s), str(OUT/"step"/f"{name}-x{k}.step")); cq.exporters.export(cq.Workplane(obj=s), str(OUT/"stl"/f"{name}-x{k}.stl"), tolerance=.02)


if __name__ == "__main__":
    export(); print(json.dumps(mass_table(), indent=1))
