# From clean_results/gripper-allround-2/g2_make_3mf.py (this branch, itself from gripper 1's make_3mf.py @ c6a0d10): pack(), outline(), write(). Changed: the parts are the heart
# gripper's STL files in heart-g2/stl (already laid as printed), two plates (PLA, TPU), and the spine has tree supports switched on.
"""Bambu Studio project of the heart-cam gripper 2's printed parts (#249).

    .venv/bin/python clean_results/gripper-allround-2/g2_heart_3mf.py

Writes ``heart-g2/heart-gripper.3mf`` (a PLA plate and a TPU plate). The pickup base is gripper 1's, in ``fallback-g1/gripper1-rubberband-and-base.3mf``.
Settings are gripper 1's printer profile (bambu-x2d-settings.json, copied unchanged), the light profile (15% gyroid; 2 walls on the spine, mount plate and heart plate, 3 walls elsewhere; tiny parts and the yoke stay solid; `--solid` writes the 100% reference),
and tree supports for the spine. Nothing is flown or printed; whether the TPU strip is printed with these settings is for the printer's TPU profile to say.
"""
from pathlib import Path
import re
import sys

import trimesh

sys.path.insert(0, str(Path(__file__).parent))
import g2_make_3mf as M  # noqa: E402

HERE = Path(__file__).parent
STL = HERE/"heart-g2"/"stl"
SOLID = {"sparse_infill_density": "100%", "sparse_infill_pattern": "zig-zag", "wall_loops": "3"}
THIN = {"sparse_infill_density": "15%", "sparse_infill_pattern": "gyroid", "wall_loops": "3"}          # thin load-carrying plates: the walls carry the load, infill hardly matters
BULK = {"sparse_infill_density": "15%", "sparse_infill_pattern": "gyroid", "wall_loops": "2"}          # the thick parts, where there is a core to lighten
LIGHT = {"spine": BULK, "mount-plate": BULK, "heart-plate": BULK, "arm": THIN, "hub": THIN, "rocker": THIN}   # every other part stays solid (tiny, or the yoke's thin stem)
SUPPORT = {"enable_support": "1", "support_type": "tree(auto)"}


def parts(light=True):
    """{name: (mesh, count, settings, material)} from the STL files. ``light`` uses the LIGHT profile (about 0.5 g less than SOLID, sliced); False is the 100% reference."""
    out = {}
    for f in sorted(STL.glob("*-x*.stl")):
        name, k = re.match(r"(.+)-x(\d+)\.stl", f.name).groups(); m = trimesh.load(f)
        c = {**(LIGHT.get(name, SOLID) if light else SOLID), **(SUPPORT if name == "spine" else {})}
        out[name] = (m, int(k), c, "TPU" if name == "tpu-strip" else "PLA")
    return out


def main(supports=True, out=HERE/"heart-g2"/"heart-gripper.3mf", light=True):
    ps = parts(light)
    if not supports:                                                 # for a mass without supports: the same project with the spine's supports off
        ps = {n: (m, k, {a: b for a, b in c.items() if a not in SUPPORT}, mat) for n, (m, k, c, mat) in ps.items()}
    shapes = {n: M.outline(m) for n, (m, _, _, _) in ps.items()}
    copies = lambda names: [(n, shapes[n]) for n in names for _ in range(ps[n][1])]
    pla = [n for n, v in ps.items() if v[3] == "PLA"]; tpu = [n for n, v in ps.items() if v[3] == "TPU"]
    plates = [("Heart gripper (PLA)", M.pack(copies(pla))), ("TPU strips", M.pack(copies(tpu)))]
    M.write(out, {n: (m, k, c) for n, (m, k, c, _) in ps.items()}, plates)
    for t, r in plates:
        print(t, len(r), "parts")


if __name__ == "__main__":
    solid = "--solid" in sys.argv                                    # the 100% reference project (written next to the light one only on request)
    if "--no-supports" in sys.argv:
        main(False, Path(sys.argv[sys.argv.index("--no-supports") + 1]), not solid)
    elif solid:
        main(True, HERE/"heart-g2"/"heart-gripper-solid.3mf", False)
    else:
        main()
