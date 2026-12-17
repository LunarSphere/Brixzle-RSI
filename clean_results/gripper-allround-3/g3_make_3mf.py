# From clean_results/gripper-allround-2/g2_make_3mf.py (this branch, itself from gripper 1's make_3mf.py @ c6a0d10): pack(), outline(), write() are imported, read only.
# Changed: the parts are gripper 3 and 4's (fork frame, TPU stages, coupons, the two bricks, the station), each laid as it should print.
"""Bambu Studio project of gripper 3 and 4's printed parts, and the STL folder (#249).

    .venv/bin/python clean_results/gripper-allround-3/g3_make_3mf.py

Writes ``print/gripper3-4.3mf`` (PLA and TPU plates) and ``print/stls/``. Each part lies as it should be printed: the frame upside down (its legs up, the
pads and the plate on the bed's side need a little support), a TPU stage on its end (its leaves stand up, 0.8 mm walls), the bricks as the family's
frame (tree supports for the wings). The project carries gripper 1's PLA printer profile; the TPU plates need the printer's own TPU profile,
which is not set here. Nothing is printed or flown.
"""
from pathlib import Path
import sys

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "gripper-allround-2"))
import g2_make_3mf as M  # noqa: E402
import design as D  # noqa: E402
import g3_brick as GB  # noqa: E402
import g3_coupon as CP  # noqa: E402
import g3_fork as F  # noqa: E402
import g3_station as ST  # noqa: E402
from brixzle.families import builders as B  # noqa: E402

OUT = HERE / "print"
SOLID = {"sparse_infill_density": "100%", "sparse_infill_pattern": "zig-zag", "wall_loops": "3"}
LIGHT = {"sparse_infill_density": "15%", "sparse_infill_pattern": "gyroid", "wall_loops": "3"}
SUPPORT = {"enable_support": "1", "support_type": "tree(auto)"}


def _lay(m, rot=None):
    m = m.copy()
    if rot is not None:
        m.apply_transform(rot)
    lo, hi = m.bounds
    m.apply_translation([-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]])
    return m


def _rot(axis, deg):
    return trimesh.transformations.rotation_matrix(np.radians(deg), axis)


def parts():
    """{name: (mesh resting on z = 0 and centred, count, settings, material)}."""
    out = {}
    p = F.Params()
    fp = F.printed(p)
    out["fork-frame"] = (_lay(D.to_mesh(fp["frame (PLA)"][0]), _rot([1, 0, 0], 180)), 1, {**SOLID, **SUPPORT}, "PLA")
    # stage: its profile is in y-z and it is extruded along x: stand it on its x end (x -> z)
    to_z = _rot([0, 1, 0], -90)
    out["stage"] = (_lay(D.to_mesh(fp["stage (TPU)"][0]), to_z), 2, SOLID, "TPU")
    out["stage-mirrored"] = (_lay(D.to_mesh(fp["stage mirrored (TPU)"][0]), to_z), 2, SOLID, "TPU")
    for n, (s, mat) in CP.printed().items():
        out[f"coupon-{n}"] = (_lay(D.to_mesh(s)), 1, {**SOLID, **(SUPPORT if n == "funnel-gauge" else {})}, mat)   # the horn hangs off the block
    for v in ("funnel", "plain"):
        b = GB.build(v)
        out[f"brick-{v}"] = (_lay(b.mesh), 1, {**LIGHT, **SUPPORT}, "PLA")
    s, z0, _m = ST.build()
    out["station"] = (_lay(D.to_mesh(s)), 1, {**LIGHT, **SUPPORT}, "PLA")
    return out


def plates(ps):
    sh = {n: M.outline(m) for n, (m, *_r) in ps.items()}
    cp = lambda names: [(n, sh[n]) for n in names for _ in range(ps[n][1])]
    return [("1 Fork frame + coupons (PLA)", M.pack(cp(["fork-frame", "coupon-gauge-bar", "coupon-funnel-gauge"]))),
            ("2 TPU: stages and leaf strips", M.pack(cp(["stage", "stage-mirrored", "coupon-leaf-strips"]))),
            ("3 Brick: gripper 3 (funnel)", M.pack(cp(["brick-funnel"]))),
            ("4 Brick: gripper 4 (plain)", M.pack(cp(["brick-plain"]))),
            ("5 Station", M.pack(cp(["station"])))]


def main():
    ps = parts()
    OUT.mkdir(exist_ok=True)
    pl = plates(ps)
    M.write(OUT / "gripper3-4.3mf", {n: (m, k, c) for n, (m, k, c, _) in ps.items()}, pl)
    (OUT / "stls").mkdir(exist_ok=True)
    for n, (m, k, _c, mat) in ps.items():
        m.export(OUT / "stls" / f"{n}-{mat}-x{k}.stl")
    for t, r in pl:
        print(t, len(r), "parts")


if __name__ == "__main__":
    main()
