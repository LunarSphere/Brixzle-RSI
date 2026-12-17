# From clean_results/gripper-allround-2/g2_fallback.py (this branch): the export loop. Changed: the heart-cam gripper 2's printed parts (arms with a lobe tab, the spine with
# its wall and brackets, the latch, the toggle rings and collars), each laid on its thinnest side.
"""STL and STEP of every printed part of the heart-cam gripper 2 and a parts table (#249).

    .venv/bin/python clean_results/gripper-allround-2/g2_heart_export.py

Writes ``heart-g2/stl``, ``heart-g2/step`` and ``heart-g2/parts.json``. The pickup base is gripper 1's, already in ``fallback-g1/``.
Each STL lies in the axis-aligned orientation that needs the least support by a face-angle rule. Masses are CAD volumes at 100% infill (PLA 1.24, TPU 1.21 (a guess)): a slicer's infill will make them lower.
I did not run a slicer: `overhang_area_mm2` is a face-angle estimate of the area that would need support, not a slicer's answer.
"""
import json
from pathlib import Path
import sys

import cadquery as cq
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"gripper-allround"))
import design as D  # noqa: E402
import g2_latch_cad as C  # noqa: E402
import g2_mount as MT  # noqa: E402

OUT = Path(__file__).parent/"heart-g2"


def printed(p=D.Params()):
    """{name: (solid, count, material)}."""
    ps = C.parts(0.0, 0.0, p); sp, _ = C.spine_solid(p)
    rows = {"arm": (D._extrude(C.arm_profile2(p), p.arm_t), 4, "PLA"), "hub": (D._extrude(D.hub_profile(p), p.arm_t), 2, "PLA"), "spine": (sp, 1, "PLA"),
            "mount-plate": (MT.plate_solid(), 1, "PLA"), "heart-plate": (ps["heart plate"][0], 1, "PLA"), "rocker": (ps["rocker"][0], 1, "PLA"), "yoke": (ps["yoke"][0], 1, "PLA"),
            "tip-ball": (ps["tip ball"][0], 1, "PLA"), "tpu-strip": (ps["TPU strip"][0], 2, "TPU")}                    # two strips: one is a spare, it weighs 0.06 g
    rows["toggle-ring"] = (C.toggle_ring(15.0, "P"), 2, "PLA")                                                       # P and M rings are the same part
    rows["toggle-collar"] = (C.toggle_collars(0.0, "P")[0], 4, "PLA")
    return rows


def overhang_area(m, limit_deg=45.0, tol=0.05):
    """Area (mm^2) of downward faces steeper than `limit_deg` from the vertical (they would need support), not counting faces on the bed (z at the lowest point). A face-angle rule, NOT a slicer."""
    n, a, z = m.face_normals, m.area_faces, m.triangles[:, :, 2].mean(axis=1)
    down = n[:, 2] < -np.sin(np.radians(limit_deg)); on_bed = z < m.bounds[0][2] + tol
    return float(a[down & ~on_bed].sum())


def orientations(mesh):
    """The six axis-aligned orientations, each resting on z = 0 and centred in x and y: [(label, mesh)]."""
    import trimesh
    out = []
    for lab, ax, ang in (("as modelled", (1, 0, 0), 0), ("flipped", (1, 0, 0), 180), ("on its y side", (1, 0, 0), 90), ("on its -y side", (1, 0, 0), -90), ("on its x side", (0, 1, 0), 90), ("on its -x side", (0, 1, 0), -90)):
        m = mesh.copy(); m.apply_transform(trimesh.transformations.rotation_matrix(np.radians(ang), ax)); lo, hi = m.bounds
        m.apply_translation([-(lo[0] + hi[0])/2, -(lo[1] + hi[1])/2, -lo[2]]); out.append((lab, m))
    return out


def lay_flat(mesh):
    """The axis-aligned orientation that needs the least support by the face-angle rule (ties: the lowest height). Returns (mesh, label, overhang area mm^2)."""
    best = min(((overhang_area(m), float(m.extents[2]), lab, m) for lab, m in orientations(mesh)), key=lambda t: (round(t[0], 1), t[1]))
    return best[3], best[2], best[0]


def export(p=D.Params()):
    (OUT/"stl").mkdir(parents=True, exist_ok=True); (OUT/"step").mkdir(parents=True, exist_ok=True); table = {}
    for name, (s, k, mat) in printed(p).items():
        m, how, sup = lay_flat(D.to_mesh(s)); m.export(OUT/"stl"/f"{name}-x{k}.stl"); cq.exporters.export(cq.Workplane(obj=s), str(OUT/"step"/f"{name}-x{k}.step"), tolerance=.02) if name != "heart-plate" else None
        rho = C.TPU if mat == "TPU" else D.PLA
        table[name] = dict(count=k, material=mat, extents_mm=[round(float(x), 2) for x in m.extents], height_mm=round(float(m.extents[2]), 2), volume_mm3=round(float(s.Volume()), 1),
                           mass_each_g_at_100pct=round(float(s.Volume())*rho, 3), orientation=how, overhang_area_mm2=round(sup, 1),
                           supports="by a face-angle rule only (faces facing down steeper than 45 deg from the vertical), NOT a slicer run")
    rest = {"M4 nuts": 4*D.NUT_G*D.Params().nuts}
    tot = sum(v["count"]*v["mass_each_g_at_100pct"] for v in table.values() if v["material"] == "PLA" and v["count"] and True)
    rec = dict(label="predicted from CAD volumes at 100% infill, not weighed, not sliced", parts=table, printed_pla_g_at_100pct=round(tot, 3))
    (OUT/"parts.json").write_text(json.dumps(rec, indent=1, default=float))
    return rec


if __name__ == "__main__":
    r = export()
    for n, v in r["parts"].items():
        print(f"{n:14s} x{v['count']}  {v['material']}  {v['extents_mm']}  {v['mass_each_g_at_100pct']} g each")
