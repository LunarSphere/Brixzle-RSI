# From clean_results/gripper-allround/make_3mf.py @ c6a0d10 (gripper 1, this branch); settings file copied unchanged as bambu-x2d-settings.json.
# Changed: the gripper plate is gripper 2's rubber-band mount plate (g2_mount.py); output names; gripper 1's design.py and station.py are imported read only.
"""Bambu Studio project and STL folder for gripper 1 with gripper 2's rubber-band mount plate, and gripper 1's pickup base (#249).

    .venv/bin/python clean_results/gripper-allround-2/g2_make_3mf.py

Writes ``fallback-g1/gripper1-rubberband-and-base.3mf`` (four 256 mm plates) and ``fallback-g1/stls/``. Each part lies as it should be printed.
"""
from pathlib import Path
import shutil
import uuid
from xml.sax.saxutils import escape
import zipfile

import numpy as np
from shapely import affinity
from shapely.geometry import Polygon, box
from shapely.ops import unary_union

import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"gripper-allround"))
import design as D  # noqa: E402
import station as S  # noqa: E402
import g2_mount as MT  # noqa: E402

HERE = Path(__file__).parent
OUT = HERE/"fallback-g1"
BED, STRIDE = 256.0, 256.0*1.2          # Bambu Studio lays plates out 1.2 beds apart, two to a row
SOLID = {"sparse_infill_density": "100%", "sparse_infill_pattern": "zig-zag", "wall_loops": "3"}
LIGHT = {"sparse_infill_density": "15%", "wall_loops": "3"}
THIN = {"sparse_infill_density": "15%", "sparse_infill_pattern": "gyroid", "wall_loops": "3"}          # the flown gripper's thin plates (changed 2026-12-17; before, every gripper part was SOLID)
BULK = {"sparse_infill_density": "15%", "sparse_infill_pattern": "gyroid", "wall_loops": "2"}
GRIPPER_LIGHT = {"arm": THIN, "hub": THIN, "plate": BULK}                                              # the spine (50 x 13 x 4 mm) stays solid


def parts(p=D.Params(), s=S.StationParams()):
    """{name: (mesh resting on z = 0 and centred in x and y, count, settings)}."""
    g, b = D.printed_parts(p), S.printed_parts(p, s)
    g = {**g, "plate": (MT.plate_solid(), 1)}
    rows = {f"gripper-{n}": (x, k, GRIPPER_LIGHT.get(n, SOLID)) for n, (x, k) in g.items()}
    rows |= {f"base-{n}": (x, k, SOLID if n == "see-saw" else LIGHT) for n, (x, k) in b.items()}
    rows["base-plate"] = (S.base_plate(p, s), 1, LIGHT); out = {}
    for n, (x, k, c) in rows.items():
        m = D.to_mesh(x); lo, hi = m.bounds; m.apply_translation([-(lo[0] + hi[0])/2, -(lo[1] + hi[1])/2, -lo[2]]); out[n] = (m, k, c)
    return out


def outline(m):
    """The part's shadow on the bed."""
    t = [Polygon(q) for q in m.triangles[:, :, :2]]; return unary_union([q for q in t if q.area > 1e-6]).buffer(.01)


def pack(items, gap=4.0, margin=8.0):
    """[(name, x, y, deg)] for one plate: each part at the lowest free spot (then leftmost), clear of the others."""
    placed, out, lim = [], [], box(margin, margin, BED - margin, BED - margin)
    for name, shape in items:
        best = None
        for deg in (0, 180, 90):
            q = affinity.rotate(shape, deg, origin=(0, 0)); a, b, c, d = q.bounds
            for y in np.arange(margin - b + .01, BED - margin - d, 2.0):
                if best and y + b >= best[0]:
                    break
                for x in np.arange(margin - a + .01, BED - margin - c, 2.0):
                    r = affinity.translate(q, x, y)
                    if lim.contains(r) and all(r.distance(o) >= gap for o in placed):
                        best = (y + b, x, y, deg, r); break
                if best and best[2] == y:
                    break
        if best is None:
            raise ValueError(f"{name} does not fit on the plate")
        placed.append(best[4]); out.append((name, best[1], best[2], best[3]))
    b = unary_union(placed).bounds; dx, dy = (BED - b[0] - b[2])/2, (BED - b[1] - b[3])/2      # centre the group
    return [(n, x + dx, y + dy, a) for n, x, y, a in out]


def layout(ps):
    shape = {n: outline(m) for n, (m, _, _) in ps.items()}
    copies = lambda names: [(n, shape[n]) for n in names for _ in range(ps[n][1])]
    ribs = copies(["base-rib"])
    return [("Gripper", pack(copies([n for n in ps if n.startswith("gripper-")]))),
            ("Base: plate", pack(copies(["base-plate"]))),
            ("Base: 4 ribs", pack(ribs[:4])),
            ("Base: 4 ribs, nest, see-saws", pack(ribs[4:] + copies(["base-nest", "base-see-saw-stand", "base-see-saw"])))]


def write(path, ps, plates):
    """A Bambu Studio project, laid out as Bambu Studio 2.8 writes its own: a mesh file an object, the plates and the
    settings of each object in model_settings.config, and the printer's profile (bambu-x2d-settings.json, exported by
    Bambu Studio from its system presets)."""
    xml = '<?xml version="1.0" encoding="UTF-8"?>\n'; rels = "http://schemas.openxmlformats.org/package/2006/relationships"; mesh_t = "http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"
    ns = 'unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" xmlns:BambuStudio="http://schemas.bambulab.com/package/2021" xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" requiredextensions="p"'
    ver = '<metadata name="Application">BambuStudio-02.08.02.61</metadata><metadata name="BambuStudio:3mfVersion">1</metadata>'
    uid = lambda kind, k: str(uuid.uuid5(uuid.NAMESPACE_URL, f"brixzle-249-{kind}-{k}")); md = lambda k, v: f'<metadata key="{k}" value="{escape(str(v))}"/>'
    files, objs, items, conf, plate_x, links, n = {}, [], [], [], [], [], 0
    cols = int(np.ceil(np.sqrt(len(plates))))
    for i, (title, rows) in enumerate(plates):
        ox, oy, ids = (i % cols)*STRIDE, -(i//cols)*STRIDE, []
        for name, x, y, deg in rows:
            n += 1; part, obj = 2*n - 1, 2*n; ids.append(obj); m, _, c = ps[name]; h = float(m.bounds[1, 2])/2; a = np.radians(deg); co, si = round(float(np.cos(a)), 9), round(float(np.sin(a)), 9)
            f = f"3D/Objects/object_{n}.model"; links.append(f'<Relationship Target="/{f}" Id="rel-{n}" Type="{mesh_t}"/>')
            files[f] = (xml + f'<model {ns}><metadata name="BambuStudio:3mfVersion">1</metadata><resources><object id="{part}" p:UUID="{uid("part", n)}" type="model"><mesh><vertices>'
                        + "".join(f'<vertex x="{v[0]:.5f}" y="{v[1]:.5f}" z="{v[2]-h:.5f}"/>' for v in m.vertices) + "</vertices><triangles>"
                        + "".join(f'<triangle v1="{t[0]}" v2="{t[1]}" v3="{t[2]}"/>' for t in m.faces) + "</triangles></mesh></object></resources><build/></model>")
            objs.append(f'<object id="{obj}" p:UUID="{uid("object", n)}" type="model"><components><component p:path="/{f}" objectid="{part}" p:UUID="{uid("component", n)}" transform="1 0 0 0 1 0 0 0 1 0 0 0"/></components></object>')
            items.append(f'<item objectid="{obj}" p:UUID="{uid("item", n)}" transform="{co} {si} 0 {-si} {co} 0 0 0 1 {x+ox:.4f} {y+oy:.4f} {h:.5f}" printable="1"/>')
            conf.append(f'<object id="{obj}">' + md("name", name) + md("extruder", 1) + "".join(md(*q) for q in c.items()) + f'<part id="{part}" subtype="normal_part">' + md("name", name)
                        + md("matrix", "1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1") + f'<mesh_stat face_count="{len(m.faces)}" edges_fixed="0" degenerate_facets="0" facets_removed="0" facets_reversed="0" backwards_edges="0"/></part></object>')
        plate_x.append("<plate>" + md("plater_id", i + 1) + md("plater_name", title) + md("locked", "false")
                       + "".join("<model_instance>" + md("object_id", k) + md("instance_id", 0) + md("identify_id", 100 + k) + "</model_instance>" for k in ids) + "</plate>")
    files |= {"[Content_Types].xml": xml + '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>',
              "_rels/.rels": xml + f'<Relationships xmlns="{rels}"><Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="{mesh_t}"/></Relationships>',
              "3D/_rels/3dmodel.model.rels": xml + f'<Relationships xmlns="{rels}">' + "".join(links) + "</Relationships>",
              "3D/3dmodel.model": xml + f'<model {ns}>{ver}<metadata name="Title">Weight-locked tongs and pickup base</metadata><resources>' + "".join(objs) + f'</resources><build p:UUID="{uid("build", 0)}">' + "".join(items) + "</build></model>",
              "Metadata/model_settings.config": xml + "<config>" + "".join(conf + plate_x) + "</config>",
              "Metadata/project_settings.config": (HERE/"bambu-x2d-settings.json").read_text()}
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        for k, t in files.items():
            z.writestr(k, t)


def stls(ps):
    out = OUT/"stls"; shutil.rmtree(out, ignore_errors=True)
    for n, (m, k, _) in ps.items():
        kind = n.split("-")[0]; (out/kind).mkdir(parents=True, exist_ok=True); m.export(out/kind/f"{n}-x{k}.stl")


if __name__ == "__main__":
    ps = parts(); pl = layout(ps); OUT.mkdir(exist_ok=True); write(OUT/"gripper1-rubberband-and-base.3mf", ps, pl); stls(ps)
    for t, r in pl:
        print(t, len(r), "parts")
