"""Build and slice the canonical two-plate X2D project."""

import json
import subprocess
import sys
import time
from dataclasses import asdict
from pathlib import Path

from rigid7e import HERE, B, C, G, Rails, brick_design, directory, feet

# isort: split
from study4b import G4
from benchmark.project import inspect_project, gcode_report


def finalist():
    return Rails(**json.loads((HERE / "build.json").read_text())["rails"])


def components(r):
    parts = B.parts(B.SADDLE).copy()
    for name, rear in [("guide", False), ("heel", True)]:
        profile = C.unary_union(feet(r, rear)).simplify(1e-7)
        parts[name] = (C.extr(profile, G.WEB), 2)
    return parts


def export(out, d):
    path = out / "gripper7.3mf"
    for folder in ("brick", "gripper"):
        (out / folder).mkdir()
    objects = {**components(d), "flat-key": (B.brick(brick_design(d)), 1)}
    plates = [
        (
            "01 G7E airborne PLA",
            [
                ("fork", 98, 81, 0),
                ("fork", 98, 116, 0),
                ("spine", 98, 158, 0),
                ("guide", 161, 82, 0),
                ("guide", 161, 142, 0),
                ("mount", 222, 113, 0),
                ("heel", 197, 82, 0),
                ("heel", 197, 142, 0),
            ],
        ),
        ("02 G7E flat keel brick", [("flat-key", 128, 128, 0)]),
    ]
    parts = {}
    for name, (shape, qty) in objects.items():
        brick = name == "flat-key"
        base = out / ("brick" if brick else "gripper") / f"{name}-x{qty}"
        conf = dict(
            sparse_infill_density="15%",
            sparse_infill_pattern="gyroid",
            wall_loops="3",
            brim_type="no_brim",
            outer_wall_speed="60",
            inner_wall_speed="90",
        )
        if brick:
            conf.update(
                enable_support="1",
                support_type="tree(auto)",
                brim_type="outer_only",
                brim_width="5",
                sparse_infill_density="12%",
            )
        mesh = C.D.to_mesh(shape)
        assert shape.isValid() and len(shape.Solids()) == 1 and mesh.is_volume
        mesh.export(base.with_suffix(".stl"))
        step = base.with_suffix(".step")
        shape.exportStep(str(step))
        step.write_text("".join(line.rstrip() + "\n" for line in step.read_text().splitlines()))
        parts[name] = C.lay(shape), qty, conf
    profile = json.loads(C.M.PROFILE.read_text())
    profile.update(wall_generator="arachne", brim_type="no_brim")
    C.M.write(path, parts, plates, title="G7E rigid fork", profile=json.dumps(profile, indent=2))
    return path


def slice_project(path):
    out = directory("slice")
    audit = inspect_project(path)
    t = time.monotonic()
    with (out / "cli.log").open("w") as log:
        subprocess.run(
            [
                sys.executable,
                str(G4.parent / "gripper-comparison-4-5-6/benchmark/slice_locked.py"),
                "--slice",
                "0",
                "--outputdir",
                str(out),
                "--export-3mf",
                "sliced.3mf",
                str(path.resolve()),
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            check=True,
        )
    result = json.loads((out / "result.json").read_text())
    assert result["return_code"] == 0 and len(result["sliced_plates"]) == 2
    for s in result["sliced_plates"]:
        plate = audit["plates"][s["id"] - 1]
        gcode_report(out, plate, s)
        assert all(p["watertight"] and p["islands"] == 1 for p in plate["objects"])
    air, load = audit["plates"][:2]
    stock = C.trimesh.load(G4.parent.parent / "22-allround/fable_allround-A.stl")
    assembled = air["g"] + 0.2 + 0.1
    obj = load["objects"][0]
    audit.update(
        seconds=time.monotonic() - t,
        source=str(path),
        hardware_g=0.2,
        adhesive_g=0.1,
        assembled_g=assembled,
        brick_g=obj["g_by_extrusion"],
        deck_g=2.7,
        payload_g=assembled + obj["g_by_extrusion"] + 2.7,
        delta_solid_g=(obj["volume_mm3"] - stock.volume) * 0.00124,
    )
    B.save(out / "audit.json", audit)
    print(audit["assembled_g"], audit["payload_g"])


if __name__ == "__main__":
    if len(sys.argv) == 1:
        start = time.monotonic()
        out = directory("build")
        r = finalist()
        project = inspect_project(export(out, r))
        B.save(out / "build.json", {"rails": asdict(r), "seconds": time.monotonic() - start, "project": project})
    else:
        slice_project(Path(sys.argv[1]))
