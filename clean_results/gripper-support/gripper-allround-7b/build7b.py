"""Write eight airborne prints and one self-standing brick. No station."""

from pathlib import Path
import json
import subprocess
import sys
import time
import zipfile

from design7b import C, directory, save, brick as make_brick, parts as gripper, DESIGN, OPTIONS
from study4b import G4
import saddles  # noqa: F401  # makes the shared benchmark and manifold3d dependency available
from benchmark.project import inspect_project, gcode_report


def export(out, d):
    path = out / "gripper7b.3mf"
    for folder in ("brick", "gripper"):
        (out / folder).mkdir()
    objects = dict(gripper(d), **{"flat-key": (make_brick(d), 1)})
    plates = [
        (
            "01 G7B airborne PLA",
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
        ("02 G7B flat keel brick", [("flat-key", 128, 128, 0)]),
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
    C.M.write(path, parts, plates)
    profile = json.loads((C.M.HERE / "bambu-x2d-settings.json").read_text())
    profile.update(wall_generator="arachne", brim_type="no_brim")
    with zipfile.ZipFile(path) as z:
        data = {f: z.read(f) for f in z.namelist()}
    key = "3D/3dmodel.model"
    data[key] = data[key].replace(
        b"Weight-locked tongs and pickup base", b"G7B tabletop pickup fork"
    )
    data["Metadata/project_settings.config"] = json.dumps(profile, indent=2)
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        for f, b in data.items():
            z.writestr(f, b)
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
    save(out / "audit.json", audit)
    print(audit["assembled_g"], audit["payload_g"])


if __name__ == "__main__":
    if len(sys.argv) == 2 and sys.argv[1].endswith(".3mf"):
        slice_project(Path(sys.argv[1]))
    else:
        d = OPTIONS[sys.argv[1]] if len(sys.argv) == 2 else DESIGN
        out = directory("build-" + d.name)
        start = time.monotonic()
        project = inspect_project(export(out, d))
        save(
            out / "build.json",
            dict(variant=d.name, seconds=time.monotonic() - start, project=project),
        )
