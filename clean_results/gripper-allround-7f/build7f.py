"""G7F fit set, airborne parts and original G7E brick, using the X2D profile."""

import json
import subprocess
import sys
import time
import zipfile
from pathlib import Path

from joints7f import DEFAULT, B, C, assembled, coupons, directory
from joints7f import parts as full_parts

# isort: split
from build7b import G4, gcode_report, inspect_project
from build7e import finalist
from rigid7e import brick_design


def mount_pair():
    meshes = []
    for key, x in (("mount", -13), ("spine", 13)):
        mesh = C.D.to_mesh(coupons()[key][0]).copy()
        mesh.apply_translation(
            [
                x - mesh.bounds[:, 0].mean(),
                -mesh.bounds[:, 1].mean(),
                -mesh.bounds[0, 2],
            ]
        )
        meshes.append(mesh)
    return C.trimesh.util.concatenate(meshes)


def export(out):
    mount_pair().export(out / "mount-fit.stl")
    path = out / "gripper7f.3mf"
    for folder in ("brick", "gripper", "fit"):
        (out / folder).mkdir()
    objects = {
        **full_parts(),
        **{"fit-" + k: v for k, v in coupons().items()},
        "flat-key": (B.brick(brick_design(finalist())), 1),
    }
    C.cq.Compound.makeCompound(assembled()).exportStep(str(out / "assembled.step"))
    step = out / "assembled.step"
    step.write_text(
        "".join(line.rstrip() + "\n" for line in step.read_text().splitlines())
    )
    plates = [
        (
            "01 G7F test joints",
            [
                (f"fit-{n}", x, 128, 0)
                for n, x in zip(
                    ("mount", "spine", "stub", "fork", "guide", "heel"),
                    (63, 90, 119, 143, 165, 181),
                    strict=True,
                )
            ],
        ),
        (
            "02 G7F airborne PLA",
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
        ("03 G7E flat keel brick", [("flat-key", 128, 128, 0)]),
    ]
    parts = {}
    for name, (shape, qty) in objects.items():
        brick = name == "flat-key"
        base = (
            out
            / ("brick" if brick else "fit" if name.startswith("fit-") else "gripper")
            / f"{name}-x{qty}"
        )
        conf = {
            "sparse_infill_density": "15%",
            "sparse_infill_pattern": "gyroid",
            "wall_loops": "3",
            "brim_type": "no_brim",
            "outer_wall_speed": "60",
            "inner_wall_speed": "90",
        }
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
        step.write_text(
            "".join(line.rstrip() + "\n" for line in step.read_text().splitlines())
        )
        parts[name] = C.lay(shape), qty, conf
    C.M.write(path, parts, plates)
    profile = json.loads((C.M.HERE / "bambu-x2d-settings.json").read_text())
    profile.update(wall_generator="arachne", brim_type="no_brim")
    with zipfile.ZipFile(path) as z:
        data = {f: z.read(f) for f in z.namelist()}
    key = "3D/3dmodel.model"
    data[key] = data[key].replace(
        b"Weight-locked tongs and pickup base", b"G7F slotted fork"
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
    assert result["return_code"] == 0 and len(result["sliced_plates"]) == 3
    for s in result["sliced_plates"]:
        plate = audit["plates"][s["id"] - 1]
        gcode_report(out, plate, s)
        assert all(p["watertight"] and p["islands"] == 1 for p in plate["objects"])
    _, air, load = audit["plates"]
    stock = C.trimesh.load(G4.parent / "22-allround/fable_allround-A.stl")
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
    if len(sys.argv) == 2 and sys.argv[1].endswith(".3mf"):
        slice_project(Path(sys.argv[1]))
    else:
        out = directory("build")
        start = time.monotonic()
        project = inspect_project(export(out))
        B.save(
            out / "build.json",
            {
                "clearance_per_wall_mm": DEFAULT.gap,
                "seconds": time.monotonic() - start,
                "project": project,
            },
        )
