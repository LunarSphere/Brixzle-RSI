"""Mesh checks of the hand stroke, airborne joints and exported plates."""

import json
import time
import zipfile
from hashlib import md5, sha256
from itertools import combinations

import numpy as np
import trimesh
from build7e import components, finalist
from rigid7e import HERE, B, C, G, assembly, brick_design, directory

FINAL = finalist()
DESIGN = brick_design(FINAL)
import saddles  # noqa: F401  # add shared benchmark package
from benchmark.geometry import neighbours, solid, stock


def audit():
    start = time.monotonic()
    data = json.loads((HERE / "audit.json").read_text())
    assert sha256((HERE / "gripper7e.3mf").read_bytes()).hexdigest() == data["sha256"]
    assert (
        data["assembled_g"] <= 5
        and data["payload_g"] <= 35
        and data["delta_solid_g"] < 2
    )
    with zipfile.ZipFile(HERE / "sliced.3mf") as z:
        assert z.testzip() is None
        for plate in data["plates"]:
            name = f"Metadata/plate_{plate['plate']}.gcode"
            assert (
                md5(z.read(name)).hexdigest().upper()
                == z.read(name + ".md5").decode().strip()
            )
            assert all(q["watertight"] and q["islands"] == 1 for q in plate["objects"])
    brick = trimesh.load(HERE / "brick/flat-key-x1.stl")
    assert brick.is_volume and np.isclose(brick.volume, B.brick(DESIGN).Volume())
    meshes = [C.D.to_mesh(q) for q in assembly(FINAL)]
    for name, (part, n) in components(FINAL).items():
        model = trimesh.load(HERE / "gripper" / f"{name}-x{n}.stl")
        assert model.is_volume and np.isclose(model.volume, C.D.to_mesh(part).volume)
    parts = [solid(q) for q in meshes]
    joints = max((a ^ b).volume() for a, b in combinations(parts, 2))
    groups = neighbours(brick)
    side = sum(max(0, (p ^ groups["other"]["side+"]).volume()) for p in parts)
    seats = {}
    for name, lower in [("stock", stock()), ("g7e", brick)]:
        below = list(neighbours(lower)["stack"].values())
        for top, upper in [("stock", stock()), ("g7e", brick)]:
            seats[f"{top} on {name}"] = sum(
                max(0, (solid(upper) ^ b).volume()) for b in below
            )
    obstacles = [solid(brick), *groups["stack"].values()]
    stroke = {}
    for x, z in [
        (0, 0),
        (0, -2),
        *[(x, -4) for x in np.linspace(0, -6.4, 9)],
        *[(-6.4, z) for z in (-2, 0, 2, 4, 8, 16, 24, 36)],
    ]:
        moved = [p.translate([x, 0, z]) for p in parts]
        stroke[f"{x:.2f},{z:.2f}"] = round(
            sum(max(0, (p ^ b).volume()) for p in moved for b in obstacles), 6
        )
    gaps = {}
    for key in ("guards", "props", "frame"):
        bounds = trimesh.load(C.D.REF / f"cf21B_{key}.stl").bounds
        gaps[key] = G.DATUM - 4 + bounds[0, 2] - brick.bounds[1, 2]
    return {
        "plates": len(data["plates"]),
        "max_joint_overlap_mm3": joints,
        "nearest_row_mm3": side,
        "seated_mm3": seats,
        "stroke_mm3": stroke,
        "max_overlap_mm3": max(*seats.values(), *stroke.values()),
        "unloaded_vertical_gap_mm": gaps,
        "table_to_fork_mm": min(m.bounds[0, 2] for m in meshes) - 4 - DESIGN.floor,
        "seconds": time.monotonic() - start,
    }


if __name__ == "__main__":
    out = directory("audit")
    result = audit()
    B.save(out / "verification.json", result)
    print(result)
    assert result["max_overlap_mm3"] < 1e-4 and result["max_joint_overlap_mm3"] < 1e-4
