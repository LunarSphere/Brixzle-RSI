"""Mesh checks of the hand stroke, registration slots and exported plates."""

import json
import time
import zipfile
from hashlib import md5, sha256
from itertools import combinations

import numpy as np
import trimesh
from joints7f import (
    HERE,
    PAIRS,
    SLIDE,
    B,
    C,
    G,
    assembled,
    coupons,
    directory,
    joint_report,
    positioned,
    reference,
)
from joints7f import parts as full_parts

# isort: split
import saddles  # noqa: F401
from benchmark.geometry import neighbours, solid, stock
from build7e import finalist
from rigid7e import brick_design

DESIGN = brick_design(finalist())


def retainer_checks(sample=False):
    bodies = sample_parts() if sample else assembled()
    mount, spine = [solid(C.D.to_mesh(body)) for body in bodies[:2]]

    def overlap(x, z):
        return max(0.0, (mount.translate((x, 0, z)) ^ spine).volume())

    return {
        "entry_mm3": max(overlap(SLIDE, z) for z in (6, 3, 2, 1, 0)),
        "slide_mm3": max(overlap(x, 0) for x in np.linspace(SLIDE, 0, 9)),
        "pull_off_mm3": overlap(0, 0.5),
        "overslide_mm3": overlap(-0.5, 0),
        "blocked_direct_entry_mm3": overlap(0, 1.6),
    }


def path_checks():
    models = [solid(C.D.to_mesh(body)) for body in assembled()]
    installed = [1]
    result = {}
    for index, name, sign in [
        (2, "near_fork", 1),
        (3, "far_fork", 1),
        (4, "guide_L", -1),
        (5, "guide_R", -1),
        (6, "heel_L", -1),
        (7, "heel_R", -1),
        (0, "mount", 1),
    ]:

        def interference(dz, index=index, sign=sign):
            obj = models[index].translate((SLIDE if index == 0 else 0, 0, sign * dz))
            return sum(max(0.0, (models[k] ^ obj).volume()) for k in installed)

        result[name] = {
            "max_interference_mm3": max(
                interference(z) for z in (0, 0.25, 1, 2, 4, 6, 8, 10, 15, 24, 34, 50)
            ),
            "past_stop_mm3": interference(-0.2),
        }
        installed.append(index)
    return result


def location_checks():
    models = [solid(C.D.to_mesh(body)) for body in assembled()]
    return {
        name: [
            (models[a] ^ models[b].translate((0, dy, 0))).volume() for dy in (-0.5, 0.5)
        ]
        for name, (a, b) in PAIRS.items()
        if b >= 4
    }


def sample_parts():
    # On the coupon, one of the two near guide slots takes a heel.
    p = positioned(coupons())
    return [
        p[0],
        p[1],
        p[2],
        p[4],
        p[7].translate((C.PEAKS[0] - C.PEAKS[1], 0, 0)),
        coupons()["stub"][0].rotate((0, 0, 0), (1, 0, 0), 90),
    ]


def coupon_report():
    return joint_report(
        sample_parts(),
        {"mount": (0, 1), "near_fork": (5, 2), "guide_L": (2, 3), "heel_R": (2, 4)},
    )


def audit():
    start = time.monotonic()
    data = json.loads((HERE / "audit.json").read_text())
    assert sha256((HERE / "gripper7f.3mf").read_bytes()).hexdigest() == data["sha256"]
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
    samples = trimesh.load(HERE / "mount-fit.stl").split()
    assert len(samples) == 2 and all(
        m.is_volume and abs(m.bounds[0, 2]) < 1e-6 for m in samples
    )
    assert np.allclose(
        sorted(m.volume for m in samples),
        sorted(coupons()[k][0].Volume() for k in ("mount", "spine")),
    )
    brick = trimesh.load(HERE / "brick/flat-key-x1.stl")
    assert brick.is_volume and np.isclose(brick.volume, B.brick(DESIGN).Volume())
    meshes = [C.D.to_mesh(q) for q in assembled()]
    for folder, items in (("fit", coupons()), ("gripper", full_parts())):
        for name, (part, n) in items.items():
            model = trimesh.load(
                HERE / folder / f"{'fit-' if folder == 'fit' else ''}{name}-x{n}.stl"
            )
            assert model.is_volume and np.isclose(
                model.volume, C.D.to_mesh(part).volume
            )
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
    frame_floor = G.DATUM + trimesh.load(C.D.REF / "cf21B_frame.stl").bounds[0, 2]
    assert all(joint_report(assembled())[k] == v for k, v in coupon_report().items())
    assert all(min(v) > 0.1 for v in location_checks().values())
    for body in (False, True):
        check = retainer_checks(body)
        assert max(check["entry_mm3"], check["slide_mm3"]) < 1e-4
        assert check["pull_off_mm3"] > 1
    return {
        "hook_slide_mm": SLIDE,
        "guide_centres_mm": [-G.Y, G.Y],
        "fork_centres_mm": list(C.PEAKS),
        "mount_pair_volume_mm3": sum(m.volume for m in samples),
        "side_shift_overlap_mm3_at_plus_minus_half_mm": location_checks(),
        "g7e": joint_report(reference()),
        "g7f": joint_report(assembled()),
        "fit_set": coupon_report(),
        "insertion_paths": path_checks(),
        "mount_retention": retainer_checks(),
        "fit_retention": retainer_checks(True),
        "frame_floor_minus_boss_mm": frame_floor - meshes[0].bounds[1, 2],
        "frame_floor_minus_collar_mm": frame_floor
        - max(z for x, y, z in meshes[0].vertices if abs(y) < 4),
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
    print(result["max_overlap_mm3"], result["max_joint_overlap_mm3"])
    assert result["max_overlap_mm3"] < 1e-4 and result["max_joint_overlap_mm3"] < 1e-4
