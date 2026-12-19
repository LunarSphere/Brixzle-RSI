"""Prepare a two-plate X2D bench project and verify against physical solids."""

import sys
import time
import zipfile
from dataclasses import asdict
from pathlib import Path
from unittest.mock import patch

from rigid7e import B, C, G, brick_design, directory, feet, prev, reinforced

# isort: split
import build7b as base


def finalist():
    return reinforced()["ramp"][0]


def components(r):
    parts = B.parts(B.SADDLE).copy()
    if not r.reinforced:
        parts.update(prev.light_parts())
    for name, rear in [("guide", False), ("heel", True)]:
        profile = C.unary_union(feet(r, rear)).simplify(1e-7)
        parts[name] = (C.extr(profile, G.WEB), 2)
    return parts


def build(r):
    start = time.monotonic()
    out = directory("build")
    write = C.M.write

    def plates(path, parts, layout):
        return write(path, parts, [(k.replace("G7B", "G7E"), v) for k, v in layout])

    with (
        patch.object(base, "gripper", lambda _: components(r)),
        patch.object(C.M, "write", plates),
    ):
        raw = base.export(out, brick_design(r))
    path = out / "gripper7e.3mf"
    with (
        zipfile.ZipFile(raw) as source,
        zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as dest,
    ):
        for key in source.namelist():
            data = source.read(key)
            if key == "3D/3dmodel.model":
                data = data.replace(b"G7B tabletop pickup fork", b"G7E rigid fork")
            dest.writestr(key, data)
    project = base.inspect_project(path)
    B.save(
        out / "build.json",
        {"rails": asdict(r), "seconds": time.monotonic() - start, "project": project},
    )


if __name__ == "__main__":
    if len(sys.argv) == 1:
        build(finalist())
    else:
        with patch.object(base, "directory", directory):
            base.slice_project(Path(sys.argv[1]))
