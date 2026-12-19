"""Bench project for the revised fork. Both plates use the locked X2D profile."""

from dataclasses import asdict
import math
from pathlib import Path
import sys
import time
from unittest.mock import patch
import zipfile

from guides7c import B, C, FINAL, directory, extra, light_parts, lips, ribs, shell
import build7b as base


def components(g=FINAL):
    parts = B.parts(B.SADDLE).copy()
    parts.update(light_parts())
    a = extra(g)
    for k, side in enumerate((-1, 1)):
        blade = shell(lips(g)[k] + [C.PEAKS[0], 0, 0])
        if g.rib:
            blade = blade.fuse(shell(ribs(g)[k] + [C.PEAKS[0], 0, 0])).clean()
        bracket = a[k].cut(blade).fuse(a[k + 2]).clean()
        parts["bracket-" + ("near" if side < 0 else "far")] = (
            bracket.rotate((0, 0, 0), (1, 0, 0), 90 * side),
            1,
        )
    angle = math.degrees(math.atan(g.slope))
    parts["blade"] = (blade.rotate((0, 0, 0), (1, 0, 0), angle), 2)
    return parts


def build():
    out = directory("build")
    start = time.monotonic()
    write = C.M.write

    def plates(path, parts, layout):
        layout[0][1].extend(
            [
                ("blade", 32, 83, 0),
                ("blade", 54, 83, 0),
                ("bracket-near", 165, 201, 0),
                ("bracket-far", 198, 201, 0),
            ]
        )
        return write(path, parts, [(name.replace("G7B", "G7C"), pieces) for name, pieces in layout])

    with patch.object(base, "gripper", lambda _: components()), patch.object(C.M, "write", plates):
        raw = base.export(out, B.SADDLE)
    path = out / "gripper7c.3mf"
    with zipfile.ZipFile(raw) as z, zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as final:
        for filename in z.namelist():
            blob = z.read(filename)
            if filename == "3D/3dmodel.model":
                blob = blob.replace(b"G7B tabletop pickup fork", b"G7C lateral guide fork")
            final.writestr(filename, blob)
    project = base.inspect_project(path)
    B.save(
        out / "build.json",
        dict(guide=asdict(FINAL), seconds=time.monotonic() - start, project=project),
    )


if __name__ == "__main__":
    if len(sys.argv) == 1:
        build()
    else:
        with patch.object(base, "directory", directory):
            base.slice_project(Path(sys.argv[1]))
