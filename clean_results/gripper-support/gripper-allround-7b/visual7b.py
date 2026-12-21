"""Shared scene and part drawing for Gripper 7."""

import subprocess
import sys
from unittest.mock import patch

import numpy as np
import trimesh

import design7b as B
from design7b import C, G, S, HERE, DESIGN
from study4b import G4

GOLD = [236, 172, 60]
GREEN = [37, 139, 119]
ORANGE = [236, 98, 40]
PURPLE = [140, 94, 183]
TEAL = [34, 166, 175]
BLUE = [50, 130, 180]
PAPER = "#f4f4ef"
INK = "#122b39"
COLORS = [GOLD, GREEN, ORANGE, ORANGE, PURPLE, PURPLE, TEAL, TEAL]


class Drawing:
    def __init__(self, out):
        subprocess.run(
            ["clang", "-O3", "-shared", str(G4 / "raster.c"), "-o", str(out / "raster.dylib")],
            check=True,
        )
        with patch.object(sys, "argv", ["visual7", str(out)]):
            import g4_video as v
        self.v = v
        self.out = out
        self.brick = trimesh.load(HERE / "brick/flat-key-x1.stl")
        self.air = [C.D.to_mesh(q) for q in B.assembled(DESIGN)]
        self.drone = [
            trimesh.load(C.D.REF / f"cf21B_{k}.stl") for k in ("frame", "guards", "props")
        ]
        self.table = trimesh.creation.box([300, 220, 12]).apply_translation(
            [0, 0, DESIGN.floor - 6]
        )

    def parts(self, shift=np.zeros(3), r=np.eye(3), *, drone=True, spread=0.0, hardware=True):
        pose = [
            (0, 0, 19),
            (0, 0, 0),
            (-14, 0, -12),
            (14, 0, -12),
            (-14, -6, -31),
            (-14, 6, -31),
            (14, -6, -31),
            (14, 6, -31),
        ]
        pieces = [
            self.v.piece(m, color, shift + r @ (spread * np.array(t)), r)
            for m, color, t in zip(self.air, COLORS, pose)
        ]
        if drone:
            pieces.extend(
                self.v.piece(m, c, shift + r @ G.ZERO, r)
                for m, c in zip(self.drone, ([44, 58, 67], [76, 92, 107], [104, 169, 142]))
            )
        if hardware:
            for sign in (-1, 1):
                for radius, height, z, n in [
                    (2, 1.6, 98.2, 24),
                    (1, 8, 103, 24),
                    (2.2, 1.2, 105.4, 6),
                ]:
                    m = trimesh.creation.cylinder(radius=radius, height=height, sections=n)
                    pieces.append(
                        self.v.piece(m, [119, 100, 173], shift + r @ [C.XC, sign * 15, z], r)
                    )
        return pieces

    def scene(self):
        v = self.v
        placed, target, base = S.landing("stack")
        end = S.F.seat_pose(S.P, target)[0]
        start = end * np.array([1, 0, 0]) - [0, 236, 0]
        setup = [v.piece(self.table, [181, 196, 193], start)]
        setup.extend(v.piece(self.brick, [155, 168, 160], S.F.seat_pose(S.P, b)[0]) for b in placed)
        baseparts = C.B.base(S.F, S.P, base[1] - base[0])[0]
        bed = trimesh.util.concatenate([trimesh.convex.convex_hull(q) for q in baseparts])
        setup.append(v.piece(bed, [109, 127, 137], [58 * base[0], 0, 0]))
        return setup
