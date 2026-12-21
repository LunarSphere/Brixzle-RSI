"""Render the actual G7B solids and archived free-body case replays."""

import gzip
import json
import subprocess
import sys
import time
from unittest.mock import patch

import numpy as np
from PIL import Image, ImageDraw
import trimesh

import design7b as B
from design7b import C, G, S, HERE, directory, save, DESIGN
from sight7b import TOP, SIDE, FORK, WING, BOARD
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
        v.H = out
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

    def poster(self):
        v = self.v
        im = Image.new("RGB", (1600, 1060), PAPER)
        d = ImageDraw.Draw(im)
        d.rectangle((0, 0, 1600, 121), fill=INK)
        d.text(
            (42, 19),
            "G7B    /    ALLROUND     +     CRAZYFLIE BRUSHLESS",
            font=v.font(21, True),
            fill="#7bd7bf",
        )
        d.text((40, 49), "Flared slots and longer guides", font=v.font(46, True), fill=PAPER)
        d.text(
            (1555, 72),
            "PASSIVE    /    BENCH CONCEPT",
            font=v.font(21, True),
            fill=PAPER,
            anchor="rm",
        )
        assembled = self.parts() + [v.piece(self.brick, BLUE)]
        im.paste(v.proj(assembled, [0, 0, 62], 207, -61, 18, (820, 670), (0.5, 0.5)), (8, 136))
        air = self.parts(drone=False, spread=1, hardware=False)
        im.paste(v.proj(air, [21, 0, 61], 151, -59, 18, (714, 626), (0.5, 0.5)), (860, 166))
        d.line((842, 166, 842, 772), fill="#c1cfcd", width=2)
        for x, t in [(42, "01   /   Loaded"), (880, "02   /   Exploded view")]:
            d.text((x, 147), t, font=v.font(24, True), fill=INK)
        for x, c, t in [
            (42, BLUE, "Flat keel brick"),
            (310, GOLD, "Mount"),
            (491, GREEN, "Spine"),
            (674, ORANGE, "Forks"),
            (845, PURPLE, "Long guides"),
            (1109, TEAL, "Short heels"),
        ]:
            d.rounded_rectangle((x, 808, x + 25, 833), radius=4, fill=tuple(c))
            d.text((x + 37, 806), t, font=v.font(23, True), fill=INK)
        d.rectangle((0, 870, 1600, 1060), fill="#e1e9e6")
        for x, t, s in [
            (42, "01    Lower", "Guide the four toes through the slots."),
            (569, "02    Slide and lift", "Shift 6.4 mm under the crests, then lift."),
            (1082, "03    Release", "Seat the brick, lower 4 mm, slide back."),
        ]:
            d.text((x, 904), t, font=v.font(26, True), fill=INK)
            d.text((x, 950), s, font=v.font(22), fill=INK)
        d.text(
            (42, 1009),
            "CAD illustration   /   Both long sides must stay clear. The blue brick has modified feet and slots.",
            font=v.font(20),
            fill="#48656c",
        )
        im.save(self.out / "assembly.png")

    def assembly(self):
        v = self.v
        for i in range(100):
            spread = 1 - np.clip((i - 20) / 61, 0, 1)
            items = self.parts(drone=False, spread=spread, hardware=False)
            yield v.title(
                v.proj(items, [20, 0, 62], 310, -66 + i * 0.27, 16),
                "07B    /    HAND ASSEMBLY",
                "Fit the guides below the two orange forks",
                "Long violet guides at the short end of the spine. Short teal heels at the far end.",
            )
        for i in range(140):
            a, b, c, d, e = [np.clip((i - k) / 20, 0, 1) for k in (8, 34, 60, 86, 112)]
            unload = np.clip((i - 80) / 6, 0, 1)
            delta = np.array(
                [-6.4 * (1 - b + d), 0, 18 * (1 - a) - 4 + 4 * c - 4 * unload + 22 * e]
            )
            pieces = self.parts(delta, drone=False, hardware=False) + [v.piece(self.brick, BLUE)]
            label = [
                "Enter the slots",
                "Slide under the crests",
                "Take the weight",
                "Unload and reverse",
                "Withdraw",
            ][sum(i >= n for n in (34, 60, 80, 112))]
            yield v.title(
                v.proj(pieces, [-9, -25, 61], 89, -82, 7),
                "07B    /    KEYWAY DETAIL    •    IDEAL CAD MOTION",
                label,
                "The brick is the reference. Lower the fork by 4 mm after seating. Reverse the 6.4 mm slide.",
            )

    def camera(self, items, cam, points):
        """Pinhole perspective with inverse-depth rasterization and projected markers."""
        w, h = cam.width, cam.height
        rgb = np.full((h, w, 3), [235, 239, 236], dtype=np.uint8)
        z = np.full((h, w), -1e8, dtype=np.float32)
        for mesh, col, offset, r in items:
            v = cam.pixels(mesh.vertices @ r.T + offset)
            if v[:, 2].min() <= 0:
                raise ValueError("part behind camera")
            v[:, 2] = 1000.0 / v[:, 2]
            tris = np.ascontiguousarray(v[mesh.faces], dtype=np.float64)
            normal = mesh.face_normals @ r.T
            shade = 0.56 + 0.44 * np.maximum(normal @ [-0.2, -0.5, 0.82], 0.0)
            colors = np.ascontiguousarray(shade[:, None] * np.array(col) + 6, dtype=np.float64)
            self.v.LIB.render(
                w,
                h,
                rgb.ctypes.data,
                z.ctypes.data,
                len(tris),
                tris.ctypes.data,
                colors.ctypes.data,
            )
        im = Image.fromarray(rgb)
        draw = ImageDraw.Draw(im)
        for marks, color in points:
            for u, v, depth in cam.pixels(marks):
                if 0 <= u < w and 0 <= v < h:
                    draw.ellipse((u - 3, v - 3, u + 3, v + 3), outline="white", width=2)
                    draw.ellipse((u - 2, v - 2, u + 2, v + 2), outline=color)
        return im

    def witnesses(self, record):
        """Crops of the two cameras at the last proof and settled frames."""
        v = self.v
        im = Image.new("RGB", (1560, 985), PAPER)
        pen = ImageDraw.Draw(im)
        pen.rectangle((0, 0, 1560, 103), fill=INK)
        pen.text(
            (30, 12),
            "G7B    /    PROJECTED BENCH VIEWS    •    SIMULATED, UNCALIBRATED CONTACT",
            font=v.font(18, True),
            fill="#7bd7bf",
        )
        pen.text((30, 40), "What the cameras can see", font=v.font(40, True), fill=PAPER)
        for j, label in enumerate(
            ["D455    /    Overhead carrier reference", "D405    /    Near-side fork and wing"]
        ):
            pen.text((28 + j * 766, 122), label, fill=INK, font=v.font(25, True))
        for k, (phase, caption) in enumerate(
            [("pickup", "Gentle test pull"), ("settle", "Before unloading")]
        ):
            frames = [q for f, q in record["frames"] if f == phase]
            if k == 0:
                # Last frame before the commanded 1.35 s lift begins.
                q = np.asarray(frames[-35])
            else:
                q = np.asarray(frames[-1])
            t = q[:3] * 1000
            a, b = S.matrix(q[3:7]), S.matrix(q[10:14])
            deck = q[7:10] * 1000
            shift = deck - b @ G.ZERO
            items = self.scene() + [v.piece(self.brick, BLUE, t, a)] + self.parts(shift, b)
            for j, (cam, marks) in enumerate(
                [
                    (TOP, [(BOARD @ b.T + deck, "#00846d")]),
                    (SIDE, [(FORK @ b.T + shift, "#d73311"), (WING @ a.T + t, "#053979")]),
                ]
            ):
                src = self.camera(items, cam, marks)
                x, y, _ = np.round(cam.pixels(t + ([23, -30, 65] if j else [0, 0, 65]))).astype(int)
                y = min(max(y, 62), cam.height - 62)
                crop = src.crop((x - 149, y - 62, x + 149, y + 62))
                im.paste(
                    crop.resize((745, 310), Image.Resampling.LANCZOS), (26 + j * 766, 166 + k * 370)
                )
            pen.text((30, 484 + k * 370), caption, fill=INK, font=v.font(22, True))
        pen.text(
            (28, 922),
            "Circles show expected marker locations. Visibility, depth accuracy and marker identification require a bench check.",
            font=v.font(21),
            fill="#405b63",
        )
        im.save(self.out / "views.png")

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

    def replay(self, record):
        v = self.v
        setup = self.scene()
        end = S.F.seat_pose(S.P, S.landing("stack")[1])[0]
        start = end * np.array([1, 0, 0]) - [0, 236, 0]
        row = record["inputs"]
        method = "Recentered" if "/track/" in record["name"] else "Residual"
        for i, (phase, coords) in enumerate(record["frames"]):
            q = np.array(coords)
            r = S.matrix(q[10:14])
            pos = q[7:10] * 1000
            pieces = (
                setup
                + [v.piece(self.brick, BLUE, q[:3] * 1000, S.matrix(q[3:7]))]
                + self.parts(pos - r @ G.ZERO, r)
            )
            if phase in ("check pickup", "pickup", "retreat", "backout", "set down"):
                view = v.proj(pieces, start + [0, 0, 95], 490, -64, 13)
                if pos[2] > 198:
                    view = v.proj(pieces, start + [0, 0, 155], 761, -64, 12)
            elif phase in ("carry", "brake", "approach", "check stack", "return"):
                view = v.proj(pieces, (start + end) / 2 + [0, 0, 142], 887, -18, 12)
            else:
                view = v.proj(
                    pieces, end + [0, 0, 75], 408 if phase != "withdraw" else 595, -69, 12
                )
            line = (
                "Pickup error (%+.1f, %+.1f) mm     Planned stack offset (%+.1f, %+.1f) mm     t = %.2f s"
                % (
                    row["pick_x_mm"],
                    row["pick_y_mm"],
                    row["place_x_mm"],
                    row["place_y_mm"],
                    i * 0.04,
                )
            )
            yield v.title(
                view,
                "07B    /    MUJOCO    •    SIMULATED, UNCALIBRATED CONTACT    /    FIXED LOWER COURSE",
                method + "    /    " + phase.capitalize(),
                line,
                f"CASE {row['i']}    /    {record['outcome'].upper()}",
            )


def main():
    from run7b import run

    out = directory("visual")
    start = time.monotonic()
    d = Drawing(out)
    if "--views" in sys.argv:
        with gzip.open(HERE / "frames.json.gz", "rt") as stream:
            d.witnesses(json.load(stream)[-1])
        save(out / "views.json", dict(seconds=time.monotonic() - start))
        return
    d.poster()
    if "--poster" in sys.argv:
        return
    d.v.write_video("assembly.mp4", d.assembly())
    records = []
    with gzip.open(HERE / "results/final/rows.jsonl.gz", "rt") as f:
        rows = list(map(json.loads, f))
    for method, label in [("gate", "pass"), ("gate", "outside stack"), ("track", "pass")]:
        candidates = [r for r in rows if r["outcome"] == label and f"/{method}/" in r["name"]]
        if not candidates:
            continue
        row = max(
            candidates,
            key=lambda r: sum(
                np.hypot(r["inputs"][k + "_x_mm"], r["inputs"][k + "_y_mm"])
                for k in ("pick", "place")
            ),
        )
        frames = []
        result = run(DESIGN, row["inputs"], method, "paired", frames)
        assert result["outcome"] == row["outcome"] and result["pickup"] == row["pickup"]
        records.append(dict(result, frames=frames))
    d.witnesses(records[-1])
    with gzip.open(out / "frames.json.gz", "wt") as f:
        json.dump(records, f, allow_nan=False)
    d.v.write_video("cycles.mp4", (im for r in records for im in d.replay(r)), fps=25)
    save(
        out / "render.json",
        dict(
            seconds=time.monotonic() - start,
            cases=[
                [r["name"], r["inputs"]["radius"], r["inputs"]["i"], r["outcome"]] for r in records
            ],
        ),
    )


if __name__ == "__main__":
    main()
