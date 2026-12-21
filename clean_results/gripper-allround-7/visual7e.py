"""Render the actual G7E parts and a recorded first attempt."""

import gzip
import json
import sys
import time
from unittest.mock import patch

import numpy as np
from PIL import Image, ImageDraw
from rigid7e import HERE, B, C, G, S, assembly, directory, final, run

# isort: split
import visual7b as V


class Drawing(V.Drawing):
    def __init__(self, out):
        with patch.object(V, "HERE", HERE), patch.object(V, "DESIGN", B.SADDLE):
            super().__init__(out)
        self.air = [C.D.to_mesh(s) for s in assembly(final()[0])]
        self.stationary = self.scene()

    def poster(self):
        v = self.v
        im = Image.new("RGB", (1600, 990), V.PAPER)
        pen = ImageDraw.Draw(im)

        def label(x, y, text, size=24, color=V.INK):
            pen.text((x, y), text, fill=color, font=v.font(size, True))

        pen.rectangle((0, 0, 1600, 128), fill=V.INK)
        label(
            45,
            21,
            "G7E      /      ALLROUND       +       CRAZYFLIE BRUSHLESS",
            20,
            "#88dfcb",
        )
        label(42, 52, "Stationless pickup with a rigid fork", 46, V.PAPER)
        items = self.parts(np.array([-6.4, 0, 24]), drone=False, hardware=False) + [
            v.piece(self.brick, V.BLUE)
        ]
        im.paste(
            v.proj(items, [0, 0, 56], 224, -49, 16, (786, 605), (0.5, 0.5)), (8, 182)
        )
        items = self.parts(drone=False, hardware=False, spread=1.0)
        im.paste(
            v.proj(items, [0, 0, 54], 205, -54, 19, (786, 605), (0.5, 0.5)), (804, 182)
        )
        pen.line((800, 158, 800, 806), fill="#b9c9c3", width=2)
        label(44, 152, "01    Lower over the two pairs of openings", 28)
        label(841, 152, "02    Eight fixed parts", 28)
        for x, color, name in [
            (45, V.BLUE, "Brick"),
            (230, V.ORANGE, "Forks"),
            (415, V.PURPLE, "Side guides"),
            (845, V.GREEN, "Spine"),
            (1035, V.GOLD, "Mount"),
            (1240, V.TEAL, "Heels"),
        ]:
            pen.rectangle((x, 779, x + 25, 804), fill=tuple(color))
            label(x + 36, 776, name, 22)
        pen.rectangle((0, 842, 1600, 990), fill="#e0e9e5")
        label(
            44,
            868,
            "Seat the guides on the two crests. Slide the whole fork under all four lips before lifting.",
            26,
        )
        label(
            44,
            920,
            "Hand test only. Keep both sides clear. The hooks must withdraw without lifting the brick again.",
            23,
        )
        im.save(self.out / "assembly.png")

    def replay(self, case, phase, coords, i):
        v = self.v
        end = S.F.seat_pose(S.P, S.landing("stack")[1])[0]
        start = end * [1, 0, 0] - [0, 236, 0]
        row = case["inputs"]
        q = np.asarray(coords)
        rot = S.matrix(q[10:14])
        pos = q[7:10] * 1000
        pieces = (
            self.stationary
            + [v.piece(self.brick, V.BLUE, q[:3] * 1000, S.matrix(q[3:7]))]
            + self.parts(pos - rot @ G.ZERO, rot)
        )
        if phase in ("pickup", "check pickup", "retreat", "backout", "set down"):
            high = np.clip(pos[2] - 121, 0, 210)
            az = -51
            view = v.proj(
                pieces, start + [0, 0, 72 + 0.5 * high], 415 + 2.15 * high, az, 8
            )
        elif phase in (
            "carry",
            "brake",
            "approach",
            "check stack",
            "return",
            "clear stack",
        ):
            view = v.proj(pieces, (start + end) / 2 + [0, 0, 142], 885, -18, 12)
        else:
            view = v.proj(pieces, end + [0, 0, 96], 490, -68, 10)
        foot = "Pickup ({:+.1f}, {:+.1f}) mm".format(row["pick_x_mm"], row["pick_y_mm"])
        if row["phase"] == "cycle":
            foot += "      Stack ({:+.1f}, {:+.1f}) mm".format(
                row["place_x_mm"],
                row["place_y_mm"],
            )
        foot += "      %.2f s" % (i * 0.04)
        return v.title(
            view,
            "G7E   2x    /    NO LIVE RECENTERING     •     SIMULATED, UNCALIBRATED CONTACT",
            case["label"] + "    /    " + phase.capitalize(),
            foot,
            case["outcome"].upper(),
        )


def main():
    t = time.monotonic()
    out = directory("visual")
    d = Drawing(out)
    d.poster()
    if "--poster" in sys.argv:
        return
    with gzip.open(HERE / "results/edge/rows.jsonl.gz", "rt") as f:
        rows = list(map(json.loads, f))
    cases = []
    for case, label in [
        (next(r for r in rows if r["outcome"] == "pass"), "20 mm at both ends"),
        (
            next(r for r in rows if r["outcome"] == "seat veto" and r["clean"]),
            "Return after a seat veto",
        ),
    ]:
        frames = []
        r = run(case["inputs"], *final(), frames)
        for key in ("outcome", "clean", "forbidden", "trace", "before_release"):
            assert r[key] == case[key], key
        cases.append(
            {
                "inputs": r["inputs"],
                "outcome": r["outcome"],
                "frames": frames,
                "label": label,
                "source": "edge",
            }
        )

    def movie():
        for case in cases:
            for i, (phase, q) in enumerate(case["frames"][::2]):
                yield d.replay(case, phase, q, 2 * i)

    d.v.write_video(out / "cycles.mp4", movie(), fps=25)
    B.save(
        out / "render.json",
        {
            "label": "simulated, uncalibrated contact",
            "speed": 2,
            "seconds": time.monotonic() - t,
            "cases": [c["inputs"]["i"] for c in cases],
        },
    )


if __name__ == "__main__":
    main()
