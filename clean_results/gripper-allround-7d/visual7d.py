"""Render the actual sliding parts and a recorded first attempt."""

import gzip
import json
import time
from unittest.mock import patch

import numpy as np
from frame7d import assembly, guide
from PIL import Image, ImageDraw
from pilot7d import HERE, B, C, G, S, directory, prev, run, tuned

# isort: split
import visual7b as V

RED = [201, 48, 81]
LIME = [142, 161, 26]


class Drawing(V.Drawing):
    def __init__(self, out):
        with patch.object(V, "HERE", prev.HERE), patch.object(V, "DESIGN", B.SADDLE):
            super().__init__(out)
        self.air = [C.D.to_mesh(s) for s in assembly()]
        self.stationary = self.scene()
        self.travel = (0, 0)

    def parts(self, shift, r=None, **kwargs):
        if r is None:
            r = np.eye(3)
        fixed = super().parts(shift, r, **kwargs)
        x, z = self.travel
        return fixed + [
            self.v.piece(self.air[i], color, shift + r @ np.array([x, 0, dz]), r)
            for i, color, dz in [(8, LIME, 0), (9, RED, z)]
        ]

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
            "G7D      /      ALLROUND       +       CRAZYFLIE BRUSHLESS",
            20,
            "#88dfcb",
        )
        label(42, 52, "A sliding guide for stationless pickup", 46, V.PAPER)
        items = self.parts(np.array([-6.4, 0, 24]), drone=False, hardware=False) + [
            v.piece(self.brick, V.BLUE)
        ]
        im.paste(
            v.proj(items, [0, 0, 56], 224, -49, 16, (786, 605), (0.5, 0.5)), (8, 182)
        )
        items = [
            v.piece(self.air[i], c) for i, c in [(1, V.GREEN), (8, LIME), (9, RED)]
        ]
        im.paste(
            v.proj(items, [0, 0, 43], 151, -63, 12, (786, 605), (0.5, 0.5)), (804, 182)
        )
        pen.line((800, 158, 800, 806), fill="#b9c9c3", width=2)
        label(44, 152, "01    Align before the forks engage", 28)
        label(841, 152, "02    Inside the fork assembly", 28)
        for x, color, name in [
            (45, V.BLUE, "Brick"),
            (230, V.ORANGE, "Forks"),
            (415, V.PURPLE, "Side guides"),
            (845, V.GREEN, "Spine"),
            (1035, LIME, "Shuttle"),
            (1240, RED, "Follower"),
        ]:
            pen.rectangle((x, 779, x + 25, 804), fill=tuple(color))
            label(x + 36, 776, name, 22)
        pen.rectangle((0, 842, 1600, 990), fill="#e0e9e5")
        label(
            44,
            868,
            "The four pads find two valleys as the fork descends. The shuttle slides as the hooks engage.",
            26,
        )
        label(
            44,
            920,
            "Motion study only. Springs, damping and vertical retention still need a physical design.",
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
            az = -7 if case["source"] == "final-axes" else -51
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
            "G7D   2x    /    NO LIVE RECENTERING     •     SIMULATED, UNCALIBRATED CONTACT",
            case["label"] + "    /    " + phase.capitalize(),
            foot,
            case["outcome"].upper(),
        )


def main():
    t = time.monotonic()
    out = directory("visual")
    d = Drawing(out)
    d.poster()
    with gzip.open(HERE / "results/edge/rows.jsonl.gz", "rt") as f:
        rows = list(map(json.loads, f))
    cases = []
    for case, label in [
        (next(r for r in rows if r["outcome"] == "pass"), "20 mm at both ends"),
        (rows[76], "Brick displaced"),
    ]:
        frames = []
        r = run(case["inputs"], guide(), tuned(), frames)
        for key in ("outcome", "clean", "forbidden", "pilot_mm", "before_release"):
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
                d.travel = np.asarray(q[14:16]) * 1000
                yield d.replay(case, phase, q, 2 * i)

    d.v.write_video("cycles.mp4", movie(), fps=25)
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
