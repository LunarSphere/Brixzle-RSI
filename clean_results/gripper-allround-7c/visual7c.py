"""CAD and simulated outcomes with no camera-guided position commands."""

import gzip
import json
import sys
import time
from unittest.mock import patch

import numpy as np
from PIL import Image, ImageDraw

from guides7c import B, C, G, S, HERE, FINAL, assembly, directory, run, lips, ribs, shell
import visual7b as V

BLADE = [197, 55, 89]
METAL = [134, 85, 115]


class Drawing(V.Drawing):
    def __init__(self, out):
        with patch.object(V, "HERE", HERE), patch.object(V, "DESIGN", B.SADDLE):
            super().__init__(out)
        self.air = [C.D.to_mesh(q) for q in assembly(FINAL)]
        self.separated = []
        for i, (face, web) in enumerate(zip(lips(FINAL), ribs(FINAL))):
            blade = shell(face).fuse(shell(web)).translate((C.PEAKS[0], 0, 0))
            fixed = assembly(FINAL)[8 + i].cut(blade).fuse(assembly(FINAL)[10 + i]).clean()
            self.separated.append((C.D.to_mesh(blade), C.D.to_mesh(fixed)))
        self.stationary = self.scene()

    def parts(self, shift=np.zeros(3), r=np.eye(3), *, drone=True, hardware=True, spread=0.0):
        parts = super().parts(shift, r, drone=drone, hardware=hardware, spread=spread)
        if spread:
            for i, (blade, bracket) in enumerate(self.separated):
                sign = 1 if i else -1
                for m, color, offset in [
                    (blade, BLADE, [-14, sign * 16, -29]),
                    (bracket, METAL, [-14, sign * 7, -12]),
                ]:
                    parts.append(self.v.piece(m, color, shift + r @ (spread * np.array(offset)), r))
            return parts
        for i, m in enumerate(self.air[8:]):
            parts.append(self.v.piece(m, BLADE if i < 2 else METAL, shift, r))
        return parts

    def poster(self):
        v = self.v
        im = Image.new("RGB", (1680, 1050), V.PAPER)
        pen = ImageDraw.Draw(im)

        def text(x, y, words, sz=23, color=V.INK, bold=True):
            pen.text((x, y), words, fill=color, font=v.font(sz, bold))

        pen.rectangle((0, 0, 1680, 123), fill=V.INK)
        text(
            42,
            18,
            "G7C     /     PASSIVE FORK     +     ALLROUND                                      UNPOWERED BENCH CONCEPT",
            20,
            "#80dfc6",
        )
        text(40, 49, "Side guides for a pickup without live recentering", 46, V.PAPER)
        loaded = self.parts() + [v.piece(self.brick, V.BLUE)]
        free = self.parts(drone=False, hardware=False, spread=1)
        im.paste(v.proj(loaded, [0, 0, 66], 226, -46, 15, (805, 620), (0.50, 0.5)), (10, 170))
        im.paste(v.proj(free, [13, 0, 51], 228, -31, 19, (805, 620), (0.5, 0.5)), (848, 170))
        pen.line((837, 165, 837, 772), fill="#becfc9", width=2)
        text(42, 146, "01    Carry position", 26)
        text(880, 146, "02    Separated joints", 26)
        for x, c, label in [
            (42, V.BLUE, "Brick"),
            (213, V.GOLD, "Mount"),
            (394, V.GREEN, "Spine"),
            (559, V.ORANGE, "Forks"),
            (880, BLADE, "Blades and brackets"),
            (1230, V.PURPLE, "Guides"),
            (1430, V.TEAL, "Heels"),
        ]:
            pen.rounded_rectangle((x, 800, x + 24, 824), radius=4, fill=tuple(c))
            text(x + 35, 798, label, 22)
        pen.rectangle((0, 859, 1680, 1050), fill="#e2e9e6")
        for x, h, lines in [
            (
                42,
                "Lower vertically",
                ["The red blades guide the first fork", "toward the sides of the brick."],
            ),
            (
                578,
                "Engage the four toes",
                ["The violet guides lead into the slots.", "Slide under the lips before lifting."],
            ),
            (
                1130,
                "Release on the stack",
                ["Let the brick settle. Lower the fork", "4 mm and reverse the 6.4 mm slide."],
            ),
        ]:
            text(x, 886, h, 27)
            for i, line in enumerate(lines):
                text(x, 935 + 32 * i, line, 23, "#2e4d56", False)
        im.save(self.out / "assembly.png")

    def build_steps(self):
        v = self.v
        tag = "G7C    /    UNPOWERED ASSEMBLY     •     IDEAL CAD MOTION"
        for i in range(135):
            fraction = 1 - np.clip((i - 34) / 71, 0, 1)
            items = self.parts(drone=False, hardware=False, spread=fraction)
            yield v.title(
                v.proj(items, [13, 0, 52], 389, -50 + 0.29 * i, 17),
                tag,
                "Square both bridges on the spine",
                "Long guides on the first bridge. Short heels on the second. Each red blade slopes outward.",
            )
        for i in range(108):
            gap = 1 - np.clip((i - 28) / 49, 0, 1)
            items = self.parts(drone=False, hardware=False, spread=gap)
            yield v.title(
                v.proj(items, [-3, -37, 54], 166, -64 + i * 0.32, 10),
                tag,
                "Seat the blade against the bracket",
                "The rib faces up. Its inner end meets the pad. Keep the underside smooth and free of glue.",
            )
        for i in range(178):
            a, b, c, d, e, f = [np.clip((i - k) / 22, 0, 1) for k in (5, 34, 61, 87, 115, 143)]
            delta = np.array([-6.4 * (1 - b + e), 0, 18 * (1 - a) - 4 + 4 * c - 4 * d + 22 * f])
            items = self.parts(delta, drone=False, hardware=False) + [v.piece(self.brick, V.BLUE)]
            phase = [
                "Lower the fork",
                "Slide under all four lips",
                "Take up slack",
                "Unload the fork",
                "Reverse the slide",
                "Withdraw",
            ][sum(i >= k for k in (34, 61, 87, 115, 143))]
            yield v.title(
                v.proj(items, [5, 0, 54], 264, -55, 6),
                tag,
                phase,
                "The brick stays supported. Hand stroke from the slots to the carrying position is 6.4 mm.",
            )

    def replay(self, case):
        v = self.v
        end = S.F.seat_pose(S.P, S.landing("stack")[1])[0]
        start = end * [1, 0, 0] - [0, 236, 0]
        row = case["inputs"]
        for i, (phase, coords) in enumerate(case["frames"]):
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
                view = v.proj(pieces, start + [0, 0, 72 + 0.5 * high], 415 + 2.15 * high, az, 8)
            elif phase in ("carry", "brake", "approach", "check stack", "return", "clear stack"):
                view = v.proj(pieces, (start + end) / 2 + [0, 0, 142], 885, -18, 12)
            else:
                view = v.proj(pieces, end + [0, 0, 96], 490, -68, 10)
            foot = "Pickup (%+.1f, %+.1f) mm" % (row["pick_x_mm"], row["pick_y_mm"])
            if row["phase"] == "cycle":
                foot += "      Stack (%+.1f, %+.1f) mm" % (row["place_x_mm"], row["place_y_mm"])
            foot += "      %.2f s" % (i * 0.04)
            yield v.title(
                view,
                "G7C    /    NO LIVE RECENTERING     •     SIMULATED, UNCALIBRATED CONTACT",
                case["label"] + "    /    " + phase.capitalize(),
                foot,
                case["outcome"].upper(),
            )


def records():
    def read(stage):
        with gzip.open(HERE / "results" / stage / "rows.jsonl.gz", "rt") as f:
            return list(map(json.loads, f))

    lateral = next(
        r for r in read("final-axes") if r["inputs"]["radius"] == 40 and r["inputs"]["i"] == 4
    )
    rows = read("confirm")
    success = max(
        (r for r in rows if r["outcome"] == "pass"), key=lambda r: abs(r["inputs"]["pick_y_mm"])
    )
    refusal = next(
        r
        for r in rows
        if r["inputs"]["radius"] == 40
        and r["inputs"]["boundary"]
        and r["outcome"] == "outside mouth"
    )
    returned = max(
        (r for r in rows if r["outcome"] == "outside stack"),
        key=lambda r: np.hypot(r["inputs"]["place_x_mm"], r["inputs"]["place_y_mm"]),
    )
    for src, label, stored in [
        ("final-axes", "Sideways pickup only", lateral),
        ("confirm", "First approach refused", refusal),
        ("confirm", "Return with the load", returned),
        ("confirm", "Complete transfer", success),
    ]:
        frames = []
        r = run(stored["inputs"], frames=frames)
        for key in ("outcome", "forbidden", "pickup", "motion", "clean"):
            assert r[key] == stored[key], key
        yield dict(
            inputs=stored["inputs"], label=label, source=src, outcome=r["outcome"], frames=frames
        )


def main():
    t = time.monotonic()
    out = directory("visual")
    d = Drawing(out)
    d.poster()
    if "--assembly" in sys.argv:
        d.v.write_video("assembly.mp4", d.build_steps(), fps=25)
        B.save(out / "assembly.json", dict(label="ideal CAD motion", seconds=time.monotonic() - t))
        return
    rows = []
    if "--poster" not in sys.argv:
        rows = list(records())
        d.v.write_video("cycles.mp4", (f for case in rows for f in d.replay(case)), fps=25)
        with gzip.open(out / "frames.json.gz", "wt") as f:
            json.dump(rows, f, allow_nan=False)
    B.save(
        out / "render.json",
        dict(
            label="simulated, uncalibrated contact",
            seconds=time.monotonic() - t,
            cases=[
                dict(count=len(r["frames"]), **{k: v for k, v in r.items() if k != "frames"})
                for r in rows
            ],
        ),
    )


if __name__ == "__main__":
    main()
