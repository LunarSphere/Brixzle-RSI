"""G7F assembly instructions from the exported design's solids."""

import time
from unittest.mock import patch

from joints7f import HERE, SLIDE, B, C, assembled, directory
from PIL import Image, ImageDraw
from verify7f import sample_parts

# isort: split
import visual7b as V


class Drawing(V.Drawing):
    def __init__(self, out):
        with patch.object(V, "HERE", HERE), patch.object(V, "DESIGN", B.SADDLE):
            super().__init__(out)
        self.air = [C.D.to_mesh(q) for q in assembled()]
        sample = sample_parts()
        self.fit = [C.D.to_mesh(q) for q in sample]
        # Cut the near wall away so each ledge can be seen under its hook.
        back = C.cq.Workplane("XY").box(30, 0.08, 15).translate((2, 0, 100)).val()
        self.section = C.D.to_mesh(sample[0].intersect(back))
        self.colors = [V.GOLD, V.GREEN, V.ORANGE, V.PURPLE, V.TEAL, V.GREEN]

    def detail(self, stage, p, size):
        piece = self.v.piece

        def fit(n, z=0):
            return piece(self.fit[n], self.colors[n], (0, 0, z))

        if stage < 3:
            dx = SLIDE * (1 - p) if stage == 2 else SLIDE
            dz = 6 * (1 - p) if stage == 0 else 0
            items = [
                fit(1),
                piece(self.fit[0] if stage == 0 else self.section, V.GOLD, (dx, 0, dz)),
            ]
            target = [2.9, 0, 101 if stage == 0 else 98]
            span, az, el = (33, -69, 27) if stage == 0 else (26, -90, 0)
        elif stage == 3:
            items = [fit(5), fit(2, 11 * (1 - p))]
            target, span, az, el = [-8, 0, 82], 44, -35, 16
        elif stage == 4:
            items = [fit(5), fit(2), fit(3, -11 * (1 - p)), fit(4, -11 * (1 - p))]
            target, span, az, el = [-8, 0, 68], 54, -32, 15
        else:
            items = [piece(q, c) for q, c in zip(self.air, V.COLORS, strict=True)]
            target, span, az, el = [15, 0, 65], 137, -89 + 40 * p, 16
        image = self.v.proj(items, target, span, az, el, size, (0.5, 0.5))
        pen = ImageDraw.Draw(image)
        w, h = size

        def arrow(x, y, dx, dy):
            start = (x * w, y * h)
            tip = ((x + dx) * w, (y + dy) * h)
            r = 0.021 * w
            e = complex(dx, dy) / abs(complex(dx, dy)) * r
            wings = [
                (tip[0] - e.real + s * e.imag * 0.6, tip[1] - e.imag - s * e.real * 0.6)
                for s in (-1, 1)
            ]
            pen.line([start, tip], fill=V.INK, width=round(w * 0.007))
            pen.polygon([tip, *wings], fill=V.INK)

        if stage == 0:
            arrow(0.09, 0.22, 0, 0.20)
        if stage == 1:
            arrow(0.68, 0.15, -0.32, 0)
        if stage == 3:
            arrow(0.095, 0.24, 0, 0.18)
        if stage == 4:
            arrow(0.15, 0.76, 0, -0.2)
        return image

    def poster(self):
        im = Image.new("RGB", (1800, 1250), V.PAPER)
        d = ImageDraw.Draw(im)

        def text(x, y, s, n=24, col=V.INK, b=True):
            d.text((x, y), s, fill=col, font=self.v.font(n, b))

        d.rectangle((0, 0, 1800, 123), fill=V.INK)
        text(
            38,
            18,
            "G7F     /     HAND ASSEMBLY                                       FIT SAMPLES   ·   PLATE 1",
            20,
            "#8bdecd",
        )
        text(35, 50, "Two hooks hold the mount while the glue sets", 46, V.PAPER)
        for i, (title, first, second) in enumerate(
            [
                (
                    "1    Lower the mount",
                    "Hooks point right. Ledges face up.",
                    "Fit both hooks through the wide openings.",
                ),
                (
                    "2    Rest on both shoulders",
                    "Cutaway view. Hold the spine still.",
                    "Slide the gold mount 1.8 mm to the left.",
                ),
                (
                    "3    Check both ledges",
                    "Gold sits under both hooks. Ends sit flush.",
                    "Reverse the slide to separate. Glue after fitting.",
                ),
                (
                    "4    Lower each bridge",
                    "Fit the middle slot over the green spine.",
                    "Push down until the two notches meet.",
                ),
                (
                    "5    Push the guides up",
                    "Use the two small slots under each bridge.",
                    "The sample takes one guide and one heel.",
                ),
                (
                    "6    Check the full fork",
                    "Both long guides go by the mount.",
                    "Both heels go on the far bridge.",
                ),
            ]
        ):
            x = 600 * (i % 3)
            y = 142 + 502 * (i // 3)
            im.paste(self.detail(i, 0 if i < 5 else 0.58, (580, 376)), (x + 10, y + 43))
            text(x + 29, y + 5, title, 30)
            text(x + 29, y + 419, first, 23)
            text(x + 29, y + 452, second, 22, b=False)
        for x in (600, 1200):
            d.line((x, 149, x, 1127), fill="#b6c8c5", width=2)
        d.line((30, 635, 1770, 635), fill="#b6c8c5", width=2)
        d.rectangle((0, 1153, 1800, 1250), fill="#dfeae7")
        for x, c, s in [
            (38, V.GOLD, "Mount"),
            (242, V.GREEN, "Spine"),
            (422, V.ORANGE, "Bridge"),
            (625, V.PURPLE, "Long guide"),
            (880, V.TEAL, "Heel"),
        ]:
            d.rectangle((x, 1189, x + 26, 1215), fill=tuple(c))
            text(x + 38, 1187, s, 24)
        text(1080, 1188, "Dry-fit first. The mount can still slide back.", 24)
        im.save(self.out / "assembly.png")

    def frames(self):
        for i, (title, foot) in enumerate(
            [
                (
                    "Lower the gold mount over both hooks",
                    "Hold the spine with hooks pointing right. The two stepped openings face up.",
                ),
                (
                    "Look inside the joint",
                    "Center section. The mount sits flat on the green shoulders. Both hooks can still lift out.",
                ),
                (
                    "Slide the mount left by 1.8 mm",
                    "Check for gold under both hooks. Reverse to remove. Adhesive must prevent reverse sliding.",
                ),
                (
                    "Lower the bridge onto the spine",
                    "Use the middle slot for the spine. Repeat on the second bridge of the full fork.",
                ),
                (
                    "Push the guides into the two small slots",
                    "The sample shows one of each. On the full fork, use a matched pair on each bridge.",
                ),
                (
                    "Check the full assembly",
                    "Long guides by the mount. Short heels at the far end. Check every joint before gluing.",
                ),
            ]
        ):
            for j in range(84):
                u = max(0.0, min(1.0, (j - 12) / 50))
                p = u * u * (3 - 2 * u)
                im = Image.new("RGB", (1280, 720), V.PAPER)
                im.paste(self.detail(i, p, (880, 580)), (200, 88))
                yield self.v.title(
                    im,
                    f"G7F   /   {i + 1:02}     "
                    + ("FIT SAMPLES" if i < 5 else "FULL FORK"),
                    title,
                    foot,
                )


if __name__ == "__main__":
    start = time.monotonic()
    out = directory("visual")
    drawing = Drawing(out)
    drawing.poster()
    drawing.v.write_video("assembly.mp4", drawing.frames())
    B.save(
        out / "render.json",
        {"seconds": time.monotonic() - start, "fps": 24, "frames": 6 * 84},
    )
