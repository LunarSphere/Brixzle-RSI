"""Additional vetoes using only timestamped synthetic observations. Units mm, ms and degrees."""

import math
import numpy as np

from guides7c import B  # noqa: F401  # Adds the sibling G7B model to the import path.
from sight7b import Cameras, assess as previous


def assess(frames, *, paired=True):
    decision = previous(frames, paired=paired)
    if decision != "lift":
        return decision
    # An apparent lift with a short insertion at either pair can shed the brick.
    # Limit the fraction of bearing width consumed before accepting the pull.
    recent = [q["offsets_mm"] for q in frames[-5:] if q is not None][-3:]
    insertion = np.median(recent, axis=0)[:, 0]
    return "unload" if np.any(insertion < -1.5) else "lift"


def within_mouth(x, y, yaw, reserve_mm=1.0):
    """Conservative clearance estimate for large lateral corrections by contact."""
    if reserve_mm not in (0.0, 1.0):
        raise ValueError("unknown long-range margin")
    if yaw is None or not np.isfinite([x, y, yaw]).all() or abs(yaw) > 10:
        return False
    if abs(y) <= 9:
        return abs(x) <= 6
    skew = abs(math.sin(math.radians(yaw)))
    return abs(y) <= 42 and 58 * skew <= 1.5 and abs(x) + 28 * skew <= 2 - reserve_mm


class Marks(Cameras):
    def __init__(self, row):
        super().__init__(row)
        self.headings = []

    def observe(self, camera, points, tag, model=None, data=None):
        detected = super().observe(camera, points, tag, model, data)
        if tag == "deck" and detected is not None:
            x, y, _ = detected[1] - detected[0]
            self.headings.append((round(data.time * 1000), math.degrees(math.atan2(y, x))))
        return detected

    def heading(self, now):
        valid = [a for t, a in self.headings if self.lag <= now - t <= 140]
        return float(np.median(valid[-3:])) if len(valid) >= 2 else None
