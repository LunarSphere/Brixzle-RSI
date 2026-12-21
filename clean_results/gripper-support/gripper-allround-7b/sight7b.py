"""Offline camera model and engagement classifier. Millimetres and pixels.

The pinholes are proposed bench extrinsics and illustrative intrinsics. Only
the synthetic sensor uses scene poses. assess() accepts timestamped features.
"""

from dataclasses import dataclass
from pathlib import Path
import json
import sys

import mujoco
import numpy as np


@dataclass(frozen=True)
class Pinhole:
    origin: tuple
    axes: tuple
    focal: float
    width: int = 1280
    height: int = 720

    def pixels(self, xyz):
        local = (np.asarray(xyz) - self.origin) @ np.asarray(self.axes).T
        uv = local[..., :2] * self.focal / local[..., 2:] + [self.width / 2, self.height / 2]
        return np.concatenate([uv, local[..., 2:]], axis=-1)

    def world(self, uvd):
        depth = uvd[..., 2:]
        xy = (uvd[..., :2] - [self.width / 2, self.height / 2]) * depth / self.focal
        return np.concatenate([xy, depth], axis=-1) @ self.axes + self.origin


TOP = Pinhole((174.0, -118.0, 820.0), ((1, 0, 0), (0, -1, 0), (0, 0, -1)), 710.0)
SIDE = Pinhole((174.0, -522.0, 113.0), ((1, 0, 0), (0, 0, -1), (0, 1, 0)), 745.0)
# Near-facing marks on the orange stems and on the intact downstream wing.
FORK = np.array([[-8.0, -32.0, 72.0], [50.0, -32.0, 72.0]])
WING = np.array([[-4.0, -28.0, 58.235], [54.0, -28.0, 58.235]])
BOARD = np.array([[-13.0, 0.0, 17.0], [13.0, 0.0, 17.0]])
# The slots differ at the two crests. Pair the short and long slots at a seam.
SURVEY = np.array([[x + 4, y, 58.396] for x in (-8.0, 50.0) for y in (-27.0, 27.0)])


def assess(frames, *, paired=True):
    """Decide from paired observations at both ends in the last five samples."""
    recent = frames[-5:]
    if len(recent) < 3 or all(f is None for f in recent[-2:]):
        return "hold"
    valid = [f for f in recent if f is not None]
    if len(valid) < 3:
        return "hold"
    try:
        stamps = np.asarray([f["ms"] for f in valid], dtype=float)
        offsets = np.asarray([f["offsets_mm"] for f in valid], dtype=float)
    except (TypeError, ValueError, KeyError, OverflowError):
        return "hold"
    if (
        stamps.shape != (len(valid),)
        or not np.isfinite(stamps).all()
        or np.any(np.diff(stamps) <= 0)
        or stamps[-1] - stamps[0] > 210
    ):
        return "hold"
    if offsets.shape != (len(valid), 2, 3) or not np.isfinite(offsets).all():
        return "hold"
    last = np.median(offsets[-3:], axis=0)
    # Reject an apparently engaged near end if the far end is lower.
    if paired and np.ptp(np.median(offsets[:, :, 2], axis=0)) > 1.2 and np.min(last[:, 2]) <= 4:
        return "unload"
    if np.all(np.abs(last) < [2.35, 2.75, 2.05]) and np.all(
        np.ptp(offsets[-3:, :, 2], axis=0) < 1.8
    ):
        return "lift"
    if np.min(last[:, 2]) > 4.0:
        return "empty"
    return "unload"


def seated(samples, goal):
    valid = [q["wing_mm"] for q in samples[-7:] if q is not None]
    if len(valid) < 3:
        return False
    # A visual interlock for gross errors. The scored seat is stricter.
    return bool(np.all(np.abs(np.median(valid, axis=0) - goal) < [3.0, 3.0, 2.4]))


class Cameras:
    def __init__(self, row):
        self.rng = np.random.default_rng(row.get("camera_seed", 713))
        self.noise = row.get("noise", 1.0)
        self.loss = row.get("loss", 0.025)
        self.lag = row.get("lag_ms", 40.0)
        self.disagree = row.get("disagree_mm", 0.0)
        if not (
            np.isfinite([self.noise, self.loss, self.lag, self.disagree]).all()
            and 0 <= self.loss <= 1
            and self.lag >= 0
            and self.noise >= 0
        ):
            raise ValueError("invalid camera assumptions")
        self.counts = {}

    def observe(self, camera, points, tag, model=None, data=None):
        raw = camera.pixels(points)
        u, v, z = raw.T
        reason = "visible"
        if (
            (z <= 0).any()
            or (u < 0).any()
            or (v < 0).any()
            or (u >= camera.width).any()
            or (v >= camera.height).any()
        ):
            reason = "outside"
        elif self.rng.random() < self.loss:
            reason = "lost"
        elif model is not None:
            eye = np.asarray(camera.origin) * 0.001
            for p in points:
                ray = p * 0.001 - eye
                length = np.linalg.norm(ray)
                hit = mujoco.mj_ray(model, data, eye, ray / length, None, True, -1, None)
                if 0 < hit < length - 0.0006:
                    reason = "occluded"
                    break
        key = tag + "/" + reason
        self.counts[key] = self.counts.get(key, 0) + 1
        if reason != "visible":
            return None
        # Assumed landmark-centre and depth errors. These are not device specs.
        sigma = [0.55, 0.55, 2.0] if camera == TOP else [0.45, 0.45, 0.85]
        return camera.world(raw + self.rng.normal(size=raw.shape) * sigma * self.noise)

    def survey(self, origin, placement):
        # Recorded before the carrier enters the view. Each lower brick is
        # surveyed separately. The midpoint between the two is the desired bond.
        centers = []
        for dx in (-58.0, 58.0) if placement else (0.0,):
            seen = []
            for _ in range(5):
                xyz = self.observe(
                    TOP, SURVEY + origin + [dx, 0, -11 if placement else 0], "survey"
                )
                if xyz is not None:
                    seen.append((xyz - SURVEY).mean(axis=0))
            if len(seen) < 3:
                return None
            centers.append(np.median(seen, axis=0))
        return np.mean(centers, axis=0) + [0, 0, 11 if placement else 0]

    def deck(self, model, data, body):
        r = data.xmat[body].reshape(3, 3)
        points = BOARD @ r.T + data.xpos[body] * 1000
        seen = self.observe(TOP, points, "deck", model, data)
        if seen is None:
            return None
        return seen.mean(axis=0) - [0, 0, 17]

    def sample(self, model, data, drone, brick, zero):
        def transform(body, marks):
            return marks @ data.xmat[body].reshape(3, 3).T + data.xpos[body] * 1000

        fork = self.observe(SIDE, transform(drone, FORK - zero), "fork", model, data)
        wing = self.observe(SIDE, transform(brick, WING), "wing", model, data)
        deck = self.deck(model, data, drone)
        if fork is None or wing is None or deck is None:
            return None
        fork[:, 0] += self.disagree
        disagreement = np.linalg.norm(((fork - FORK).mean(axis=0) + zero - deck)[:2])
        if disagreement > 6:
            self.counts["disagree"] = self.counts.get("disagree", 0) + 1
            return None
        return dict(
            ms=round(data.time * 1000),
            offsets_mm=((fork - FORK) - (wing - WING)).tolist(),
            deck_mm=deck.tolist(),
            wing_mm=(wing - WING).mean(axis=0).tolist(),
        )


if __name__ == "__main__":
    # Input JSON lines contain one feature frame per line, or null for missing.
    history = []
    with Path(sys.argv[1]).open() as stream:
        for line in stream:
            history.append(json.loads(line))
            print(assess(history))
