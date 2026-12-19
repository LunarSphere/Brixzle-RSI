"""Non-actuating proof monitor. External 3-D detections in metres, timestamps in seconds.

One JSON line per synchronized exposure. The program emits a classification
only. It opens no device, radio or motor interface.
"""

from dataclasses import dataclass
from collections import deque
import json
from pathlib import Path
import sys

import numpy as np
from sight7b import BOARD, FORK, WING, assess


@dataclass(frozen=True)
class Transform:
    rotation: np.ndarray
    shift: np.ndarray
    rms_m: float

    def apply(self, pair):
        p = np.asarray(pair, dtype=float)
        if p.shape != (2, 3) or not np.isfinite(p).all():
            raise ValueError("expected two finite 3-D observations")
        return (p @ self.rotation + self.shift) * 1000


def fit(camera_m, world_m):
    """Rigid least-squares alignment into the Lighthouse bench coordinate frame."""
    a, b = (np.asarray(q, dtype=float) for q in (camera_m, world_m))
    if (
        a.ndim != 2
        or a.shape != b.shape
        or len(a) < 4
        or a.shape[1] != 3
        or not np.isfinite([a, b]).all()
    ):
        raise ValueError("provide at least four matched points")
    x, y = a - a.mean(0), b - b.mean(0)
    if min(np.linalg.svd(q, compute_uv=False)[1] for q in (x, y)) < 0.01:
        raise ValueError("insufficient spread across two axes")
    u, _, vt = np.linalg.svd(x.T @ y)
    rot = u @ np.diag([1, 1, np.sign(np.linalg.det(u @ vt))]) @ vt
    error = float(np.sqrt(np.mean(np.sum((x @ rot - y) ** 2, axis=1))))
    if error > 0.001:
        raise ValueError("registration RMS above 1 mm")
    return Transform(rot, b.mean(0) - a.mean(0) @ rot, error)


def feature(row, top, side, now):
    """Both references must see the same carrier. Missing observations fail closed."""
    if row is None:
        return None
    try:
        times = np.array([row[k + "_s"] for k in ("d455", "d405", "lighthouse")], float)
        if (
            not np.isfinite(times).all()
            or np.ptp(times) > 0.02
            or times.max() > now
            or now - times.min() > 0.25
        ):
            return None
        board = top.apply(row["d455_m"])
        fork = side.apply(row["fork_m"])
        wing = side.apply(row["wing_m"])
        lighthouse = np.asarray(row["lighthouse_m"], float) * 1000
        if lighthouse.shape != (3,) or not np.isfinite(lighthouse).all():
            return None
    except (KeyError, TypeError, ValueError):
        return None
    for points, reference in ((board, BOARD), (fork, FORK), (wing, WING)):
        if np.linalg.norm(np.diff(points - reference, axis=0)) > 6:
            return None
    deck = (board - BOARD).mean(axis=0)
    predicted = (fork - FORK).mean(axis=0) + [2.0, 0.0, 104.0]
    if np.linalg.norm(deck - predicted) > 6 or np.linalg.norm(deck - lighthouse) > 45:
        return None
    return dict(ms=round(times[1] * 1000), offsets_mm=((fork - FORK) - (wing - WING)).tolist())


def decide(rows, top, side, now):
    if not np.isfinite(now):
        return "hold"
    observations = [feature(row, top, side, now) for row in list(rows)[-5:]]
    latest = next((o for o in reversed(observations) if o), None)
    if latest is None or now * 1000 - latest["ms"] > 100:
        return "hold"
    return assess(observations)


if __name__ == "__main__":
    targets = json.loads(Path(sys.argv[1]).read_text())
    top, side = [fit(**targets[k]) for k in ("d455", "d405")]
    window = deque(maxlen=5)
    for line in sys.stdin:
        try:
            event = json.loads(line)
            if event.get("reset"):
                window.clear()
            window.append(event["frame"])
            decision = decide(window, top, side, float(event["now_s"]))
        except (ValueError, TypeError, KeyError, AttributeError):
            window.clear()
            decision = "hold"
        print(decision, flush=True)
