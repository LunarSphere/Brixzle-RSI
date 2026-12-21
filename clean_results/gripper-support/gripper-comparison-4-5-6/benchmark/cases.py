"""Matched independent approach and destination inputs in explicit bench units."""
import math
import random

LAYOUTS = ("foundation", "stack", "overhang1", "overhang2", "overhang3")
RADII = (0, 5, 10, 16, 20, 25, 30, 35, 40)


def cases(seed=249617, n=100, radius=16):
    if not (isinstance(n, int) and n > 0 and 0 <= radius <= 100):
        raise ValueError("Expected positive count and radius in [0,100] mm")
    rng = random.Random(seed)
    for layout in LAYOUTS:
        for i in range(n):
            row = dict(layout=layout, i=i, mu=rng.uniform(0.2, 0.5),
                       tolerance_mm=rng.uniform(-0.15, 0.15),
                       accel_m_s2=rng.uniform(0.5, 2.0))
            for prefix in ("pick_", "place_"):
                a = rng.uniform(-math.pi, math.pi)
                r = radius * math.sqrt(rng.random())
                row[prefix+"x_mm"] = r * math.cos(a)
                row[prefix+"y_mm"] = r * math.sin(a)
                row[prefix+"z_mm"] = rng.uniform(-16, 16)
                for axis in ("yaw", "pitch", "roll"):
                    row[prefix+axis+"_deg"] = rng.uniform(-5, 5)
            yield row


def interval(k, n):
    """Two-sided Wilson score interval at 95%, for a binomial proportion."""
    if not 0 <= k <= n or not n:
        raise ValueError("Expected 0 <= k <= n with n positive")
    p, z = k/n, 1.959964
    a = z*z/n
    h = z*math.sqrt((p*(1-p)+a/4)/n)
    return [max(0., (p+a/2-h)/(1+a)), min(1., (p+a/2+h)/(1+a))]
