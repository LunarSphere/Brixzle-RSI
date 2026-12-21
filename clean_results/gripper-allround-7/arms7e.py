"""Reduced-order passive arm screen. Spring hinges approximate bending zones."""

from dataclasses import asdict, dataclass, replace

import numpy as np
from rigid7e import C, G, Rails, S, tuned


def line(body, name, a, b, radius):
    S.ET.SubElement(
        body,
        "geom",
        name=name,
        type="capsule",
        fromto=S._numbers(np.r_[a, b] * 0.001),
        size=str(radius * 0.001),
        density="1250",
    )


def inertia(body):
    # Capsule inertia approximated by a cylinder of equal volume.
    segments = []
    for geom in body.findall("geom"):
        a, b = np.fromstring(geom.get("fromto"), sep=" ").reshape(2, 3)
        r = float(geom.get("size"))
        length = np.linalg.norm(b - a)
        axis = (b - a) / length
        h = length + 4 * r / 3
        mass = 1250 * np.pi * r * r * h
        proj = np.outer(axis, axis)
        J = mass * (r * r / 2 * proj + (h * h / 12 + r * r / 4) * (np.eye(3) - proj))
        segments.append((mass, (a + b) / 2, J))
    mass = sum(m for m, _, _ in segments)
    com = sum(m * p for m, p, _ in segments) / mass
    J = sum(
        t + m * (np.eye(3) * np.dot(p - com, p - com) - np.outer(p - com, p - com))
        for m, p, t in segments
    )
    S.ET.SubElement(
        body,
        "inertial",
        mass=str(mass),
        pos=S._numbers(com),
        fullinertia=" ".join(map(str, J[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]])),
    )


@dataclass(frozen=True)
class Flex(Rails):
    original: bool = True
    stock: bool = True
    root: float = 0.002
    elbow: float = 0.00055
    damping: float = 0.03
    reach_x: float = 36.0
    elbow_z: float = 38.0
    pad_z: float = 7.0
    pad_y: float = 4.85
    lead: float = 6.4
    width: float = 1.8
    friction: float = 0.0

    def __post_init__(self):
        super().__post_init__()
        if (
            not np.isfinite(list(asdict(self).values())).all()
            or min(self.root, self.elbow, self.width, self.pad_z, self.pad_y) <= 0
            or not (
                23 < self.reach_x < 48
                and 25 < self.elbow_z < 52
                and 0 <= self.damping <= 0.5
                and 0 <= self.friction <= 0.001
            )
        ):
            raise ValueError("invalid guide")

    def points(self, peak):
        return np.array(
            [
                [peak, 0, 74.8],
                [peak - self.reach_x, 0, self.elbow_z],
                [peak - 28 + self.lead, 0, self.pad_z],
            ]
        )

    def install(self, drone):
        for i, x in enumerate(C.PEAKS):
            a, b, c = self.points(x)
            parent = drone
            for key, k, origin, p, q in (
                ("root", self.root, G.ZERO, a, b),
                ("elbow", self.elbow, a, b, c),
            ):
                name = f"arm_{i}_{key}"
                body = S.ET.SubElement(
                    parent, "body", name=name, pos=S._numbers((p - origin) * 0.001)
                )
                S.ET.SubElement(
                    body,
                    "joint",
                    name=name,
                    type="hinge",
                    axis="0 1 0",
                    pos="0 0 0",
                    stiffness=str(k),
                    damping=str(self.damping * k),
                    frictionloss=str(self.friction),
                )
                line(body, name, np.zeros(3), q - p, self.width / 2)
                if key == "root":
                    inertia(body)
                parent = body
            # Pads and transverse foot are one continuous piece. Only the underside is intended contact.
            l = c - b
            line(
                body,
                f"bridge_{i}",
                l + [0, -self.pad_y, 0.9],
                l + [0, self.pad_y, 0.9],
                0.9,
            )
            for j, y in enumerate((-self.pad_y, self.pad_y)):
                line(body, f"pad_{i}_{j}", l + [-2.5, y, 0], l + [2.5, y, 0], 1.5)
            inertia(body)


def pilot():
    return replace(tuned(), dragback=0.0025)


def folded():
    s = Flex()
    m = pilot()
    return {
        "flex": (s, m),
        "firm": (replace(s, root=0.004, elbow=0.001), m),
        "wide": (replace(s, reach_x=43, elbow_z=40, root=0.003, elbow=0.001), m),
        "damped": (replace(s, root=0.003, elbow=0.0009, damping=0.12), m),
    }


@dataclass(frozen=True)
class Swing(Rails):
    original: bool = True
    stock: bool = True
    pivot_z: float = 68.0
    neutral: float = 24.0
    carry_z: float = 17.6
    pad_y: float = 4.85
    spring: float = 0.003
    damping: float = 0.00009
    friction: float = 0.000006
    width: float = 2.0

    def __post_init__(self):
        super().__post_init__()
        if not (
            56 <= self.pivot_z <= 72
            and 12 <= self.neutral <= 36
            and 15 <= self.carry_z <= 23
            and min(self.spring, self.friction, self.damping) >= 0
            and self.width >= 1.2
        ):
            raise ValueError("invalid swing")

    def pivot(self):
        return np.array([C.PEAKS[0], 0, self.pivot_z])

    def tip(self):
        length2 = 30**2 + (self.pivot_z - self.carry_z) ** 2
        return self.pivot() + [self.neutral, 0, -np.sqrt(length2 - self.neutral**2)]

    def install(self, drone):
        a = self.pivot()
        c = self.tip() - a
        body = S.ET.SubElement(
            drone, "body", name="arm_swing", pos=S._numbers((a - G.ZERO) * 0.001)
        )
        S.ET.SubElement(
            body,
            "joint",
            name="arm_swing",
            type="hinge",
            axis="0 1 0",
            pos="0 0 0",
            stiffness=str(self.spring),
            damping=str(self.damping),
            frictionloss=str(self.friction),
            limited="true",
            range="-.46 .045",
        )
        line(body, "arm_link", [0, 0, 0], c, self.width / 2)
        line(body, "bridge", c + [0, -self.pad_y, 1.1], c + [0, self.pad_y, 1.1], 1.0)
        for j, y in enumerate((-self.pad_y, self.pad_y)):
            line(body, f"pad_{j}", c + [-2.5, y, 0], c + [2.5, y, 0], 1.5)
        inertia(body)


def swings():
    s = Swing()
    m = replace(tuned(), dragback=0.004, down=0.015, push=0.034, pre=0.036)
    return {
        "swing": (s, m),
        "short": (replace(s, neutral=29.0, spring=0.006, carry_z=18.8), m),
        "low": (replace(s, neutral=27.0, spring=0.004, pivot_z=61.0, carry_z=17.9), m),
        "free": (replace(s, neutral=26.0, spring=0, carry_z=17.7), m),
    }
