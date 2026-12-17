"""Kinematic graph of a passive gripper (#249, gripper 2).

A mechanism is a graph: joints are nodes and links are edges (a ternary link is a triangle of edges), with the
things the paper's force model needs on top of lengths and ratios: springs with preload, unilateral contacts
(stops, the latch) and the states and transitions the mechanism moves through. ``Embedding`` adds positions, so
the graph can be solved for motion (``solve``), which gives the "simulated motion" the synthesis compares with
the desired one.
"""
from dataclasses import dataclass, field
import math

import numpy as np
from scipy.optimize import least_squares

KINDS = ("ground", "revolute", "prismatic", "compliant", "fixed")


@dataclass(frozen=True)
class Joint:
    name: str
    kind: str                     # one of KINDS; "compliant" is a pseudo-rigid-body torsion spring (silicone tube, flexure)
    slide: tuple = None           # prismatic only: ((x, y) point on the guide, (ux, uy) its direction)

    def __post_init__(self):
        if self.kind not in KINDS:
            raise ValueError(f"unknown joint kind {self.kind!r}")
        if (self.kind == "prismatic") != (self.slide is not None):
            raise ValueError("a prismatic joint needs a guide, and only a prismatic joint has one")


@dataclass(frozen=True)
class Link:
    name: str
    a: str
    b: str
    length_mm: float = None       # None: the distance in the embedding
    mass_g: float = 0.


@dataclass(frozen=True)
class Spring:
    name: str
    kind: str                     # "torsion" at a joint between two links, "linear" between two joints
    ends: tuple                   # torsion: (joint a, vertex, joint b); linear: (joint a, joint b)
    k: float                      # N m/rad or N/m
    free: float                   # rest angle (rad) or rest length (m)
    preload_note: str = ""


@dataclass(frozen=True)
class Contact:
    name: str
    kind: str                     # "stop" | "latch" | "pad" (a unilateral push)
    a: str
    b: str
    note: str = ""


@dataclass(frozen=True)
class Transition:
    name: str
    src: str
    dst: str
    trigger: str                  # "push" | "load" | "unload" | "release"
    threshold_N: float = None     # the force that has to be exceeded (or stayed under)


@dataclass
class Graph:
    name: str
    joints: list
    links: list
    springs: list = field(default_factory=list)
    contacts: list = field(default_factory=list)
    states: list = field(default_factory=list)
    transitions: list = field(default_factory=list)

    def validate(self):
        names = {j.name for j in self.joints}
        if len(names) != len(self.joints):
            raise ValueError("duplicate joint names")
        for l in self.links:
            if l.a not in names or l.b not in names:
                raise ValueError(f"link {l.name} joins an unknown joint")
        for s in self.springs:
            if any(e not in names for e in s.ends):
                raise ValueError(f"spring {s.name} is attached to an unknown joint")
        for c in self.contacts:
            if c.a not in names and c.a not in {l.name for l in self.links}:
                raise ValueError(f"contact {c.name} touches an unknown element")
        for t in self.transitions:
            if t.src not in self.states or t.dst not in self.states:
                raise ValueError(f"transition {t.name} joins an unknown state")
        seen, todo = set(), [self.joints[0].name]
        while todo:
            n = todo.pop()
            if n in seen:
                continue
            seen.add(n); todo += [l.b if l.a == n else l.a for l in self.links if n in (l.a, l.b)]
        if seen != names:
            raise ValueError(f"the graph is not connected: {sorted(names - seen)}")
        return self

    def degrees_of_freedom(self):
        """Planar Grubler count with every joint a one-degree joint: 3 (bodies - 1) - 2 joints, bodies from the loops."""
        n_j = sum(j.kind in ("revolute", "prismatic", "compliant") for j in self.joints)
        bodies = 1 + len(self.links)                       # ground plus one rigid body per link (binary links)
        pins = 2*len(self.links) - sum(j.kind == "ground" for j in self.joints)    # each link has two ends
        return 3*(bodies - 1) - 2*max(pins, n_j) + 0*n_j

    def to_dict(self):
        return {"name": self.name, "joints": [j.__dict__ for j in self.joints], "links": [l.__dict__ for l in self.links],
                "springs": [s.__dict__ for s in self.springs], "contacts": [c.__dict__ for c in self.contacts],
                "states": self.states, "transitions": [t.__dict__ for t in self.transitions]}


@dataclass
class Embedding:
    """Positions (mm) for a graph, so that it can be solved. ``fixed`` joints do not move; ``slides`` keep a joint on a line."""
    graph: Graph
    xy: dict

    def lengths(self):
        return {l.name: (l.length_mm if l.length_mm is not None else float(np.hypot(*(np.array(self.xy[l.a]) - self.xy[l.b]))))
                for l in self.graph.links}

    def solve(self, prescribed, guess=None):
        """Positions of every joint with the given ones held at ``prescribed`` {joint: (x, y)} (mm); a joint with a
        prismatic guide stays on it. Least squares from the previous pose, so a path can be traced in steps."""
        g = self.graph; names = [j.name for j in g.joints]; held = {j.name for j in g.joints if j.kind == "ground"} | set(prescribed)
        free = [n for n in names if n not in held]; start = guess or self.xy; L = self.lengths()
        pos0 = {n: np.array(prescribed.get(n, self.xy[n]), float) for n in held}
        slide = {j.name: j.slide for j in g.joints if j.kind == "prismatic"}

        def at(x):
            p = dict(pos0)
            for i, n in enumerate(free):
                p[n] = x[2*i:2*i + 2]
            return p

        def res(x):
            p = at(x); r = [np.linalg.norm(p[l.a] - p[l.b]) - L[l.name] for l in g.links]
            for n, (pt, u) in slide.items():
                if n in p:
                    u = np.array(u, float)/np.hypot(*u); dv = p[n] - np.array(pt, float); r.append(float(u[0]*dv[1] - u[1]*dv[0]))
            return r
        x0 = np.concatenate([np.array(start[n], float) for n in free]) if free else np.zeros(0)
        x0 = x0 + 1e-3*(1 + np.arange(len(x0)) % 3)                   # off a degenerate start (a rod square to its guide)
        sol = least_squares(res, x0, xtol=1e-12, ftol=1e-12) if free else None
        p = at(sol.x if sol is not None else x0)
        worst = max(abs(v) for v in res(sol.x)) if sol is not None else 0.
        return {n: tuple(map(float, v)) for n, v in p.items()}, worst

    def trace(self, prescribe, values):
        """Solve for a list of input values: ``prescribe(v)`` gives the prescribed {joint: (x, y)} for input v."""
        out, guess = [], dict(self.xy)
        for v in values:
            p, w = self.solve(prescribe(v), guess); out.append((p, w)); guess = p
        return out

    def spring_energy(self, pos):
        """Strain energy (J) of every spring at the given positions (mm)."""
        e = 0.
        for s in self.graph.springs:
            if s.kind == "linear":
                a, b = (np.array(pos[n]) for n in s.ends); e += .5*s.k*(np.linalg.norm(a - b)*1e-3 - s.free)**2
            else:
                a, v, b = (np.array(pos[n]) for n in s.ends); u, w = a - v, b - v
                ang = math.atan2(u[0]*w[1] - u[1]*w[0], u @ w); e += .5*s.k*(ang - s.free)**2
        return e
