"""The 22-allround brick with two 1.6 mm through-Y bores for a fork (gripper 3: funnel, gripper 4: plain) (#249).

The allround body is two thin V-sheared walls (1.2 mm) with a hollow between them, so a 1.6 mm bore with 1.2 mm
walls has nowhere to go. At z = 18.3 mm the zig-zag crosses the brick's own 58 mm pitch twice, symmetric about
the centre of mass, so each bore runs in a 4 mm tube across the hollow, fused to the walls. The tube is cut away
wherever the course above or below (the same brick, H0 = 11 mm up or down) has material, so the brick still
stacks exactly as 22-allround does: its outer faces and joint are unchanged, and it only gains the tubes. The funnel variant adds a printed horn on the front face
(y = -10 mm, the side the drone comes from): a cone from a 12 mm mouth down to the bore.

Nothing in src/ or clean_results/22-allround is changed: the variants subclass ``Allround`` here.
"""
from dataclasses import dataclass, replace
from functools import lru_cache

import cadquery as cq
import numpy as np
from shapely.geometry import Point

from brixzle.families import builders as B
from brixzle.families.fable_allround.family import FAMILY as BASE, Allround
from brixzle.families.interface import Extrusion, Section, bore

PLA_G_MM3 = 1.24e-3

BORE_D = 1.6                       # mm, the user's choice: a drone sticks a fork in
BORE_Z = 18.3                      # mm: the tube's top (z + 2.02) overlaps the upper wall's underside (z = 20.0 at y = 0) by 0.3 mm, which anchors it;
#                                    lower, and the wall's outer face gets nearer than R13's 1.2 mm to the bore
BORE_X = (-25.8, 32.2)             # mm: 58 mm apart, the centre of mass (x = 1.08) between them
R_TUBE = 2.02                      # mm: wall left round a bore is R_TUBE - 0.8 = 1.22 mm (R13 asks 1.2; the extra 0.02 covers the carved circle being a polygon)
HORN_LEN = 6.0                     # mm, along -y from the front face
MOUTH_R = 3.8                      # mm, the funnel's opening at its mouth (a 7.6 mm circle). Stacked bricks' bores are H0 = 11 mm apart, so
#                                    two horns at the same x must not touch: the outer radius MOUTH_R + HORN_WALL stays under 5.5 mm
HORN_WALL = 1.4                    # mm, radial wall of the horn at its mouth
HORN_BASE_R = 2.2                  # mm, the horn's outer radius at the face


def _revolve_y(profile, x, z):
    """A solid of revolution about the line parallel to Y through (x, z); profile points are (radius, y)."""
    s = cq.Workplane("XY").polyline(profile).close().revolve(360.0, (0, 0, 0), (0, 1, 0))
    return s.translate((x, 0.0, z)).val()


def _horn(x, z, half_d):
    """The funnel's printed horn: a frustum from HORN_BASE_R at the face to mouth + wall at its end,
    with the cone cut from its inside. It starts on the face (y = -D/2), as a ring, so nothing sticks out
    sideways of the body; the bore's radius is the cone's at the face."""
    r0, r1 = BORE_D / 2, MOUTH_R
    y0, y1 = -half_d, -half_d - HORN_LEN
    pts = [(r0, y0), (HORN_BASE_R, y0), (r1 + HORN_WALL, y1), (r1, y1)]
    return _revolve_y(pts, x, z)


class ForkAllround(Allround):
    """22-allround plus tubes and two 1.6 mm bores; ``funnel`` adds the horns."""

    name = "fable_allround_fork"
    version = "0.1.0"
    description = "22-allround with two 1.6 mm through-Y bores in tubes, for a fork gripper (#249)."
    funnel = False

    def _plain_section(self, p, part):
        return BASE.geometry.section(p, part)

    def tubes(self, p, part):
        """The tubes' circles (XZ) in the y = 0 section: what the rules see as solid round each bore."""
        return [Point(x, BORE_Z).buffer(R_TUBE, 64) for x in BORE_X]

    def pickup(self, p, part):
        return tuple(bore(x, BORE_Z, BORE_D) for x in BORE_X)

    def added(self, p, part):
        """The tubes (and horns): one solid per bore, trimmed where the course above or below has material, slivers dropped."""
        key = (p, part)
        cache = self.__dict__.setdefault("_added_cache", {})
        if key not in cache:
            plain = Allround.brick_solid(self, p, part)
            away = [plain.translate(cq.Vector(0, 0, d)) for d in (p.H0, -p.H0)]      # the courses above and below, seated
            out = []
            for x in BORE_X:
                add = cq.Solid.makeCylinder(R_TUBE, p.D, cq.Vector(x, -p.D / 2, BORE_Z), cq.Vector(0, 1, 0))
                if self.funnel:
                    add = add.fuse(_horn(x, BORE_Z, p.D / 2))
                for other in away:
                    add = add.cut(other)
                # a horn that the course below clips can split: keep the piece that holds the tube, drop slivers cut loose
                out.append(sorted(add.Solids(), key=lambda q: -q.Volume())[0])
            cache[key] = out
        return cache[key]

    def brick_solid(self, p, part):
        shape = super().brick_solid(p, part)
        for add in self.added(p, part):
            shape = shape.fuse(add)
        shape = shape.clean()
        if len(shape.Solids()) != 1:
            raise ValueError(f"the fork brick would be {len(shape.Solids())} separate solids")
        return shape

    def family(self):
        fam = super().family()
        plain = fam.geometry.section

        def section(p, part):
            s = plain(p, part)
            bosses = self.tubes(p, part)
            holes = []
            for h in s.holes:
                for b in bosses:
                    h = h.difference(b)
                holes += [q for q in getattr(h, "geoms", [h]) if q.area > 1.0]
            return Section(outer=s.outer, holes=tuple(holes), guide_faces=s.guide_faces)

        plain_collision = fam.geometry.collision

        def collision(p, part):
            """The brick's own convex pieces plus a decomposition of the tubes and horns (hulls: they cover the solid)."""
            pieces = [np.asarray(v, dtype=float) for v in plain_collision(p, part)]
            for add in self.added(p, part):
                pieces += B.decompose(B._mesh(add))
            return pieces

        return replace(fam, geometry=replace(fam.geometry, section=section, collision=collision))


class FunnelAllround(ForkAllround):
    name = "fable_allround_fork_funnel"
    funnel = True


@dataclass(frozen=True)
class Brick:
    variant: str
    family: object
    bores: tuple
    mesh: object                 # trimesh, bored, in the brick frame (mm)
    n_solids: int
    mass_g: float
    com_mm: tuple


@lru_cache(maxsize=None)
def build(variant):
    """The bored brick of variant 'funnel' (gripper 3) or 'plain' (gripper 4)."""
    cls = {"funnel": FunnelAllround, "plain": ForkAllround}[variant]
    fam = cls.instance().family()
    p, part = fam.defaults, fam.parts[0]
    shape = B.solid(fam, p, part)
    mesh = B._mesh(shape)
    return Brick(variant, fam, fam.pickup(p, part), mesh, len(shape.Solids()),
                 float(mesh.volume) * PLA_G_MM3, tuple(float(v) for v in mesh.center_mass))
