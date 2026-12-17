# From clean_results/gripper-allround/station.py (gripper 1, this branch): nest() and _hull(), the brick's seat on the family's base.
# Changed: no funnel ribs or see-saws (the drone does not land here, it flies in); two conical gates take the tines in. Gripper 1's files are imported, read only.
"""The docking station for the fork (#249): a board with the brick's seat and two conical gates that guide the tines in. Brick frame, mm.

The drone flies in from -y at the height of the bores (z = 18). Each gate is a conical shell on a bore's axis, just behind the horn: its mouth faces
the drone and is wide, its neck is 6 mm across. The tines slide down the cone into the neck, which puts them on the horn's axis within a couple of
mm, and the horn (gripper 3) or the bore (gripper 4) takes it from there. The stages' front faces stop on the gate's mouth: that is the insertion stop.
The brick lifts straight up out of the seat: the station has nothing above the seat or beside the wings. No motors, springs or magnets.
"""
import math
from pathlib import Path
import sys

import cadquery as cq
import numpy as np
from shapely.geometry import box

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[0] / "gripper-allround"))
import design as D  # noqa: E402
import station as S1  # noqa: E402

import g3_brick as GB  # noqa: E402

GATE_Y0, GATE_Y1 = -28.0, -16.6        # the gate's mouth face and its neck's front face (the horn's tip is at -16; the stage's front face at -31)
GATE_MOUTH_R = 22.0                    # mm, the mouth's inner radius: the gate catches a tine this far off the axis
GATE_NECK_R = 3.0                      # mm, the neck's bore radius
GATE_WALL = 2.0                        # mm, radial wall of the cone shell
BOARD_T = 3.0
BOARD_X = (-62.0, 66.0)
BOARD_Y = (-33.0, 14.0)


def _hull_solid(q):
    return S1._hull(q)


def nest_solid():
    n, z0 = S1.nest(S1.StationParams())
    body = cq.Workplane(obj=_hull_solid(n[0]))
    for q in n[1:]:
        body = body.union(cq.Workplane(obj=_hull_solid(q)))
    return body.val(), z0


def gate_solid(x_b, z0):
    """One gate on the bore axis at brick x = x_b, z = BORE_Z: a conical shell round the neck, and a web from the board up to the neck (2.5 mm
    thick along y, at the neck's front), with the cone and the neck bore cut through both. Revolved about the axis parallel to Y."""
    z = GB.BORE_Z
    ro0, ro1 = GATE_MOUTH_R + GATE_WALL, GATE_NECK_R + GATE_WALL
    shell = GB._revolve_y([(0.0, GATE_Y1), (ro1, GATE_Y1), (ro0, GATE_Y0), (0.0, GATE_Y0)], x_b, z)
    web = cq.Workplane("XY").box(2 * ro0, 2.5, z + ro1 - z0, centered=False).translate((x_b - ro0, GATE_Y1 - 2.5, z0)).val()
    cavity = GB._revolve_y([(0.0, GATE_Y0 - 1.0), (GATE_MOUTH_R + (GATE_MOUTH_R - GATE_NECK_R) / (GATE_Y1 - GATE_Y0), GATE_Y0 - 1.0),
                            (GATE_NECK_R, GATE_Y1), (GATE_NECK_R, GATE_Y1 + 1.0), (0.0, GATE_Y1 + 1.0)], x_b, z)
    return shell.fuse(web).cut(cavity).clean()


def station_solid():
    """The whole station as one solid: board, the nest, the two gates (each cut off at the board's top, so none hangs below it)."""
    nest, z0 = nest_solid()
    x0, x1 = BOARD_X
    y0, y1 = BOARD_Y
    board = cq.Workplane("XY").box(x1 - x0, y1 - y0, BOARD_T, centered=False).translate((x0, y0, z0 - BOARD_T)).val()
    s = board.fuse(nest)
    keep = cq.Workplane("XY").box(300, 300, 300, centered=False).translate((-150, -150, z0 - 0.01)).val()
    for x in GB.BORE_X:
        s = s.fuse(gate_solid(x, z0).intersect(keep))
    return s.clean(), z0


def gates_and_board():
    """Board plus the two gates, without the nest: what the tines meet. (The nest's convex pieces are hulls of the base's V walls, so they
    overshoot across the brick's hollow and are not a fair obstacle for a tine that goes through the brick.)"""
    nest, z0 = nest_solid()
    x0, x1 = BOARD_X
    y0, y1 = BOARD_Y
    board = cq.Workplane("XY").box(x1 - x0, y1 - y0, BOARD_T, centered=False).translate((x0, y0, z0 - BOARD_T)).val()
    keep = cq.Workplane("XY").box(300, 300, 300, centered=False).translate((-150, -150, z0 - 0.01)).val()
    s = board
    for x in GB.BORE_X:
        s = s.fuse(gate_solid(x, z0).intersect(keep))
    return s.clean(), z0


def build():
    s, z0 = station_solid()
    return s, z0, D.to_mesh(s)
