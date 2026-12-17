# From clean_results/gripper-allround/design.py @ c6a0d10 (gripper 1, this branch): plate_solid() and the plate part of min_wall().
# Changed: no screw holes (the user's rubber-band mount, memory note mount-rubber-bands): two flat pads press on the Crazyflie's underside at
# the places gripper 1's screws went, and two end slots take rubber bands. No printed hole under 3 mm. Gripper 1's own design.py is imported, read only.
"""Gripper 2's mount plate: a flat plate held against the Crazyflie's underside by rubber bands (#249).

Frames as in gripper 1's design.py (drone frame, mm, z up from the motor plane). The frame mesh's underside is at z = -1.25. The plate lies at
z = -5 to -3; two round pads (3.2 mm radius, flat) rise to z = -1.3 at (0, +-15), where gripper 1's screws went, and touch the board there. The
spine's tenon goes through the middle slot as in gripper 1. Rubber bands go through the two end slots and round the drone: the closing
push goes through the pads, not through the bands.
"""
import math
import sys
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"gripper-allround"))
import design as D  # noqa: E402

LEN, WID, T = 50.0, 16.0, 2.0          # plate size (x across the drone, y along the brick's... the drone's y), thickness
Z_MID = -4.0                           # plate centre, as in gripper 1
PAD_R, PAD_TOP = 3.2, -1.3             # pads press the board (underside at -1.25)
SLOT_W, SLOT_L, SLOT_Y = 3.4, 5.0, 21.5   # a band slot: width across x, length along y, centre
BAND_G = 0.15                          # one rubber band, 2 mm wide office band, a guess to be weighed


def plate_solid():
    s = cq.Workplane("XY").box(WID, LEN, T).translate((0, 0, Z_MID))
    s = s.union(cq.Workplane("XY", origin=(0, 0, Z_MID + T/2 - .01)).pushPoints([(0, D.HOLES_Y), (0, -D.HOLES_Y)]).circle(PAD_R).extrude(PAD_TOP - (Z_MID + T/2) + .01))
    s = s.cut(cq.Workplane("XY", origin=(0, 0, -7)).pushPoints([(0, SLOT_Y), (0, -SLOT_Y)]).rect(SLOT_W, SLOT_L).extrude(8))
    return s.cut(cq.Workplane("XY").box(8.1, 4.1, 5).translate((0, 0, Z_MID))).val()


def checks():
    """Numbers for the report and the tests: mass, thinnest wall, smallest hole, pad contact, clearance to the Crazyflie meshes."""
    s = plate_solid(); m = D.to_mesh(s); v = s.Volume()
    walls = {"slot to end": LEN/2 - (SLOT_Y + SLOT_L/2), "slot to pad": (SLOT_Y - SLOT_L/2) - (D.HOLES_Y + PAD_R), "slot to side": WID/2 - SLOT_W/2, "tenon slot to side": WID/2 - 8.1/2}
    pts = trimesh.sample.sample_surface(m, 20000, seed=0)[0]
    below = pts[pts[:, 2] < -2.9]                                       # the plate body, not the pads (they touch the board on purpose)
    frame = trimesh.load(D.REF/"cf21B_frame.stl"); frame.apply_scale(1000 if frame.extents.max() < 1 else 1)
    near = float(cKDTree(np.vstack([frame.vertices, trimesh.sample.sample_surface(frame, 40000, seed=0)[0]])).query(below)[0].min())
    return {"volume_mm3": float(v), "mass_g": float(v*D.PLA), "bands_g": 2*BAND_G, "walls_mm": {k: round(x, 2) for k, x in walls.items()}, "thinnest_wall_mm": round(min(walls.values()), 2),
            "smallest_hole_mm": min(SLOT_W, SLOT_L, 8.1, 4.1), "pad_top_z": PAD_TOP, "board_underside_z": float(frame.bounds[0][2]),
            "plate_to_frame_mm": round(near, 2), "bounds_mm": m.bounds.round(2).tolist()}


if __name__ == "__main__":
    import json
    print(json.dumps(checks(), indent=1))
