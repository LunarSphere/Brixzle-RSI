"""Local reach, material and optical checks. Dimensions in CAD millimetres."""

import json
import time

import numpy as np
import trimesh

from design7b import HERE, G, C, SADDLE, FLANK, DESIGN, assembled, directory, save
from sight7b import FORK, SURVEY, WING


def screen():
    start = time.monotonic()

    def distance(key, points):
        mesh = trimesh.load(HERE / key)
        return float(max(trimesh.proximity.closest_point_naive(mesh, points)[1]))

    brick = "brick/flat-key-x1.stl"
    mark_error = dict(
        side=distance(brick, WING),
        top=distance(brick, SURVEY),
        stem=distance("gripper/fork-x2.stl", np.column_stack((FORK[:, 1:], np.zeros(2)))),
    )
    # Only compare like-for-like mass of the added solid vanes. The swept
    # volume and yoke overlap are accounted for by the CAD union.
    volume = lambda d: sum(q.Volume() for q in assembled(d))
    allowance = 5 - json.loads((HERE / "audit.json").read_text())["assembled_g"]
    toe_z = C.tip_z(G.TIP, G.WIDTH) - 2
    return dict(
        label="predicted, quasi-static 2D",
        offset_mm=40.0,
        pitch_mm=C.PEAKS[1] - C.PEAKS[0],
        wing_half_width_mm=28.0,
        opposite_guide_gap_mm=40 - G.Y - G.WEB / 2 - 28,
        required_toe_travel_mm=40 + 28 - G.TIP,
        short_arm_swing_mm=75 - toe_z,
        outer_funnel_delta_g=(volume(FLANK) - volume(SADDLE)) * 0.00126,
        printed_density_g_mm3=0.00126,
        allowance_g=allowance,
        keyed_widths_mm=[s.offsets(28)[1] - s.offsets(28)[0] for s in DESIGN.slots],
        surface_error_mm=mark_error,
        seconds=time.monotonic() - start,
    )


if __name__ == "__main__":
    out = directory("screen")
    report = screen()
    save(out / "screen.json", report)
    print(report)
