"""The placements the error-radius goal drops a brick on (#206), and the free drop's settings.

``PLACEMENTS`` maps each placement to its drop-rig course in ``engine/sim/trials.py``; ``QUARTERS``
are the four the score Z averages (#222): stacking and overhangs 1, 2 and 3. The grid score
(``engine/gridscore.py``), the screen (``engine/quick_check.py``) and the MVP gate use them.

The r90 radius search (#206, replaced by the grid score in #208) and the noisy builds (#210, off
since #222) were removed in #235. All results are simulated, uncalibrated contact.
"""
LABEL = "simulated, uncalibrated contact"
PLACEMENTS = {"full": 1, "plus_bare": "plus_bare", "minus_bare": "minus_bare", "corbel_reach": "plus_anchored",
              "corbel_back": "back_cantilever", "corbel_reach2": "plus_cantilever",  # the last two: #210
              "corbel_reach3": "plus_cantilever3"}                                    # overhang 3 (#222)
# The four placements the score Z averages (#222): stacking and overhangs 1, 2 and 3 (each the reaching
# brick of a back-first corbel's course 1, 2 and 3, everything below it ideally placed).
QUARTERS = ("full", "corbel_reach", "corbel_reach2", "corbel_reach3")


# The drop zone (#239, maintainer 2026-11-30): the drone aims at the centre and drops; the release may
# be off by up to 40 mm in x, y and height above the seat, tilted up to 5 deg and yawed up to 5 deg. The
# tilt and yaw bounds are guesses, about 3x the measured hover worst (0.35 deg tilt, 1.7 deg yaw,
# data/hover-exp3-r2.json), for the kick of a release.
CLEAR_MIN_MM = 5.0     # the lowest release, above the height where nothing overlaps (ErrorModel.clearance[0])
HEIGHT_MAX_MM = 40.0   # the highest release
TILT_MAX_DEG = 5.0     # pitch and roll together
YAW_MAX_DEG = 5.0
RELEASES = ("nominal", "corner")


def release(name):
    """A grid map's release, as a pose without x and y: z (mm above ``CLEAR_MIN_MM``), t (pitch),
    roll and yaw. ``nominal``: 11.2 mm above the seat (the top of the hover wobble, #218), level.
    ``corner``: the drop zone's worst corner, a key point (#239): the highest release, pitched by the
    full tilt so the reaching end drops (the corbel placements reach toward +x, and a positive pitch
    turns +x down, DR14's outward pitch), and the full yaw."""
    if name == "nominal":
        from brixzle.engine import boxes as BX
        z = 2 * BX.default_boxes()["placement"]["mean"].half_widths["z_mm"]
        return {"z": z, "t": 0.0, "roll": 0.0, "yaw": 0.0}
    if name == "corner":
        return {"z": HEIGHT_MAX_MM - CLEAR_MIN_MM, "t": TILT_MAX_DEG, "roll": 0.0, "yaw": YAW_MAX_DEG}
    raise ValueError(f"release must be one of {RELEASES}, got {name!r}")


def _ideal_cfg():
    """The trial config with no sampled error, a free drop (#218; the held release is gone, #239): the
    caller places the release itself."""
    from brixzle.engine.sim import trials as T
    return T.TrialConfig(error=T.ErrorModel(ideal=True, aim_bias=0.0))
