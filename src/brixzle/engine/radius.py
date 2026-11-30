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


def _ideal_cfg(held=True):
    """The trial config with no sampled error: the caller places the release itself."""
    from brixzle.engine.sim import trials as T
    return T.TrialConfig(error=T.ErrorModel(ideal=True), held=held)
