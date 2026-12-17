"""Planar configuration space of one arm against the brick's section at its peak (#249).

Predicted, quasi-static 2D, rigid, no friction. Frames, mm: brick frame, y across, z up. The +y arm hangs on a pin at (0, zp - s):
s is how far the gripper is below its carrying height, theta the arm angle (0 closed, 30 open).
"""
from functools import lru_cache
import sys
from pathlib import Path

import numpy as np
from shapely import affinity
from shapely.geometry import LineString, Polygon
from shapely.ops import polygonize, unary_union

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"gripper-allround"))
import design as D  # noqa: E402

P = D.Params()


@lru_cache(maxsize=None)
def brick_section(x=-8.0):
    """The brick's cross-section at x (shapely, y >= -2): what an arm on the +y side can run into."""
    sec = D.brick_body().mesh.section(plane_origin=[x, 0, 0], plane_normal=[1, 0, 0])
    lines = [LineString(sec.vertices[e.points][:, 1:]) for e in sec.entities]
    polys = list(polygonize(unary_union(lines)))
    return unary_union(polys).buffer(0)


def arm_shape(pieces=None, theta=0., s=0.):
    pcs = pieces if pieces is not None else D.arm_pieces(P)
    return affinity.translate(affinity.rotate(unary_union(pcs), theta, origin=(0, 0)), 0, P.zp - s)


def free(shape_pieces, theta, s, tol=.05):
    return arm_shape(shape_pieces, theta, s).intersection(brick_section()).area < tol


def free_map(pieces=None, ss=np.arange(-10, 26.1, 1.), ths=np.arange(0, 30.1, 2.5)):
    return ss, ths, np.array([[free(pieces, t, s) for t in ths] for s in ss])


if __name__ == "__main__":
    ss, ths, m = free_map()
    print("rows: s (mm); columns: theta 0..30 step 2.5; # = free, . = collides")
    print("      " + "".join(f"{t:>3.0f}" for t in ths))
    for s, row in zip(ss, m):
        print(f"{s:5.0f} " + "".join("  #" if v else "  ." for v in row))
