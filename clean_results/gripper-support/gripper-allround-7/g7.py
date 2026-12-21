"""G7. Allround keel flats and two pairs of airborne centring skids. CAD in mm."""
from dataclasses import replace
from datetime import datetime, timezone
from functools import cache
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE.parent/'gripper-allround-4b'))
from study4b import C, S, STOCK, KEYED, GridSettings, save
from study4b import solid as keyed_solid, collision as keyed_collision
from brixzle.families import builders

FLOOR = 4.


def directory(stage):
    path = ROOT/'runs'/f'gripper-7-{stage}-{datetime.now(timezone.utc):%Y%m%dT%H%M%S%fZ}'
    path.mkdir(parents=True)
    print(path, flush=True)
    return path


@cache
def solid(p, part):
    half = C.cq.Workplane('XY').box(180, 85, 100).translate((0, 0, FLOOR+50)).val()
    return keyed_solid(KEYED, p, part).intersect(half).clean()


def collision(p, part):
    return [v for q in keyed_collision(KEYED, p, part)
            if (v := S.clip(q, 2, FLOOR, 1)) is not None]


FAMILY = replace(STOCK, name='g7', geometry=replace(STOCK.geometry, solid=solid, collision=collision))


@cache
def body():
    return builders.sim_bodies(FAMILY, S.P, 'A')


# Two 1.2 mm webs sit in transverse laps in the first fork. The shoe falls
# away from the flat dwell in both directions. The wing rises outwards in Y.
WIDTH = 1.6
TIP = 24.6
GRADE = (WIDTH, 2., 2.4, 4.8, 1.6, 3, '15%')
Y = 7.5
DATUM = 104.
ZERO = np.array([C.XC, 0., DATUM])
WEB = 1.2
DEPTH = 4.15
X = C.PEAKS[0]
original_yoke = C.yoke_parts


def forks(width, height):
    from unittest.mock import patch
    with patch.object(C, 'TIP', TIP):
        return [q for i, q in enumerate(original_yoke(width, height)) if i not in (5, 10)]


def skids(rear=False):
    # Convex polygons in XZ. Lap over each side of the transverse beam.
    z = 46.02 + (Y + WEB/2 - 10) / C.SLOPE + DEPTH
    if rear:
        # The end crest runs out of material beyond x=57.85. No long ramp
        # is needed there. A short heel squares the second fork to the brick.
        return [C.box(-1.3,z,7.4,z+2.3), C.box(-1.3,z+1,1.3,75),
                C.box(-2.4,73,-.95,77.8), C.box(.95,73,2.4,77.8),
                C.Polygon([(-1,z+2), (6.7,z+2), (-1,z+6)])]
    a, b = -1., 6.6
    def ramp(u, v, h, k):
        return C.Polygon([(u,h),(v,k),(v,k+2.4),(u,h+2.4)])
    return [ramp(-16, a, z-13.5, z), C.box(a, z, b, z+2.4),
            ramp(b, 22.6, z, z-14.4), C.box(-1.6, z+1.4, 1.6, 75),
            C.box(-2.7, 73, -.95, 77.8), C.box(.95, 73, 2.7, 77.8),
            C.Polygon([(-1.5,z+2), (6.4,z+2), (-1.5,z+6)])]


@cache
def airborne():
    from unittest.mock import patch
    with patch.dict(C.GRADES, {'g7': GRADE}), patch.object(C,'Z',DATUM):
        parts = C.airborne('g7').copy()
    # The toe gussets can leave round-off holes where two slopes coincide.
    outline = C.Polygon(C.unary_union(forks(*GRADE[:2])).exterior)
    slot = GRADE[2]/2+.15
    parts['fork'] = C.extr(outline.difference(C.box(-slot,76.8,slot,80)).simplify(1e-6), WIDTH), 2
    parts['guide'] = (C.extr(C.unary_union(skids()), WEB), 2)
    parts['heel'] = (C.extr(C.unary_union(skids(True)), WEB), 2)
    return parts


@cache
def air_parts():
    a = airborne()
    def upright(name):
        return a[name][0].rotate((0,0,0), (1,0,0), 90)
    return [a['mount'][0], upright('spine'),
            *[a['fork'][0].rotate((0,0,0), (1,1,1), 120).translate((x,0,0)) for x in C.PEAKS],
            *[upright(k).translate((x,y,0)) for k,x in zip(('guide','heel'),C.PEAKS)
              for y in (-Y,Y)]]


if __name__ == '__main__':
    from brixzle.engine.gridscore import grid_search, write_grid
    out = directory('stack')
    settings = GridSettings(placements=('full',), early_stop=False)
    result = grid_search(FAMILY, S.P, settings, workers=8, jams=False)
    write_grid(result, out, 'g7')
    print(result['z_quarters'], result['seconds'])
