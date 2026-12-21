"""G4B wing features, dimensions in the allround CAD frame (mm)."""
from dataclasses import dataclass, replace
from datetime import datetime, timezone
from functools import cache, partial
from pathlib import Path
import json
import math
import sys

import cadquery as cq
import numpy as np
from brixzle.families.fable_allround.family import FAMILY as STOCK
from brixzle.engine.gridscore import GridSettings

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
G4 = HERE.parent / 'gripper-allround-4'
sys.path[:0] = [str(G4), str(G4/'pickup-study')]
import g4_sim as S

C = S.C
PLACES = GridSettings().placements


def directory(stage):
    path = ROOT/'runs'/f'gripper-4b-{stage}-{datetime.now(timezone.utc):%Y%m%dT%H%M%S%fZ}'
    path.mkdir()
    print(path, flush=True)
    return path


def save(path, data):
    path.write_text(json.dumps(data, indent=1, allow_nan=False) + '\n')


def decision(baseline, candidate):
    """Allround stacks. 'full' already averages the two releases."""
    return _classify([(baseline['z_quarters']['full'], candidate['z_quarters']['full'])])


def four_placement_decision(baseline, candidate):
    """Keep the original per-placement and overall veto as a diagnostic."""
    def scores(row):
        return [row['z'], *(row['z_quarters'][k] for k in PLACES)]
    return _classify(list(zip(scores(baseline), scores(candidate))))


def _classify(pairs):
    for values in pairs:
        if any(not math.isfinite(x) or abs(x) > 1 for x in values):
            raise ValueError('invalid Z')
    for limit, status in [(0, 'preferred'), (.02, 'acceptable'), (.05, 'benefit required')]:
        if all(b + 1e-12 >= a - max(a, 0)*limit for a, b in pairs):
            return status
    return 'reject'


@dataclass(frozen=True)
class Slot:
    inner: float
    rear: float
    ledge: float
    flare: float

    def __post_init__(self):
        if not (18 <= self.inner <= 25 and 1.5 <= self.ledge < self.rear <= 14
                and 0 <= self.flare <= self.ledge-1.5):
            raise ValueError('slot outside wing or insufficient bearing')

    def offsets(self, y):
        extra = self.flare*(y-self.inner)/(28-self.inner)
        return -self.rear-extra, -self.ledge+extra


KEYED = Slot(22.6, 10, 2.8, 0)
FUNNEL = Slot(21.6, 10.2, 2.6, .6)


def solid(spec, p, part):
    cutters = []
    for x in C.PEAKS:
        for sign in (-1, 1):
            a, b = spec.offsets(spec.inner)
            c, d = spec.offsets(29)
            pts = [(x+a, sign*spec.inner), (x+b, sign*spec.inner), (x+d, sign*29), (x+c, sign*29)]
            cutters.append(cq.Workplane('XY', origin=(0,0,27)).polyline(pts).close().extrude(50).val())
    return STOCK.geometry.solid(p, part).cut(*cutters).clean()


def collision(spec, p, part):
    # The outside wing is a convex strip on each side. Split at the slot root,
    # then shear X to make each sloping side a constant-X clipping plane.
    pieces = list(STOCK.geometry.collision(p, part))
    for x in C.PEAKS:
        out = []
        for q in pieces:
            if (max(abs(q[:,1])) <= spec.inner or q[:,0].min() >= x-spec.ledge+spec.flare
                    or q[:,0].max() <= x-spec.rear-spec.flare):
                out.append(q)
                continue
            side = np.sign(q[:,1].mean())
            inside = S.clip(q, 1, side*spec.inner, -side)
            if inside is not None:
                out.append(inside)
            wing = S.clip(q, 1, side*spec.inner, side)
            if wing is None:
                continue
            if wing[:,2].min() < 27:
                raise ValueError('cut would reach below modeled wing')
            for sign, edge in zip((-1,1), spec.offsets(spec.inner)):
                slope = sign*spec.flare/(28-spec.inner)
                v = wing.copy()
                v[:,0] -= slope*(side*v[:,1]-spec.inner)
                v = S.clip(v, 0, x+edge, sign)
                if v is not None:
                    v[:,0] += slope*(side*v[:,1]-spec.inner)
                    out.append(v)
        pieces = out
    return pieces


@cache
def geometry(spec):
    if spec is None:
        return STOCK
    return replace(STOCK, name='g4' if spec == KEYED else 'g4b',
                   geometry=replace(STOCK.geometry, solid=partial(solid, spec),
                                    collision=partial(collision, spec)))


if __name__ == '__main__':
    from brixzle.engine.gridscore import grid_search, write_grid
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('names', nargs='+', choices=('stock','g4','g4b'))
    parser.add_argument('--stack-only',action='store_true')
    parser.add_argument('--workers',type=int,default=10)
    args = parser.parse_args()
    settings = GridSettings(placements=('full',) if args.stack_only else PLACES,early_stop=False)
    for name in args.names:
        family = geometry({'g4': KEYED, 'g4b': FUNNEL, 'stock': None}[name])
        out = directory(name+'-stack' if args.stack_only else name)
        res = grid_search(family, family.defaults, settings, workers=args.workers, jams=False)
        write_grid(res, out, name)
        print(name, res['z'], res['z_quarters'], res['seconds'], flush=True)
