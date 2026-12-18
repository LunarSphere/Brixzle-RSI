"""Clip the supplied guard triangles against each saddle. All coordinates in mm."""
from functools import cache
from datetime import datetime, timezone
import json
import numpy as np
import trimesh

from pickup import HERE, S
from benchmark.geometry import RUNS, solid
from study import REVISED

C = S.C


@cache
def guards(sign):
    full = trimesh.load(C.D.REF/'cf21B_guards.stl')
    return full.slice_plane([0, sign*65, 0], [0, sign, 0]).slice_plane([0, sign*70.3, 0], [0, -sign, 0])


@cache
def seats(dx, slope):
    """Carrier dz for first contact on each ledge, at zero rotation and dy."""
    contacts = []
    for name, sign, base, mid, width in C.guides():
        if name != 'saddle':
            continue
        x = mid - C.XC - dx
        clipped = guards(sign).slice_plane([x-width/2, 0, 0], [1, 0, 0])
        v = clipped.slice_plane([x+width/2, 0, 0], [-1, 0, 0]).vertices
        if not len(v):
            raise ValueError('no support under strut')
        contacts.append(float(4.7-C.SLACK - np.min(v[:,2] + slope*(v[:,0]-x))))
    return contacts


def check(slope):
    brick = solid(trimesh.load(HERE.parent/'brick/keyway-brick-x1.stl'))
    parts = [solid(C.D.to_mesh(shape)) for shape in C.air_parts()]
    rows = []

    def pose(stage, dx, dz):
        volumes = [max(0., (part.translate([dx, 0., dz]) ^ brick).volume()) for part in parts]
        rows.append(dict(stage=stage, dx=float(dx), dz=float(dz), interference_mm3=volumes))

    for dz in np.linspace(21., max(seats(-C.SHIFT, slope)), 26):
        pose('enter', -C.SHIFT, dz)
    for dx in np.linspace(-6.9, .5, 38):
        heights = seats(dx, slope)
        pose('slide', dx, max(heights))
        rows[-1]['contact_heights_mm'] = heights
    for dz in np.linspace(max(seats(0., slope)), 0., 21):
        pose('takeup', 0., dz)
    return rows


if __name__ == '__main__':
    folder = RUNS/f'g4-pick-cad-{datetime.now(timezone.utc):%Y%m%dT%H%M%S%fZ}'
    folder.mkdir()
    print(folder)
    for slope in (0., REVISED.slope):
        print(slope, seats(-6.4, slope), seats(0., slope), flush=True)
        data = check(slope)
        print(max(data, key=lambda r:sum(r['interference_mm3'])))
        (folder/f'clearance-{slope}.json').write_text(json.dumps(data, allow_nan=False, indent=1))
