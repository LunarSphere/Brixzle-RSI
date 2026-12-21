"""Sensitivity to contact patch geometry. Replace all eight inclined guard spokes."""
from functools import cache
from unittest.mock import patch
from dataclasses import replace
import math
import sys

import numpy as np
import trimesh

from pickup import S, Motion, samples, batch, ramp_parts
from study import REVISED, LIGHT, perturb


@cache
def shell():
    """Three convex strips on each radial guard spoke, including the strut/ring junction."""
    mesh = trimesh.load(S.C.D.REF/'cf21B_guards.stl')
    pieces = []
    for axis in (0, 1):
        for az in [-1, 1]:
            radial = az*np.eye(3)[axis]
            for other in [-1, 1]:
                along = other*np.eye(3)[1-axis]
                strip = mesh.slice_plane(29*along, along).slice_plane(42*along, -along)
                for lo, hi in ((56,62), (62,65.7), (65.7,69.9)):
                    zone = strip.slice_plane(lo*radial,radial).slice_plane(hi*radial,-radial)
                    pieces.append(zone.convex_hull.vertices.copy())
    return pieces


carrier = S.carrier


def reference_carrier(asset,world):
    with patch.object(S.S,'STRUT',()):
        carrier(asset,world)
    body = world.find("./body[@name='drone']")
    for i,vertices in enumerate(shell()):
        name=f'spoke_{i}'
        S._mesh(asset,name,vertices)
        S.ET.SubElement(body,'geom',type='mesh',mesh=name,name=name)


def rail_parts(slope,adjustment):
    parts = ramp_parts(slope)
    n = len(parts)
    for name,sign,base,mid,width in reversed(list(S.C.guides())):
        if name == 'saddle':
            parts[n-1][:,2] += adjustment*slope*(-3. if mid<0 else 1.75)
        n -= len(S.C.rib_shapes(name))
    return parts


def pilot():
    for i,p in enumerate(samples(192366,30)):
        for k,opt,a in [('flat',Motion(local=True),0),('light',LIGHT,0),('ramp',REVISED,0),
                        ('shift',REVISED,1),('s24',replace(REVISED,slope=.24),1),
                        ('free',replace(REVISED,slide=0.),1)]:
            yield k,i,dict(p,reference=True,adjustment=a),opt,.002


if __name__ == '__main__':
    batch(pilot(),'struts',workers=5)
