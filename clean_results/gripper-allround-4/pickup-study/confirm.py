"""Holdout with CAD-based spokes. Same within-trial pose errors across station variants."""
from dataclasses import replace
import math
from pickup import Motion, samples, batch
from study import REVISED, LIGHT, perturb


def holdout():
    flat = Motion(local=True)
    for i,p in enumerate(samples(895104,100)):
        u = dict(p, reference=True)
        # Sample edge directions separately and distribute all other inputs as in the disc.
        for name,opt,q in [
                ('flat',flat,u), ('zero_x',flat,dict(u,x=0.)), ('zero_y',flat,dict(u,y=0.)),
                ('zero_xy',flat,dict(u,x=0.,y=0.)), ('light',LIGHT,u),
                ('ramp',REVISED,u), ('flat_varied',perturb(flat,71621+i),u),
                ('ramp_varied',perturb(REVISED,71621+i),u),
                ('soft',REVISED,dict(u,tracking=.4)), ('stiff',REVISED,dict(u,tracking=2.)),
                ('shift24',replace(REVISED,slope=.24),dict(u,adjustment=1.))]:
            yield name,i,q,opt,.002
    for i,p in enumerate(samples(724690,100)):
        theta=math.atan2(p['y'],p['x'])
        q=dict(p, reference=True, x=16*math.cos(theta), y=16*math.sin(theta))
        for name,opt in [('edge_flat',flat), ('edge_ramp',REVISED), ('edge_varied',perturb(REVISED,46720+i))]:
            yield name,i,q,opt,.002


if __name__ == '__main__':
    batch(holdout(),'confirm',workers=7)
