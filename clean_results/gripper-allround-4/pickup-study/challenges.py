"""Fresh edge inputs, actuator tolerance, servo feedback, numerical refinement."""
from pickup import samples, radial, batch, Motion
from study import REVISED,perturb
from benchmark.cases import RADII
import math
import sys


def edge():
    for i,p in enumerate(samples(756193,100)):
        az=math.atan2(p['y'],p['x'])
        p.update(x=16*math.cos(az),y=16*math.sin(az))
        for k,opt in [('original',Motion(local=True)),('ramp',REVISED),('noise',perturb(REVISED,i+5104))]:
            yield k,i,p,opt,.002
    for r in RADII:
        for i,p in enumerate(radial(r,16 if r else 1)):
            yield f'r{r}',i,p,REVISED,.002


def feedback():
    for i,p in enumerate(samples(621356,40)):
        for gain in [0.,.4,2.]:
            yield f'gain{gain}',i,dict(p,tracking=gain),REVISED,.002
        yield 'refined',i,p,REVISED,.001


if __name__=='__main__':
    if '--gain' in sys.argv:
        batch(feedback(),'feedback',workers=3)
    else:
        batch(edge(),'edge',workers=5)
