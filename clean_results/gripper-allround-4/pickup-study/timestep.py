"""Numerical robustness of soft XY on the ramp against the confirm disc."""
from pickup import samples, batch
from study import REVISED


if __name__=='__main__':
    batch((('half_step',i,dict(p,reference=True,tracking=.4),REVISED,.001)
           for i,p in enumerate(samples(895104,100))),'timestep',workers=4)
