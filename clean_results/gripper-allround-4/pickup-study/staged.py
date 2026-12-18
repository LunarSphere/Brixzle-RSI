"""Final paired holdout. The yaw target remains biased throughout contact and lift."""
import math
from pickup import samples, batch
from study import REVISED, perturb


def cases():
    for prefix,seed in [('disc',519920), ('rim',250109)]:
        for i,p in enumerate(samples(seed,100)):
            if prefix=='rim':
                a=math.atan2(p['y'],p['x'])
                p.update(x=16*math.cos(a),y=16*math.sin(a))
            soft=dict(p,reference=True,tracking=.4,heading_deg=p['yaw'])
            staged=dict(soft,slide_gain=0.)
            noisy=perturb(REVISED,seed+331+i)
            for label,q,opt in [('soft',soft,noisy),('free',dict(soft,tracking=0.),noisy),
                                ('staged',staged,noisy),('nominal',staged,REVISED)]:
                yield f'{prefix}_{label}',i,q,opt,.002


if __name__=='__main__':
    batch(cases(),'staged',workers=8)
