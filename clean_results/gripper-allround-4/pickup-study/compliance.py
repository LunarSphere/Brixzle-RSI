"""Independent test of finite lateral position hold, including the exact 16 mm circle."""
import math
from pickup import samples, batch, Motion
from study import REVISED, perturb


def pairs():
    for circle,seed in [('disc',332991),('rim',382177)]:
        for i,p in enumerate(samples(seed,100)):
            if circle=='rim':
                a=math.atan2(p['y'],p['x'])
                p.update(x=16*math.cos(a),y=16*math.sin(a))
            noisy=perturb(REVISED,seed+811+i)
            for label,gain,opt in [('flat',.4,Motion(local=True)),('ramp',.4,REVISED),
                                   ('varied',.4,noisy),('unbiased',0.,noisy)]:
                yield f'{circle}_{label}',i,dict(p,reference=True,tracking=gain),opt,.002


if __name__=='__main__':
    batch(pairs(),'compliance',workers=3)
