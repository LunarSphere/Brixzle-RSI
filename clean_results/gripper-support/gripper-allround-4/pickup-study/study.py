"""Paired pickup controls. The preset trials also serve as control-selection data."""
from dataclasses import replace
import random
import sys
from pickup import samples, replay, batch, Motion, radial

VALIDATION=481972
NOISE=194821


def pilot():
    tests={'local':{},'aim6':{'offset':-6},'aim11':{'offset':-11},'early':{'free_s':.12},
           'early8':{'free_s':.12,'bias':.008},'bias12':{'free_s':.15,'bias':.012},
           'aim6early':{'offset':-6,'free_s':.18,'bias':.007},
           'aim6slow':{'offset':-6,'land':.08,'free_s':.24,'bias':.006},
           'pulse':{'offset':-6,'free_s':.22,'bias':.008,'slide_s':.72,'slide':.017,'pre':.012}}
    for i,(p,_) in enumerate(replay()):
        for k,changes in tests.items():
            yield k,i,p,Motion(local=True,**changes),.002


REVISED=Motion(offset=-9,local=True,slope=.32,slide_s=.85,slide=.017,pre=.035)
LIGHT=Motion(offset=-9,local=True,slide_s=.96,slide=.014,pre=.012)


def perturb(opt,seed):
    rng=random.Random(seed)
    def vary(x):
        return rng.uniform(-x,x)
    return replace(opt,land=opt.land+vary(.020),bias=opt.bias+vary(.003),
                   slide=opt.slide+vary(.004),pre=opt.pre+vary(.015),
                   c=opt.c+vary(.15),free_s=opt.free_s+vary(.12),
                   approach_s=opt.approach_s+vary(.20),slide_s=opt.slide_s+vary(.15))


def evaluation(n):
    standard=Motion(local=True)
    for i,p in enumerate(samples(VALIDATION,n)):
        for k,opt in [('normal',standard),('control_noise',perturb(standard,NOISE+i)),
                      ('aim_only',replace(standard,offset=-9)),('light',LIGHT),
                      ('light_noise',perturb(LIGHT,NOISE+i)),('flat_push',replace(REVISED,slope=0.)),
                      ('revised',REVISED),('ramp_noise',perturb(REVISED,NOISE+i))]:
            yield k,i,p,opt,.002


if __name__=='__main__':
    if '--test' in sys.argv:
        batch((j for j in evaluation(100) if j[0]!='normal'),'validation',workers=5)
    else:
        batch(pilot(),'tuning')
