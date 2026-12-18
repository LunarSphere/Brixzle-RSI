"""Controls for station versus motion changes, paired with compliance.py on the disc."""
from dataclasses import replace
from pickup import batch, Motion, samples
from study import LIGHT, REVISED, perturb


def compare():
    for i,p in enumerate(samples(332991,100)):
        q=dict(p,reference=True,tracking=.4)
        for name,opt in [('aim',Motion(local=True,offset=-9.)),('light',LIGHT),
                         ('unchanged',replace(REVISED,slope=0.)),
                         ('light_varied',perturb(LIGHT,332991+811+i))]:
            yield name,i,q,opt,.002


if __name__=='__main__':
    batch(compare(),'isolate',workers=3)
