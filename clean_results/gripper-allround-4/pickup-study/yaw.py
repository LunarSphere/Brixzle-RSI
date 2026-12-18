"""Persistent localization bias in yaw. Preserve tilt-to-translate and finite torque."""
from pickup import samples, batch
from study import REVISED, perturb


def heading_trials():
    for i,p in enumerate(samples(953411,100)):
        home=dict(p,reference=True,tracking=.4)
        misdirected=dict(home,heading_deg=p['yaw'])
        compliant=dict(misdirected,yaw_scale=.1)
        for name,q,opt in [('zero_target',home,REVISED),('held',misdirected,REVISED),
                           ('yield',compliant,REVISED),('varied',compliant,perturb(REVISED,3306+i))]:
            yield name,i,q,opt,.002


if __name__=='__main__':
    batch(heading_trials(),'heading',workers=5)
