"""Pilot test a small longitudinal slope on all four stationary ledges."""
from pickup import Motion, batch, replay


def trials():
    for i,(p,_) in enumerate(replay()):
        for incline in [0.,.18,.32,.45]:
            for name,press,slide,duration in [('light',.012,.014,.96),('push',.035,.017,.85),('descend',.055,.010,1.)]:
                opt=Motion(offset=-9,local=True,slope=incline,slide_s=duration,slide=slide,pre=press)
                yield f'{incline}-{name}',i,p,opt,.002


if __name__=='__main__':
    batch(trials(),'ramp')
