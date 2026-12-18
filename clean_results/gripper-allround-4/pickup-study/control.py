"""Fresh inputs. Remove one approach error source at a time while retaining friction and fork tolerance."""
from pickup import Motion, samples, batch

SEED=481972


def controls(n):
    for i,p in enumerate(samples(SEED,n)):
        for name,q in [('normal',p),('no_xy',dict(p,x=0.,y=0.)),('no_tilt',dict(p,roll=0.,pitch=0.,yaw=0.)),
                       ('no_z',dict(p,z=0.)),('center',dict(mu=p['mu'],tol=p['tol']))]:
            yield name,i,q,Motion(local=True),.002


if __name__=='__main__':
    batch(controls(100),'control')
