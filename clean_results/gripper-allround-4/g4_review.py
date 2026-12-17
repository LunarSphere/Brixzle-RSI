"""Generation 4 common benchmark interface. A trial runs the full dynamic simulation."""
from functools import lru_cache
import numpy as np
import g4_cad as C
import g4_sim as sim
SETTINGS=dict(land=.14,bias=.022,down=.09,soft=True,settle=1.8,yaw_gain=.08,
              first_s=.6,approach_s=2.6)

@lru_cache(maxsize=1)
def cached(layout):
    return sim.rig(layout)

def trial(row):
    sim.DT=.002
    return classify(sim.run(cached(row['layout']),row,SETTINGS))

def classify(ans):
    bad=next((k for k in ('pickup','transport','seat','release','withdraw','cycle') if not ans[k]),None)
    return {k:ans[k] for k in ('pickup','transport','seat','release','withdraw','cycle')}|{'failure':{'pickup':'entry or lift','transport':'lost under acceleration','seat':'unseated before unload','release':'caught','withdraw':'short withdrawal','cycle':'disturbed',None:''}[bad]}

def poses():
    for name,x,z in [('approach',-6.4,20),('insert',-6.4,-4),('carry',0.,0.),('release',0.,-4),('slot',-6.4,-4),('withdrawn',-6.4,100)]:
        yield name,[C.D.to_mesh(q).apply_translation([x,0,z]) for q in C.air_parts()]
