"""Sample the loaded wing sweep in the supplied STL frame. Requires manifold3d."""
import argparse
from functools import lru_cache
from itertools import combinations
import json
from pathlib import Path
import time

import numpy as np
from scipy.spatial import cKDTree
import trimesh

import g5_design as D
from g5_design import HERE, G


def overlap(m,n):
    if np.any(m.bounds[0]>=n.bounds[1]) or np.any(n.bounds[0]>=m.bounds[1]):
        return 0.
    return round(abs(float(trimesh.boolean.intersection([m,n],engine='manifold').volume)),5)


def run(out):
    t=time.perf_counter()
    out.mkdir(exist_ok=False)
    p=D.Params()
    brick=trimesh.load_mesh(HERE.parent/'22-allround'/'fable_allround-A.stl')
    env={name:brick.copy().apply_translation(offset) for name,offset in
         {'wing':(0,0,0),'underL':(-58,0,-11),'underR':(58,0,-11),'under':(0,0,-11),
          'back':(-116,0,0),'ahead':(116,0,0),'adjacentY':(0,56,0)}.items()}
    results=[]
    for a,down in ([(30,v) for v in (100,35,10,0,-6)] + [(v,-6) for v in range(25,-1,-5)]
                    + [(0,0),(0,-2),(0,-4)] + [(v,-4) for v in range(5,31,5)]
                    + [(30,v) for v in (0,10,35,100)]):
        parts=list(D.placed(p,a,down))
        overlaps={}
        for b,n,m in parts:
            if not m.is_volume:
                raise ValueError((b,n,m.is_watertight,m.volume))
            for label,base in env.items():
                v=overlap(m,base)
                if v>.0001:
                    overlaps[f'{b}/{n} vs {label}']=v
        for (b,n,m),(c,k,h) in combinations(parts,2):
            if b==c and not (n.startswith('leaf') or k.startswith('leaf')):
                continue
            v=overlap(m,h)
            if v>.0001:
                overlaps[f'{b}/{n} vs {c}/{k}']=v
        results.append(dict(angle=a,sink=down,volumes_mm3=overlaps))
        print(a,down,overlaps,flush=True)
    data=dict(sweep=results,datum='STL mm',seconds=time.perf_counter()-t)
    (out/'fit.json').write_text(json.dumps(data,indent=2)+'\n')


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('out',type=Path)
    run(parser.parse_args().out)
