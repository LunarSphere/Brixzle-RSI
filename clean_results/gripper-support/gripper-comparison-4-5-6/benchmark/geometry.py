"""CAD acceptance, triangle intersection on repository courses and neighbours."""
import importlib
import json
import sys
from datetime import datetime, timezone
from pathlib import Path
import time
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parents[1]
RUNS = HERE.parents[2] / 'runs'
sys.path.insert(0,str(RUNS/'gripper-review-249/deps'))
import manifold3d as mf


def stock():
    return trimesh.load(HERE.parent.parent/'22-allround/fable_allround-A.stl')


def folder(n):
    if n == 6:
        return HERE.parents[1] / 'gripper-allround-6'
    return HERE.parent / ('gripper-allround' if n == 1 else f'gripper-allround-{n}')


def design(n):
    sys.path.insert(0,str(folder(n)))
    return importlib.import_module('design' if n == 1 else f'g{n}_review')


def properties(m):
    assert m.is_volume
    return dict(size_mm=m.extents.tolist(), bounds_mm=m.bounds.tolist(),
                volume_mm3=float(m.volume), mass_g=float(m.volume*.00124),
                com_mm=m.center_mass.tolist(), inertia_kg_m2=(m.moment_inertia*1.24e-12).tolist())


def solid(m):
    if isinstance(m,mf.Manifold):
        return m
    q = mf.Manifold(mf.Mesh(np.asarray(m.vertices,dtype=np.float32),np.asarray(m.faces,dtype=np.uint32)))
    if q.status() != mf.Error.NoError:
        raise ValueError(f"Nonmanifold mesh {m} {q.status()}")
    return q


def neighbours(b):
    from brixzle.engine.sim import trials
    from brixzle.families.fable_allround.family import FAMILY as family
    p = family.defaults
    lat = family.lattice(p)
    assert (lat.U_mm,p.H0) == (58.,11.)
    groups = {}
    shape = solid(b)
    for name,key in zip(['stack','overhang1','overhang2','overhang3'],
                        [1,'plus_anchored','plus_cantilever','plus_cantilever3']):
        placed,target,_ = (trials.rig_layout if key == 1 else trials.edge_layout)(lat,key)
        delta = [family.seat_pose(p,k)[0]-family.seat_pose(p,target)[0] for k in placed]
        groups[name] = {str(tuple(map(float,v))):shape.translate(v) for v in delta}
    groups['other'] = {name:shape.translate(v) for name,v in
                       [('side+',[0,56,0]),('side-',[0,-56,0]),('end+',[116,0,0]),
                        ('aligned below',[0,0,-11]),('aligned above',[0,0,11])]}
    return groups


def overlaps(meshes, groups):
    items = [solid(m) for m in meshes]
    memo = {}
    result = {}
    for group,objects in groups.items():
        result[group] = {}
        for k,part in objects.items():
            if k not in memo:
                obj = solid(part)
                memo[k] = round(sum(max(0.,(m ^ obj).volume()) for m in items),6)
            result[group][k] = memo[k]
    return result


def poses(n):
    d = design(n)
    if n != 1:
        yield from d.poses()
        return
    p = d.Params()
    for label,deg,z in [('carry',0.,0.),('release',30.,-3.5),('withdrawn',30.,35.)]:
        yield label,[d.to_mesh(shape).apply_translation([d.offset_x(p),0,p.zp-p.pin_z+z])
                     for polys in d.assembly(p,deg).values() for _,shape,_ in polys]


def test(n):
    start = time.monotonic()
    b = stock()
    new = trimesh.load(next((folder(4)/'brick').glob('*.stl'))) if n==4 else b
    groups = neighbours(b)
    doc = dict(stock=properties(b), used=properties(new), against_original_mm3=overlaps([new],groups),
               against_used_mm3=overlaps([new],neighbours(new)), stages={})
    groups['other'].pop('aligned above')
    groups['work'] = {'target':new}
    for label,items in poses(n):
        volumes = overlaps(items,groups)
        doc['stages'][label] = volumes
        print(label, {g:round(sum(q.values()),3) for g,q in volumes.items()},flush=True)
    doc['elapsed_s'] = time.monotonic()-start
    out = RUNS/f"gripper-review-geometry-{n}-{datetime.now(timezone.utc):%Y%m%dT%H%M%S%fZ}"
    out.mkdir(parents=True)
    (out/f'g{n}-geometry.json').write_text(json.dumps(doc,indent=2,allow_nan=False))
    print(out)


if __name__=='__main__':
    test(int(sys.argv[1]))
