"""Verify STEP solids and the full chain of mesh volumes and part counts."""
from collections import Counter
import json
from pathlib import Path
import re
import time

import cadquery as cq
import trimesh

from .score import read

ROOT = Path(__file__).resolve().parents[1]


def compare(step):
    part = cq.importers.importStep(str(step))
    solids = part.solids().vals()
    volume = sum(s.Volume() for s in solids)
    stl = trimesh.load(step.with_suffix('.stl'))
    return dict(solid_count=len(solids), valid=all(s.isValid() for s in solids),
                step_mm3=volume, stl_mm3=float(stl.volume), stl_is_volume=bool(stl.is_volume),
                rel_delta=abs(float(stl.volume)/volume-1))


def audit(n):
    start = time.monotonic()
    d = ROOT.parent/f'gripper-allround-{n}'
    project = read(f'validation/g{n}-project.json')
    steps = {str(f.relative_to(d)):compare(f) for f in sorted(d.rglob('*.step'))}
    assert all(v['solid_count']==1 and v['valid'] and v['stl_is_volume'] for v in steps.values()), steps
    expected, volumes = Counter(), {}
    for file in (d/'print/stls').glob('*.stl'):
        name, qty = re.fullmatch('(.+)-x([0-9]+)',file.stem).groups()
        expected[name] += int(qty)
        obj = trimesh.load(file)
        assert obj.is_volume, file
        volumes[name] = float(obj.volume)
        hits = [s for key,s in steps.items() if Path(key).stem==file.stem]
        if hits:
            assert len(hits)==1 and abs(hits[0]['stl_mm3']/obj.volume-1) < .001
    parts = [o for p in project['plates'] for o in p['objects']]
    actual = Counter(o['name'] for o in parts)
    assert actual==expected,(actual, expected)
    for part in parts:
        assert part['material']=='PLA' and part['islands']==1 and part['watertight'],part
        assert abs(part['first_z']-.2) < .001
        assert abs(part['volume_mm3']/volumes[part['name']]-1) < .001
    return dict(steps=steps, approved_counts=actual, objects=len(parts),
                max_rel_delta=max(s['rel_delta'] for s in steps.values()),elapsed_s=time.monotonic()-start)


if __name__=='__main__':
    print(json.dumps({i:audit(i) for i in (4,5,6)},indent=1,allow_nan=False))
