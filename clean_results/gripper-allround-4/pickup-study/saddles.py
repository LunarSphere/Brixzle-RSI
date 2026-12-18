"""Replace only the four ground saddles in a new, complete G4 X2D project."""
from datetime import datetime, timezone
from functools import lru_cache
import json
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch
import zipfile

import cadquery as cq
from shapely.ops import unary_union
from pickup import HERE, S
from study import REVISED
from benchmark.project import inspect_project, gcode_report
from benchmark.geometry import RUNS

C=S.C
NAMES={1:'saddle-plus-Y',-1:'saddle-minus-Y'}


@lru_cache(maxsize=4)
def saddle(sign,slope=REVISED.slope):
    if sign not in (-1,1) or not 0<=slope<=.50:
        raise ValueError('saddle side or slope')
    wall,horn,ledge=C.rib_shapes('saddle')
    root=C.extr(unary_union([wall,horn]),14)
    edge=cq.Wire.makePolygon([cq.Vector(x,z+sign*slope*7,-7) for x,z in list(ledge.exterior.coords)[:-1]],close=True)
    prism=cq.Solid.extrudeLinear(edge,[],cq.Vector(0,-14*sign*slope,14))
    return root.fuse(prism).clean()


def install(part,sign,mid):
    return (part.rotate((0,0,0),(1,0,0),90)
            .rotate((0,0,0),(0,0,1),90 if sign==1 else 270).translate((mid,0,0)))


def project(where):
    """Retain all five other plates and unedited presets, swap only plate 5."""
    path=where/'gripper4-ramp.3mf'
    # Build a fresh project through the G4 generator. Keep intermediate exports isolated.
    for label in ['gripper','brick','station','print/stls']:
        (where/label).mkdir(parents=True)
    write=C.M.write

    def variant(path, parts, plates):
        parts=parts.copy()
        old,_,params=parts.pop('saddle')
        rows=[]
        for sign in (1,-1):
            part=saddle(sign)
            name=NAMES[sign]
            mesh=C.lay(part)
            parts[name]=(mesh,2,params)
            step_path=where/f'{name}-x2.step'
            part.exportStep(str(step_path))
            step_path.write_text(''.join(line.rstrip()+'\n' for line in step_path.read_text().splitlines()))
            mesh.export(where/f'{name}-x2.stl')
            for i in range(2):
                rows.append((name,[52,102,152,202][len(rows)],128,0))
        plates[4]=('05 Sloped saddle pairs PLA',rows)
        write(path,parts,plates)

    with patch.object(C,'HERE',where), patch.object(C.M,'write',variant):
        C.create(C.FINAL,path)
    with zipfile.ZipFile(path) as f, zipfile.ZipFile(HERE.parent/'print/gripper4.3mf') as original:
        modified=[name for name in f.namelist() if f.read(name)!=original.read(name)]
        assert set(modified)=={'Metadata/model_settings.config',*[f'3D/Objects/object_{i}.model' for i in range(12,16)]},modified
    return path


def build():
    out=RUNS/f"g4-pick-print-{datetime.now(timezone.utc):%Y%m%dT%H%M%S%fZ}"
    out.mkdir()
    print(out,flush=True)
    path=project(out)
    audit=inspect_project(path)
    folder=out/'slice'
    folder.mkdir()
    with (folder/'cli.log').open('w') as log:
        subprocess.run([sys.executable,str(HERE.parents[1]/'gripper-comparison-4-5-6/benchmark/slice_locked.py'),
                        '--slice','0','--outputdir',str(folder),str(path)],stdout=log,stderr=subprocess.STDOUT,check=True)
    result=json.loads((folder/'result.json').read_text())
    assert result['return_code']==0 and len(result['sliced_plates'])==6
    for s in result['sliced_plates']:
        plate=audit['plates'][s['id']-1]
        gcode_report(folder,plate,s)
        print(plate['title'],plate['g'],plate['seconds'],flush=True)
    audit['slope_mm_per_mm']=REVISED.slope
    (out/'project-audit.json').write_text(json.dumps(audit,allow_nan=False,indent=1))


if __name__=='__main__':
    build()
