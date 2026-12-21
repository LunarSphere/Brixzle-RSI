"""Bambu CLI, toolpath accounting, and CAD contour verification."""
from pathlib import Path
from datetime import datetime,timezone
import json
import sys
import subprocess
from time import monotonic
import numpy as np

HERE=Path(__file__).resolve().parent
BENCH=HERE.parent/ "gripper-support" /'gripper-comparison-4-5-6'/'benchmark'
sys.path.insert(0,str(BENCH))
import project as audit


def masses(plate):
    rows=plate['objects']
    return {name:round(float(np.mean([r['g_by_extrusion'] for r in rows if r['name']==name])),5)
            for name in sorted({r['name'] for r in rows})}


def inspect(path,folder):
    start=monotonic()
    folder.mkdir(parents=True,exist_ok=False)
    print(folder,flush=True)
    doc=audit.inspect_project(path)
    with (folder/'cli.log').open('w') as log:
        subprocess.run([sys.executable,str(BENCH/'slice_locked.py'),'--slice','0','--outputdir',str(folder),str(path)],stdout=log,stderr=subprocess.STDOUT,check=True)
    raw=json.loads((folder/'result.json').read_text())
    assert raw['return_code']==0
    assert len(raw['sliced_plates'])==len(doc['plates'])
    total_grams=0
    total_s=0
    for sl in raw['sliced_plates']:
        plate=doc['plates'][sl['id']-1]
        audit.gcode_report(folder,plate,sl)
        plate['per_part_g']=masses(plate)
        plate['warning']=sl.get('warning','')
        assert all(p['watertight'] and p['islands']==1 for p in plate['objects'])
        total_grams+=plate['g']
        total_s+=plate['seconds']
    doc.update(label='Bambu Studio CLI, estimates only. Part shares by labelled extrusion.',
               elapsed_s=round(monotonic()-start,2),total_g=round(total_grams,3),total_s=round(total_s,2),
               log=(folder/'cli.log').read_text()[-1200:])
    return doc


def write(path,obj):
    path.write_text(json.dumps(obj,indent=2,allow_nan=False))


if __name__=='__main__':
    stamp=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    base=HERE.parents[1]/'runs'/('gripper6-x2d-'+stamp)
    if len(sys.argv) > 2:
        raise SystemExit("usage: g6_slice.py [project.3mf]")
    project = Path(sys.argv[1]) if len(sys.argv) == 2 else HERE / "print/gripper6.3mf"
    write(base / "slice-summary.json", inspect(project, base))
