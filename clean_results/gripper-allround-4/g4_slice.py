"""Audit object and support extrusion from Bambu relative-E plate G-code."""
import sys, re, math, json, shutil
from collections import defaultdict
from pathlib import Path
ROOT=Path(__file__).resolve().parent
def audit(path):
    result=json.loads((path/'result.json').read_text())
    assert result['return_code']==0
    rows=[]
    for r in result['sliced_plates']:
        n=r['id']
        f=path/f'plate_{n}.gcode'
        obj={}
        for b in r['objects']:
            bb=b['bbox']
            ox,oy=((n-1)%3)*307.2,-((n-1)//3)*307.2
            assert bb['x']>=ox and bb['y']>=oy and bb['x']+bb['width']<=256+ox and bb['y']+bb['depth']<=256+oy and bb['height']<=261
        e=defaultdict(float)
        key='unknown'
        ft='unknown'
        layers=set()
        for ln in f.open():
            if ln.startswith('; model printing time:'):
                stamp=ln.strip().split('total estimated time: ')[1]
                duration=sum(int(t)*dict(h=3600,m=60,s=1)[u] for t,u in re.findall(r'(\d+)([hms])',stamp))
            if ln.startswith('; Z_HEIGHT:'):
                layers.add(float(ln.split(':')[1]))
            if ln.startswith('; OBJECT_ID:'):
                key=ln.strip().split(': ')[1]
            if ln.startswith('; FEATURE:'):
                ft=ln.strip().split(': ')[1]
            if ln.startswith(('G1 ','G2 ','G3 ')) and (' X' in ln or ' Y' in ln) and ' E' in ln and ft not in ('Custom','unknown'):
                dec=float(ln.split(' E')[1].split()[0])
                if dec>0:
                    e['support' if 'Support' in ft else 'brim' if 'Brim' in ft else key]+=dec*math.pi*.875**2*.00126
        total=r['filaments'][0]['total_used_g']
        rows.append(dict(plate=n,total_g=total,seconds=duration,time=stamp,estimated_paths_g=dict(e),
                    unmatched_g=total-sum(e.values()),layers=len(layers),objects=[o['name'] for o in r['objects']],
                    warning=r['warning_message']))
    return rows
if __name__=='__main__':
    path=Path(sys.argv[1])
    rows=audit(path)
    print(json.dumps(rows,indent=1))
    shutil.copyfile(path/'result.json',ROOT/'print/slice/result.json')
    (ROOT/'print/slice-summary.json').write_text(json.dumps(dict(source='Bambu Studio CLI, T65279/T65535 parser diagnostics, success with empty warning fields',plates=rows,total_g=sum(r['total_g'] for r in rows),total_s=sum(r['seconds'] for r in rows)),indent=2))
    pilot=Path(sys.argv[2])
    (ROOT/'results/configs.json').write_text(json.dumps(dict(cad=json.loads((pilot/'cad.json').read_text()),slices={v:audit(pilot/v) for v in ('light','balanced','reinforced')}),indent=2))
