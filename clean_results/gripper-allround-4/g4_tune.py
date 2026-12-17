"""Separate optimization rows from evaluation."""
import time
import json
import sys
from pathlib import Path
import g4_sim as s
sys.path.insert(0,str(s.C.HERE.parent/'gripper-comparison-4-5-6/benchmark'))
from cases import cases
if __name__=='__main__':
    out=Path(sys.argv[1])
    out.mkdir(parents=True,exist_ok=False)
    s.DT=float(sys.argv[2])
    settings=json.loads(sys.argv[3]) if len(sys.argv)>3 else {}
    rows=[]
    for i,row in enumerate(cases(944033,3)):
        if i%3==0:
            r=s.rig(row['layout'])
        t=time.monotonic()
        val=s.run(r,row,settings)
        elapsed=time.monotonic()-t
        rows.append(dict(row=row,results=val,seconds=elapsed,dt=s.DT,settings=settings))
        print(i,round(elapsed,2),*[int(val[k]) for k in ('pickup','transport','seat','release','withdraw','cycle')],
              val['log']['slide']['carrier_mm'], val['log'].get('settle',{}).get('seat_mm'),val['log'].get('withdraw',{}).get('seat_mm'),flush=True)
        (out/'tune.json').write_text(json.dumps(rows,allow_nan=False))
