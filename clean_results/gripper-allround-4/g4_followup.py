"""Small secondary paired check. Does not redefine the release or reuse the primary seed."""
from g4_evaluate import cases
from g4_probes import dump, S, R
import time
from pathlib import Path
import sys
if __name__=='__main__':
    out=Path(sys.argv[1])
    out.mkdir(parents=True,exist_ok=False)
    S.DT=.002
    rig=S.rig('overhang1')
    pairs=[]
    for row in list(cases(449305,12))[24:36]:
        t=time.monotonic()
        p=[S.run(rig,row,R.SETTINGS|dict(shake=a)) for a in (0.,.035)]
        pairs.append(dict(input=row,standard=p[0],dither=p[1],seconds=time.monotonic()-t))
        print(row['i'],p[0]['cycle'],p[1]['cycle'],flush=True)
        dump(out/'paired.json',pairs)
    radii=[]
    for r in [0,5,10,16,20,25,30,35,40]:
        row=dict(layout='overhang1',pick_y_mm=r,place_y_mm=r)
        t=time.monotonic()
        ans=S.run(rig,row,R.SETTINGS)
        radii.append(dict(input=row,results=ans,seconds=time.monotonic()-t))
        dump(out/'axis.json',radii)
        print(r,ans['pickup'],ans['cycle'],flush=True)
