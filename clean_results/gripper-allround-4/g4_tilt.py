"""Control-only sensitivity with the comparison body's thrust driver."""
import sys
import time
import json
from unittest.mock import patch
from pathlib import Path
import mujoco
import g4_review as R
S=R.sim
sys.path.insert(0,str(S.C.HERE.parent/'gripper-comparison-4-5-6'))
from benchmark.tilt import Driver
from benchmark.cases import cases

def evaluate(rig,row,opts):
    driver=Driver()
    with patch.object(mujoco,'mj_step',driver.advance):
        result=S.run(rig,row,R.SETTINGS|opts)
    return dict(row=row,options=opts,result=result,peak_N=float(driver.peak),tilt_deg=float(driver.max_tilt))

def main(out,mode):
    out.mkdir(parents=True,exist_ok=False)
    t=time.monotonic()
    S.DT=.002
    for case in cases(390175,1):
        if mode=='pilot' and case['layout']!='foundation':
            break
        rig=S.rig(case['layout'])
        nominal=dict(layout=case['layout'],mu=.35,accel_m_s2=1.,tolerance_mm=0.)
        if mode=='pilot':
            tests=[(nominal,{})]+[(nominal,dict(bias=b,slide=f,pre=g,c=c,land=l)) for b,f,g,c,l in [
                (.005,.020,.006,1.2,.14),(.005,.014,.006,.8,.10),(.002,.012,.004,.70,.08),
                (.004,.016,.009,.8,.09),(.003,.010,.005,.60,.075),(.003,.009,.003,.5,.065),
                (.002,.012,.003,.55,.07),(.005,.021,.012,.88,.10),(.004,.022,.018,1.,.11)]]
        else:
            opts=json.loads(mode)
            tests=[(nominal,opts),(case,opts)]
        for row,opts in tests:
            d=evaluate(rig,row,opts)
            d['elapsed_s']=time.monotonic()-t
            r=d['result']
            print(row['layout'],opts,r['pickup'],r['cycle'],r['log']['approach']['carrier_mm'],
                  r['log']['slide']['carrier_mm'],r['log'].get('settle',{}).get('seat_mm'),flush=True)
            with (out/'rows.jsonl').open('a') as f:
                print(json.dumps(d,allow_nan=False),file=f)
if __name__=='__main__':
    main(Path(sys.argv[1]),sys.argv[2])
