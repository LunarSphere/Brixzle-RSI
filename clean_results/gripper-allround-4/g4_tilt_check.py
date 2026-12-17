"""A fresh body-Z sample with reduced guide loading. Pilot and holdout kept separate."""
from g4_tilt import cases, S, evaluate, Path, time, json, sys
from benchmark.cases import interval
if __name__=='__main__':
    out=Path(sys.argv[1])
    out.mkdir(parents=True,exist_ok=False)
    t=time.monotonic()
    S.DT=.002
    ret=[]
    options=dict(bias=.002,slide=.012,pre=.004,c=.7,land=.08)
    if len(sys.argv)>2 and sys.argv[2]=='dither':
        options=dict(bias=.004,slide=.022,pre=.018,c=1.,land=.11,shake=.035)
    for row in cases(476204,4):
        if row['i']==0:
            rig=S.rig(row['layout'])
        rec=evaluate(rig,row,options)
        ret.append(rec)
        with (out/'holdout.jsonl').open('a') as f:
            print(json.dumps(rec,allow_nan=False),file=f)
        print(row['layout'],row['i'],rec['result']['pickup'],rec['result']['cycle'],flush=True)
    summary=dict(seed=476204,seconds=time.monotonic()-t,n=len(ret))
    for k in ['pickup','transport','seat','release','withdraw','cycle']:
        cnt=sum(x['result'][k] for x in ret)
        summary[k]=dict(k=cnt,wilson95=interval(cnt,len(ret)))
    (out/'holdout.json').write_text(json.dumps(summary,indent=2))
