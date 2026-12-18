"""Replay representative trials and identify the contacting surfaces from MuJoCo."""
from datetime import datetime, timezone
import gzip
import json
from unittest.mock import patch
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
import numpy as np

from evidence import HERE, RUNS, load as groups
from pickup import Motion, Driver, exercise, load, S


def trace(row):
    p = row['inputs']
    opt = Motion(**row['config'])
    rig = load(row['dt'],opt.slope,True)
    model = rig[0]
    names = [model.geom(i).name or 'carrier_envelope' for i in range(model.ngeom)]
    contacts=[]
    step=Driver.advance

    def record(self, m, d):
        step(self,m,d)
        if round(d.time*1000)%10==2:
            pairs=set()
            for contact in d.contact:
                i,j=contact.geom
                if contact.efc_address>=0 and m.body('drone').id in m.geom_bodyid[[i,j]]:
                    pairs.add(' / '.join(sorted((names[i],names[j]))))
            contacts.append(sorted(pairs))

    with patch.object(Driver,'advance',record):
        outcome=exercise(rig,p,opt,trace=True)
    points=outcome.pop('trace')
    assert len(contacts)==len(points)
    assert outcome==row['result']
    return dict(row=row,history=points,contacts=contacts)


def main():
    out=RUNS/f'g4-pick-trace-{datetime.now(timezone.utc):%Y%m%dT%H%M%S%fZ}'
    out.mkdir()
    print(out,flush=True)
    g=groups(HERE/'results','confirm')
    details={}
    for index in [56,65]:
        for k in ['flat','soft','stiff']:
            d=trace(g[k][index])
            opt=d['row']['config']
            ends={}
            for j,line in enumerate(d['history']):
                ends[line[1]]=dict(t=line[0],contacts=d['contacts'][j])
            details[f'{index}-{k}']=ends
            print(index,k,ends['approach']['contacts'],ends['slide']['contacts'],flush=True)
            (out/f'{index}-{k}.json.gz').write_bytes(gzip.compress(json.dumps(d,allow_nan=False).encode(),mtime=0))
    (out/'contacts.json').write_text(json.dumps(details,indent=1))
    fig,axes=plt.subplots(2,2,figsize=(11.2,6),layout='constrained')
    for i,index in enumerate([56,65]):
        q=g['flat'][index]['inputs']
        for j,col in enumerate([2,4]):
            ax=axes[j,i]
            for key,label,c in [('flat','Flat, free XY','#526984'),('stiff','Ramp, stiff hold','#c54722'),
                                ('soft','Ramp, soft hold','#008482')]:
                data=json.loads(gzip.decompress((out/f'{index}-{key}.json.gz').read_bytes()))
                a=np.array([[p[0]-2.60,p[col]] for p in data['history']])
                line,=ax.plot(*a.T,color=c,lw=1.6,label=label)
                end=data['row']['config']['slide_s']
                ax.scatter(end,np.interp(end,*a.T),s=42,facecolor=c,edgecolor='white',zorder=3)
            ax.axvline(0,c='#80919f',ls='--',lw=1)
            ax.grid(lw=.45,alpha=.35)
            ax.set(xlim=(-.35,1.08),ylim=((-9,3) if j==0 else (-7,10)))
            if j==0:
                ax.set_title(f"Trial {index}    •    X {q['x']:+.1f} mm    /    Y {q['y']:+.1f} mm",color='#173850',weight='bold')
            else:
                ax.set_xlabel('Seconds from start of forward push')
            if i==0:
                ax.set_ylabel(('Carrier X (mm)','Carrier Z (mm)')[j])
            for s in ax.spines.values():
                s.set_visible(False)
    axes[0,1].legend(loc='lower right',fontsize=8)
    fig.suptitle('Carrier travel relative to the loaded pose   /   Simulated, uncalibrated contact',weight='bold',size=15,color='#173850')
    fig.supxlabel('Dots mark the end of each push. In both examples only the soft hold lifted the brick. Vertical scale clips the subsequent departure.',fontsize=9)
    fig.savefig(out/'traces.png',dpi=150)


if __name__=='__main__':
    main()
