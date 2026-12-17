"""Unconditional endpoint counts and binned sensitivity. No smoothing of capture boundaries."""
from pathlib import Path
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
ROOT=Path(__file__).resolve().parent
def main():
    rows=[json.loads(s) for s in (ROOT/'results/trials.jsonl').read_text().splitlines()]
    assert len(rows)==500
    outcomes=[]
    for r in rows:
        last=r['log'].get('withdraw',{})
        ok=r['withdraw'] and last['seat_mm']<=1.5 and last['angle_deg']<=2
        outcomes.append('strict' if r['cycle'] else 'missed' if not r['pickup'] else 'late' if ok else 'stuck' if not r['withdraw'] else 'displaced')
    data={}
    for k in ['mu','tolerance_mm','accel_m_s2','pick_z_mm','place_z_mm','place_roll_deg','place_pitch_deg','place_yaw_deg']:
        x=np.array([r['input'][k] for r in rows])
        cut=np.median(x)
        data[k]=dict(median=float(cut),strict_below=sum(r['cycle'] for r,q in zip(rows,x) if q<cut),strict_above=sum(r['cycle'] for r,q in zip(rows,x) if q>=cut))
    result=dict(counts={a:outcomes.count(a) for a in set(outcomes)},groups_of_250=data,
                max_place_mm=max(np.hypot(*[r['input']['place_'+a+'_mm'] for a in 'xy']) for r in rows if r['cycle']))
    print(result)
    (ROOT/'results/failures.json').write_text(json.dumps(result,indent=2))
    fig,axs=plt.subplots(1,2,figsize=(10,5.6))
    for panel,pre in enumerate(['pick','place']):
        ax=axs[panel]
        ax.add_patch(plt.Circle((0,0),16,fill=False,ls='--',ec='#17495a',lw=1))
        for k,color in zip(['strict','late','displaced','stuck','missed'],['#158788','#6274d2','#d6922a','#c54131','#142135']):
            pts=np.array([[r['input'][pre+'_'+a+'_mm'] for a in 'xy'] for r,c in zip(rows,outcomes) if c==k])
            ax.scatter(*pts.T,color=color,s=11 if k=='strict' else 28,alpha=.62 if k=='strict' else 1.,
                       marker='x' if k=='missed' else 'o',label=f'{k} · {len(pts)}')
        ax.set(xlim=(-17,17),ylim=(-17,17),xlabel='X error  /  mm',ylabel='Y error  /  mm',title=('Receiver approach','Destination approach')[panel])
        ax.set_aspect('equal')
        ax.grid(alpha=.13)
    fig.suptitle('G4   /   First attempt, 500 paired poses   •   simulated, uncalibrated contact',fontsize=13,fontweight='bold')
    fig.legend(*axs[1].get_legend_handles_labels(),ncol=5,loc='lower center',frameon=False)
    fig.tight_layout(rect=[0,.06,1,1])
    fig.savefig(ROOT/'results/capture.png',dpi=150)
if __name__=='__main__':
    main()
