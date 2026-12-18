"""Show all measured offsets. No interpolation between bearings."""
from pathlib import Path
import gzip
import json
import time

import matplotlib.pyplot as plt
from matplotlib.patches import Circle
import numpy as np
from g7 import HERE, directory, save


def read(stage):
    with gzip.open(HERE/'results'/stage/'rows.jsonl.gz','rt') as stream:
        return list(map(json.loads,stream))


def chart(out):
    fig, axes = plt.subplots(1,2,figsize=(12,6.3))
    fig.subplots_adjust(left=.07,right=.99,wspace=.15,top=.79,bottom=.17)
    fig.patch.set_facecolor('#f4f4ef')
    fig.text(.058,.926,'G7    /    Pickup error on a plain surface',fontsize=20,
             weight='bold',color='#122b39')
    fig.text(.058,.869,'Simulated, uncalibrated contact    •    X follows the spine. Y crosses the wings.',
             fontsize=12,color='#48656c')
    for ax,key,title in zip(axes,['rings','confirm'],['Level pickup only','Full cycle with varied errors']):
        ax.set_aspect('equal')
        ax.set(xlim=(-18,18),ylim=(-18,18),xticks=[-16,-10,-5,0,5,10,16],yticks=[-16,-10,-5,0,5,10,16])
        ax.set_title(title,loc='left',fontweight='bold',color='#122b39')
        ax.set_xlabel('X error (mm)')
        ax.set_ylabel('Y error (mm)')
        for r in (5,10,16):
            ax.add_patch(Circle((0,0),r,ec='#b9c7c8',fc='none',lw=1))
        ax.axvline(0,c='#d6dfdd',lw=1)
        ax.axhline(0,c='#d6dfdd',lw=1)
        for side in ax.spines.values():
            side.set_visible(False)
        for status,color,marker,label in [('pass','#067e71','o','Passed'),
                                          ('proof rejection','#cc6025','x','Pull rejected'),
                                          ('failed engagement','#9d3455','^','Missed lift'),
                                          ('unseated before unload','#8c5ab2','s','Missed seat'),
                                          ('failed retreat','#122b39','*','Stuck on retreat')]:
            rows = [r['inputs'] for r in read(key) if r['outcome']==status]
            ax.scatter([p['pick_x_mm'] for p in rows],[p['pick_y_mm'] for p in rows],
                       c=color,s=110 if marker=='*' else 46,marker=marker,label=label,zorder=4)
    fig.legend(*axes[1].get_legend_handles_labels(),loc='lower center',ncol=5,frameon=False,
               fontsize=11,bbox_to_anchor=(.52,.005))
    fig.savefig(out/'capture.png',dpi=160)
    plt.close(fig)


def cases(out):
    ids = {'unguarded':[21], 'repeat':[21],'confirm':[14,18,27,36,52,54,64,80]}
    with (out/'cases.md').open('x') as f:
        print('# Selected stack cases\n\nSimulated, uncalibrated contact. All distances in mm. '
              'The gap is a lower bound on airframe clearance sampled at simulation steps. '
              'Rise is carrier travel during the short pull. Retreat is the empty withdrawal '
              'after the pull rejects a pickup. A negative bound alone cannot prove a strike.\n',file=f)
        print('|Study|ID|X error|Y error|Rise|Retreat|Gap|Forbidden contact|Outcome|',file=f)
        print('|---|---:|---:|---:|---:|---:|---:|---|---|',file=f)
        for stage,indices in ids.items():
            rows = read(stage)
            for i in indices:
                r = rows[i]
                p = r['inputs']
                rise = r['pickup']['take_up'][2]-r['pickup']['slide'][2]
                travel = f"{r['backout']['withdrawal_mm']:.2f}" if r.get('backout') else '—'
                print(f"|[{stage}]({stage}/rows.jsonl.gz)|{i}|{p['pick_x_mm']:.2f}|{p['pick_y_mm']:.2f}|"
                      f"{rise:.2f}|{travel}|{r['air_gap_mm']:.2f}|{'yes' if r['forbidden'] else 'no'}|"
                      f"{r['outcome']}|",file=f)


if __name__ == '__main__':
    out = directory('summary')
    start = time.monotonic()
    chart(out)
    cases(out)
    save(out/'chart.json',dict(seconds=time.monotonic()-start))
