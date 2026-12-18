"""Package a run without modifying it. Reconstruct paired counts and plot the saved observations."""
from collections import defaultdict
from datetime import datetime, timezone
from pathlib import Path
import gzip
import json
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np

HERE = Path(__file__).resolve().parent
RUNS = HERE.parents[2]/'runs'
sys.path.insert(0,str(HERE.parents[1]/'gripper-comparison-4-5-6'))
from benchmark.cases import interval


def pack(run, output):
    name = run.name.split('-')[2]
    dest = output/name
    dest.mkdir(parents=True)
    src = run/'rows.jsonl'
    summary = json.loads((run/'summary.json').read_text())
    summary['run'] = run.name
    count = sum(c['n'] for c in summary['counts'].values())
    assert len(src.read_bytes().splitlines()) == count
    (dest/'rows.jsonl.gz').write_bytes(gzip.compress(src.read_bytes(),mtime=0))
    (dest/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')


def load(data, name):
    groups = defaultdict(list)
    with gzip.open(data/name/'rows.jsonl.gz') as f:
        for row in map(json.loads,f):
            groups[row['label']].append(row)
    summary = json.loads((data/name/'summary.json').read_text())
    assert set(summary['counts'])==set(groups)
    for k, rows in groups.items():
        c = summary['counts'][k]
        assert c['n']==len(rows) and c['ok']==sum(r['result']['ok'] for r in rows)
    return groups


def contrast(a,b):
    if len(a)!=len(b) or not a or any(x['index']!=y['index'] for x,y in zip(a,b)):
        raise ValueError('pair the same trial IDs')
    keys = ('both_failed','gained','lost','both_passed')
    counts = dict.fromkeys(keys,0)
    for x,y in zip(a,b):
        counts[keys[2*x['result']['ok']+y['result']['ok']]] += 1
    return counts


def diagnose(rows):
    failed = [r for r in rows if not r['result']['ok']]
    high = sum(r['result']['approach'][2]>0 for r in failed)
    k = len(rows)-len(failed)
    split = {}
    for axis in ['x','y']:
        for sign in [-1,1]:
            half = [r for r in rows if r['inputs'].get(axis,0)*sign>0]
            split[f'{axis}{sign:+d}'] = [sum(r['result']['ok'] for r in half),len(half)]
    return dict(ok=k,n=len(rows),wilson95=interval(k,len(rows)),high_miss=high,
                other_miss=len(failed)-high,success_by_error_sign=split,
                max_early_brick_shift_mm=max(r['result']['drift'] for r in rows),
                max_thrust_N=max(r['result']['peak_N'] for r in rows),
                max_tilt_deg=max(r['result']['tilt'] for r in rows),
                failed_indices=[r['index'] for r in failed])


def summary(data):
    out = {}
    for name,base in [('control','normal'),('validation','normal'),('feedback','gain0.0'),
                      ('confirm','flat'), ('compliance','disc_flat'),('heading','zero_target'),('isolate','disc_flat'),('staged','disc_soft')]:
        groups = load(data,name)
        if name=='validation':
            groups[base]=load(data,'control')[base]
        if name=='isolate':
            groups[base]=load(data,'compliance')[base]
        out[name] = {}
        for k,rows in groups.items():
            ref = 'edge_flat' if k.startswith('edge_') else 'rim_flat' if k.startswith('rim_') else base
            if name=='staged':
                ref='rim_soft' if k.startswith('rim_') else 'disc_soft'
            out[name][k] = dict(diagnose(rows),versus=ref,changes=contrast(groups[ref],rows))
    pairs={}
    for study,old,new in [('confirm','flat_varied','ramp_varied'),('confirm','soft','stiff'),
                          ('compliance','disc_unbiased','disc_varied'),('compliance','rim_unbiased','rim_varied'),
                          ('heading','held','yield')]:
        rows=load(data,study)
        pairs[f'{old} -> {new}']=contrast(rows[old],rows[new])
    for old,new in [('unchanged','disc_ramp'),('light','disc_ramp'),('light_varied','disc_varied')]:
        a,b=load(data,'isolate')[old],load(data,'compliance')[new]
        assert all(x['inputs']==y['inputs'] for x,y in zip(a,b))
        pairs[f'{old} -> {new}']=contrast(a,b)
    dt=load(data,'timestep')['half_step']
    base=load(data,'confirm')['soft']
    assert all(x['inputs']==y['inputs'] for x,y in zip(base,dt))
    pairs['soft -> half_step']=contrast(base,dt)
    last=load(data,'staged')
    for prefix in ['disc','rim']:
        pairs[f'{prefix}_free -> {prefix}_staged']=contrast(last[prefix+'_free'],last[prefix+'_staged'])
    out['other_pairs']=pairs
    return out


def figure(data, path):
    groups = load(data,'confirm')
    navy='#16334b'
    colors=['#23817e','#bc431e','#ba7118']
    fig = plt.figure(figsize=(12,7.1),facecolor='white')
    fig.text(.052,.94,'How much starting error can the fork tolerate?',weight='bold',size=19,color=navy)
    fig.text(.052,.89,'Guard geometry from the reference mesh   /   100 paired attempts per panel   /   Simulated, uncalibrated contact',size=11,color=navy)
    for j,(k,title) in enumerate([('flat','Flat, free XY'),('soft','Slope + soft XY hold'),('stiff','Slope + stiff XY hold')]):
        ax=fig.add_axes([.043+j*.322,.42,.285,.375])
        ax.set(aspect='equal',xlim=(-17,17),ylim=(-17,17),xticks=[-16,-8,0,8,16],yticks=[-16,-8,0,8,16])
        ax.add_patch(plt.Circle((0,0),16,facecolor='#f1f7f7',edgecolor='#bbcdd6'))
        ax.axvline(0,color='#cdd9df',lw=.8)
        ax.axhline(0,color='#cdd9df',lw=.8)
        for row in sorted(groups[k],key=lambda r:not r['result']['ok']):
            r=row['result']
            i=0 if r['ok'] else 1 if r['approach'][2]>0 else 2
            ax.scatter(row['inputs']['x'],row['inputs']['y'],s=[22,43,40][i],marker=['o','X','^'][i],
                       c=colors[i],ec='white',lw=.5)
        count = sum(r['result']['ok'] for r in groups[k])
        ax.set_title(f'{title}    {count}/100',color=navy,size=12,weight='bold',pad=8)
        ax.set_xlabel('Initial X error (mm)',color=navy)
        if not j:
            ax.set_ylabel('Initial Y error (mm)',color=navy)
        for spine in ax.spines.values():
            spine.set_visible(False)
        ax.tick_params(colors=navy,length=0,labelsize=9)
    handles=[Line2D([0],[0],marker=m,color='w',markerfacecolor=c,markersize=9,label=l)
             for m,c,l in zip(['o','X','^'],colors,['Lifted','Miss • stopped high before push','Other missed pickup'])]
    fig.legend(handles=handles,loc='center',bbox_to_anchor=(.5,.309),ncol=3,frameon=False,labelcolor=navy)
    fig.text(.052,.223,'Station section',color=navy,weight='bold',size=12)
    fig.text(.052,.175,'Ledge falls 4.48 mm over its 14 mm width.',color=navy)
    fig.text(.052,.135,'Nominal 6.4 mm slide drops 2.05 mm.',color=navy)
    fig.text(.052,.079,'Only the four ground supports change.',color=navy,weight='bold')
    ax=fig.add_axes([.405,.065,.54,.18])
    x=np.array([-7.,7.])
    ax.fill_between(x,-.32*x,-.32*x-2.5,color='#d9ece9')
    ax.plot(x,-.32*x,lw=2.3,color=colors[0])
    ax.plot(x,[0,0],lw=.8,ls='--',color='#899ea8')
    ax.scatter([-3.2,3.2],[1.024,-1.024],s=45,c=navy,zorder=4)
    ax.annotate('',xy=(3.25,2.6),xytext=(-3.4,2.6),arrowprops={'arrowstyle':'->','color':navy,'lw':1.6})
    ax.text(-3.2,3.65,'Entry',ha='center',color=navy)
    ax.text(3.2,3.65,'+X stop',ha='center',color=navy)
    ax.text(0,-5.6,'Schematic  •  nominal path, vertical scale exaggerated',color=navy,ha='center',size=9)
    ax.set(ylim=(-6.,5.))
    ax.axis('off')
    fig.savefig(path,dpi=160)
    plt.close(fig)


def main():
    run=RUNS/f'g4-pick-report-{datetime.now(timezone.utc):%Y%m%dT%H%M%S%fZ}'
    run.mkdir()
    print(run)
    if len(sys.argv)>1:
        for source in sys.argv[1:]:
            pack(Path(source),run)
        return
    data=HERE/'results'
    result=summary(data)
    (run/'diagnostics.json').write_text(json.dumps(result,allow_nan=False,indent=1)+'\n')
    figure(data,run/'pickup.png')


if __name__=='__main__':
    main()
