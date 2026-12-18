"""Recompute comparisons from packaged raw runs without changing the archive."""
from collections import Counter
import gzip
import json
import sys
import time

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from study4b import HERE, PLACES, decision, four_placement_decision, directory, save
from cycles4b import LAYOUTS, NAMES, RADII, jobs, summarize

NICE = {'g4-flat':'G4 flat', 'g4-ramp':'G4 ramp', '4b':'4B'}
TITLES = dict(zip(PLACES, ('Stack','Reach 1','Reach 2','Reach 3')))
LABEL = 'Simulated, uncalibrated contact'


def read(folder):
    summary = json.loads((folder/'summary.json').read_text())
    with gzip.open(folder/'rows.jsonl.gz','rt') as stream:
        rows = list(map(json.loads,stream))
    if summarize(rows) != summary['groups']:
        raise ValueError('summary disagrees with raw records')
    return rows


def pairs(rows):
    expected = list(jobs('confirm',100))
    if len(rows)!=len(expected) or any((r['name'],r['inputs'])!=job for r,job in zip(rows,expected)):
        raise ValueError('missing or unmatched trial')
    counts = {}
    for place in (*LAYOUTS,'all'):
        group = [r for r in rows if place=='all' or r['inputs']['layout']==place]
        for i in (0,1):
            counts[place+'/'+NAMES[i]] = dict(Counter(
                ('both','gain','loss','neither')[2*(b['outcome']!='pass')+(a['outcome']!='pass')]
                for a,b in zip(group[i::3],group[2::3])))
    return counts


def control_report(root, out):
    main = read(root/'confirm')
    pairs(main)
    control = read(root/'control')
    if len(control) != 400:
        raise ValueError('incomplete control')
    for ramp, changed in zip(main[1::3],control,strict=True):
        for key in ('inputs','config','pickup'):
            if changed[key] != ramp[key]:
                raise ValueError(f'changed {key} in control')
        for phase in ('carry','brake','approach'):
            if changed['log'].get(phase)!=ramp['log'].get(phase):
                raise ValueError('before-settle state differs')
    result = {}
    for place in (*LAYOUTS,'all'):
        changes = {}
        for j,design in enumerate(NAMES):
            diff = [(r['outcome']=='pass')-(c['outcome']=='pass')
                    for r,c in zip(main[j::3],control,strict=True)
                    if place=='all' or r['inputs']['layout']==place]
            changes[design] = dict(gains_over_control=diff.count(1), losses_to_control=diff.count(-1))
        result[place] = changes
    save(out/'control-pairs.json',result)


def cycle_report(folder, out):
    rows = read(folder)
    matched = pairs(rows)
    groups = summarize(rows)
    lines = ['# First attempts within the 16 mm disc', '', LABEL+'. Lower courses fixed. Each cell gives passes / attempts and the 95% Wilson interval in percent.', '',
             '|Design|Stack|Reach 1|Reach 2|Reach 3|Overall|','|---|---|---|---|---|---|']
    def result(name,k):
        r = groups[f'{name}/cycle/{k}']
        lo,hi = r['wilson95']
        return f"{r['ok']}/{r['n']} ({100*lo:.1f}–{100*hi:.1f})"
    for name in NAMES:
        lines.append('|'+NICE[name]+'|'+'|'.join(result(name,k) for k in (*LAYOUTS,'all'))+'|')
    lines.extend(['','## First failed stage','','Blocked descent means positive carrier height relative to the loaded reference after approach. Other lift misses count as failed engagement. A pre-unload seat miss takes precedence over a later snag. Separation counts every trial ending over 30 mm from the loaded relation, including poor seats.','',
                  '|Design|Lifted|Separated|Blocked descent|Failed engagement|Transport loss|Unseated before unload|Re-lift|Short withdrawal|Seat disturbed|',
                  '|---|---|---|---|---|---|---|---|---|---|'])
    for name in NAMES:
        r = groups[f'{name}/cycle/all']
        keys = ('blocked descent','failed engagement','transport loss','unseated before unload','re-lift','short withdrawal','seat disturbed')
        lines.append(f"|{NICE[name]}|{r['lifted']}|{r['released']}|"+'|'.join(str(r['outcomes'].get(k,0)) for k in keys)+'|')
    lines.extend(['','## Paired differences','','4B gains and losses count the same inputs against each control.','','|Control|Both passed|4B alone|Control alone|Neither|','|---|---|---|---|---|'])
    for name in NAMES[:2]:
        g = matched['all/'+name]
        lines.append('|'+NICE[name]+'|'+'|'.join(str(g.get(k,0)) for k in ('both','gain','loss','neither'))+'|')
    save(out/'paired.json',matched)
    (out/'CYCLES.md').write_text('\n'.join(lines)+'\n')


def capture(folder,out):
    rows = read(folder)
    if [(r['name'],r['inputs']) for r in rows] != list(jobs('maps')):
        raise ValueError('incomplete capture grid')
    fig,axes = plt.subplots(2,3, figsize=(12,8.9),layout='constrained')
    rates = {}
    for j,phase in enumerate(('pickup','release')):
        for i,name in enumerate(NAMES):
            ax = axes[j,i]
            subset = [r for r in rows if r['name']==name and r['inputs']['phase']==phase]
            key = 'pick' if j==0 else 'place'
            for r in (16,40):
                ax.add_patch(plt.Circle((0,0),r,fill=False,color='#788995',lw=1.1,ls='--'))
            for row in subset:
                p = row['inputs']
                ok = row['outcome']=='pass'
                ax.scatter(p.get(key+'_x_mm',0.),p.get(key+'_y_mm',0.),color='#008679' if ok else '#c24e24',
                           marker='o' if ok else 'x',s=23)
            rates[name+'/'+phase] = {r:sum(row['outcome']=='pass' for row in subset if row['inputs']['radius']==r) for r in RADII}
            ax.set(xlim=(-44,44), ylim=(-44,44), aspect='equal',xticks=range(-40,41,20),yticks=range(-40,41,20))
            ax.set_title(f"{NICE[name]}    /    {phase}    •    {rates[name+'/'+phase][16]}/16 on 16 mm ring",fontsize=11)
            ax.set_xlabel('X error (mm)')
            if not i:
                ax.set_ylabel('Y error (mm)')
            ax.spines[['right','top']].set_visible(False)
    fig.suptitle('Level entry and loaded release on a stack\nGreen dots passed   ·   Orange crosses failed   ·   '+LABEL,fontsize=14)
    fig.savefig(out/'capture.png',dpi=160)
    plt.close(fig)
    save(out/'ring-passes.json',rates)


def sensitivity(root, out):
    controls = read(root/'control')
    main = read(root/'confirm')
    groups = {name:main[j::3] for j,name in enumerate(NAMES)}
    groups['ramp-settle'] = controls
    # Cutoffs are midranges or magnitudes, chosen for interpretation.
    factors = [
        ('Friction',lambda r:r['mu'],.35),
        ('Initial radius (mm)',lambda r:np.hypot(r['pick_x_mm'],r['pick_y_mm']),12),
        ('Placement radius (mm)',lambda r:np.hypot(r['place_x_mm'],r['place_y_mm']),12),
        ('Initial absolute yaw (deg)',lambda r:abs(r['pick_yaw_deg']),2.5),
        ('Initial tilt magnitude (deg)',lambda r:np.hypot(r['pick_roll_deg'],r['pick_pitch_deg']),4),
        ('Start height error (mm)',lambda r:r['pick_z_mm'],0),
        ('Destination height error (mm)',lambda r:r['place_z_mm'],0),
        ('Fork offset (mm)',lambda r:r['tolerance_mm'],0),
        ('XY stiffness (N/m)',lambda r:r['tracking'],.4),
        ('Transport acceleration (m/s²)',lambda r:r['accel_m_s2'],1.25),
        ('Placement duration scale',lambda r:r['duration'],1),
        ('Unload command (mm)',lambda r:r['unload'],4),
    ]
    lines = ['# Sensitivity of complete cycles', '', LABEL+'. For each factor the same trials are split below the cutoff and at or above it. Each entry gives successes in the lower group / successes in the upper group. The N column gives the corresponding denominators. The factors vary together. These are descriptive comparisons, with no claim of causality.', '',
             '|Factor|Cutoff|N|Flat|Ramp|4B|Ramp with settling|','|---|---|---|---|---|---|---|']
    for name,fn,cut in factors:
        def split(group, successes):
            counts = [0,0]
            for row in group:
                if not successes or row['outcome']=='pass':
                    counts[int(fn(row['inputs'])>=cut)] += 1
            return f'{counts[0]} / {counts[1]}'
        totals = split(controls,False)
        values = '|'.join(split(group,True) for group in groups.values())
        lines.append(f'|{name}|{cut}|{totals}|{values}|')
    (out/'SENSITIVITY.md').write_text('\n'.join(lines)+'\n')


def grid_report(root, out):
    grids = {k:json.loads((root/k/'grid.json').read_text()) for k in ('stock','g4','g4b')}
    independent = json.loads((root/'stack-only/grid.json').read_text())
    if independent['settings']['placements'] != ['full']:
        raise ValueError('expected independent full-seat run')
    for a,b in [(independent,grids['g4b']), (independent['corner'],grids['g4b']['corner'])]:
        if a['placements']['full']['cells'] != b['placements']['full']['cells']:
            raise ValueError('4B stack-only run and four-placement run disagree')
    baseline = grids['stock']['z_quarters']['full']
    floor = baseline-max(baseline,0)*.05
    lines = ['# Allround stack Z', '', LABEL+'. The allround comparison uses the full seat across two lower bricks. Z is the equal mean of nominal and corner stack scores, with cells within 16 mm weighted by area. The three reaches are reported separately.',
             '',f'The stack cutoff is {floor:.6f} (95% of stock). The absolute target is 1.',
             '', '|Design|Nominal|Corner|Stack Z|Relative change|Stack decision|','|---|---|---|---|---|---|']
    for name,g in grids.items():
        z = g['z_quarters']['full']
        a,b = [release['placements']['full']['rings']['16']['Z'] for release in (g,g['corner'])]
        if round((a+b)/2,4)!=z:
            raise ValueError('stack score disagrees with release maps')
        verdict = decision(grids['stock'],g) if name!='stock' else 'baseline'
        change = f'{(z-baseline)/baseline:+.2%}' if baseline>0 else f'{z-baseline:+.4f}'
        lines.append(f'|{name}|{a:.4f}|{b:.4f}|{z:.4f}|{change}|{verdict}|')
    lines.extend(['','## Original four-placement diagnostic','','The original rule applied the 5% limit to each positive score and disallowed any decline from a nonpositive score. Only the stack table above governs the allround decision.','','|Design|Overall Z|Stack|Reach 1|Reach 2|Reach 3|Original rule|','|---|---|---|---|---|---|---|'])
    stats = {}
    scores = {}
    for name,g in grids.items():
        if g['settings'] != grids['stock']['settings'] or set(g['z_quarters'])!=set(PLACES):
            raise ValueError('incompatible grid')
        z = scores[name] = [g['z'], *(g['z_quarters'][p] for p in PLACES)]
        verdict = decision(grids['stock'],g) if name!='stock' else 'baseline'
        original = four_placement_decision(grids['stock'],g) if name!='stock' else 'baseline'
        stats[name] = dict(stack_z=z[1], decision=verdict, original_decision=original,
                           four_placement_z=z[0], placements=g['z_quarters'], seconds=g['seconds'], drops=g['drops'])
        lines.append('|'+name+'|'+'|'.join(f'{v:.4f}' for v in z)+'|'+original+'|')
    lines.extend(['','## Relative change from stock','','Positive baseline values show percent change. Nonpositive ones show the signed absolute Z change.','','|Design|Overall|Stack|Reach 1|Reach 2|Reach 3|','|---|---|---|---|---|---|'])
    for k in ('g4','g4b'):
        changes = [f'{(b-a)/a:+.2%}' if a>0 else f'{b-a:+.4f}' for a,b in zip(scores['stock'], scores[k])]
        lines.append('|'+k+'|'+'|'.join(changes)+'|')
    lines.extend(['','## Release maps','','S and J are seated and jammed areas in fine cells. Wrong valley and fell contribute zero to Z. Links open individual capture maps.','',
                  '|Design|Release|Placement|S / N|Seated|J / N|Jammed|Z|Green radius (mm)|','|---|---|---|---|---|---|---|---|---|'])
    for name,g in grids.items():
        for release,record,suffix in [('Nominal',g,''),('Corner',g['corner'],'-corner')]:
            for p in PLACES:
                a = record['placements'][p]
                ring = a['rings']['16']
                n, seated, jam = ring['N'],ring['S'],ring['J']
                link = f'[{TITLES[p]}]({name}/map-{p}{suffix}.png)'
                lines.append(f"|{name}|{release}|{link}|{seated}/{n}|{seated/n:.1%}|{jam}/{n}|{jam/n:.1%}|{ring['Z']:.4f}|{a['green_mm']:.2f}|")
    save(out/'stacking.json',stats)
    (out/'STACKING.md').write_text('\n'.join(lines)+'\n')


if __name__ == '__main__':
    out = directory('analysis')
    start = time.monotonic()
    for mode in sys.argv[1:]:
        if mode=='grid':
            grid_report(HERE/'results',out)
        elif mode=='control':
            control_report(HERE/'results',out)
            sensitivity(HERE/'results',out)
        elif mode=='maps':
            capture(HERE/'results/maps',out)
        elif mode=='confirm':
            cycle_report(HERE/'results/confirm',out)
        else:
            raise ValueError(mode)
    save(out/'time.json',dict(seconds=time.monotonic()-start))
