"""Comparable endpoints plus each design's own vetoes. No pooling different protocols."""
from collections import Counter
import json
from .cases import interval, LAYOUTS
from .paired import panel
from .score import read, classify, digest
from .geometry import folder


def gates(n,t):
    final, first, strict = classify(n,t)
    x = t['native']
    native = x['complete' if n==5 else 'cycle']
    return dict(final=final, first_final=first, strict=strict, native=native,
                accepted=strict and native,first_accepted=first and strict and native)


def summary(n,rows):
    stats = {}
    by_trial = [gates(n,t) for t in rows]
    for k in by_trial[0]:
        nr = sum(x[k] for x in by_trial)
        stats[k] = dict(ok=nr, n=len(rows), wilson95=interval(nr,len(rows)))
    stats['terminal_counts'] = Counter(t['result'] for t in rows)
    stats['accepted_by_layout'] = {k:sum(g['accepted'] for t,g in zip(rows,by_trial) if t['inputs']['layout']==k)
                                   for k in LAYOUTS}
    return stats


def review():
    first = read('results/g6-qualify20.json')
    second = read('results/g6-qualify80.json')
    assert first['sim_sha256']==second['sim_sha256']==digest(folder(6)/'g6_sim.py')
    totals = first['trials'] + second['trials']
    assert len(totals)==500 and first['seed'] != second['seed']
    paired = {}
    for n in (4,5,6):
        data = ([x for x in first['trials'] if x['inputs']['i']<4] if n==6
                else read(f'results/g{n}-paired.json')['trials'])
        assert [x['inputs'] for x in data]==list(panel())
        paired[n] = summary(n,data)
    detailed = {}
    for layout in ['all',*LAYOUTS]:
        batch = [t for t in totals if layout=='all' or t['inputs']['layout']==layout]
        d = summary(6,batch)
        d['failure_counts'] = Counter(t['native']['failure'] for t in batch if not t['native']['cycle'])
        for k in ['pickup','first_pickup','transport','seat','release','withdraw']:
            nr = sum(t['native'].get(k,False) for t in batch)
            d[k] = dict(ok=nr,n=len(batch),wilson95=interval(nr,len(batch)))
        d['early_sink_over_5mm'] = sum(t['native']['max_early_sink_mm']>5 for t in batch)
        d['worst_early_sink_mm'] = max(t['native']['max_early_sink_mm'] for t in batch)
        d['max_shift_mm'] = max(t['native'].get('structure_shift_mm',0) for t in batch)
        detailed[layout]=d
    ev = read('results/g6-events.json')
    events = {}
    for wait in (.42,1.1):
        sub = [t for t in ev['trials'] if t['settle']==wait]
        events[wait] = dict(n=len(sub),native=sum(t['native']['cycle'] for t in sub),
                            first_seated=sum(t['events'].get('first',{}).get('seated',False) for t in sub),
                            both_seated=sum(t['events'].get('both',{}).get('seated',False) for t in sub),
                            early=sum(t['native']['failure']=='premature opening' for t in sub))
    return dict(label='simulated, uncalibrated contact',paired=paired,gravity=detailed,opening=events)


if __name__=='__main__':
    print(json.dumps(review(),indent=1,allow_nan=False))
