"""Cross the G4 ramp commands onto 4B hardware at two diagnostic rings."""
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import gzip
import json
import time

from study4b import HERE, directory, save
from cycles4b import jobs, trial, DT


def probes():
    for name,row in jobs('maps'):
        if name=='4b' and row['radius']=={'release':5,'pickup':16}[row['phase']]:
            yield name,dict(row, stage='original-commands')
            yield name,row


if __name__=='__main__':
    out = directory('isolate')
    t = time.monotonic()
    with gzip.open(HERE/'results/maps/rows.jsonl.gz','rt') as stream:
        archived = {(r['name'], r['inputs']['phase'], r['inputs']['radius'], r['inputs']['i']):r
                    for r in map(json.loads,stream)}
    counts = Counter()
    cases = list(probes())
    with ProcessPoolExecutor(2) as pool, gzip.open(out/'rows.jsonl.gz','wt') as stream:
        for row,(_,p) in zip(pool.map(trial,cases[::2]), cases[1::2],strict=True):
            key = (p['phase'],p['radius'],p['i'])
            original = archived[('g4-ramp', *key)]
            changed = archived[('4b', *key)]
            assert row['config']==original['config'] and row['inputs']|{'stage':'maps'}==p
            for design,result in [('G4 ramp',original),('4B original commands',row),('4B revised commands',changed)]:
                counts[p['phase']+'/'+design] += result['outcome']=='pass'
            print(json.dumps(row,allow_nan=False),file=stream)
    summary = dict(label='simulated, uncalibrated contact',dt=DT, selection='16 bearings, pickup 16 mm and release 5 mm',
                   passes=counts, seconds=time.monotonic()-t)
    save(out/'summary.json',summary)
    print(summary)
