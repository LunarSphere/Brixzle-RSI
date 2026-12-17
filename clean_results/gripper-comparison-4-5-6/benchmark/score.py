"""Cross-check the actual files, pair input rows, and separate seating from recovery."""
from collections import Counter
import hashlib
import json
import math
from pathlib import Path

from .cases import interval
from .project import project_path

ROOT = Path(__file__).resolve().parents[1]


def read(rel):
    return json.loads((ROOT / rel).read_text())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def classify(n, trial):
    record = trial['native']
    final = trial['result'] == 'clear'
    if not final:
        return False, False, False
    if n == 4:
        settled = record['log']['settle']
        return True, True, settled['seat_mm'] <= 1.5 and settled['angle_deg'] <= 2
    if n == 5:
        pick = record['pickup']
        first = not pick['back_offs'] and pick['landings'] == 1 and record['place']['tries'] == 1
        *err, ang = record['place']['before']
    elif n == 6:
        first = record['tries'] == 1
        err, ang = record['pre_unload_mm'], record['pre_unload_deg']
    else:
        raise ValueError(n)
    return True, first, math.hypot(*err) <= 1.5 and ang <= 2


def matched():
    paired = {}
    summary = {}
    for n in (4, 5, 6):
        summary[n] = {}
        for panel in ('holdout', 'boundary'):
            doc = read(f'results/g{n}-{panel}.json')
            for k, h in doc['source_sha256'].items():
                assert h == digest(ROOT.parent/f'gripper-allround-{n}'/k), k
            rows = doc['trials']
            inputs = [t['inputs'] for t in rows]
            assert paired.setdefault(panel, inputs) == inputs
            counts = Counter(t['result'] for t in rows)
            flags = [classify(n,t) for t in rows]
            final, first, strict = map(sum, zip(*flags))
            assert final == doc['ok']
            groups = {layout:[i for i,x in enumerate(inputs) if x['layout']==layout]
                      for layout in dict.fromkeys(x['layout'] for x in inputs)}
            strict_by_layout = {k:sum(flags[i][2] for i in ix) for k,ix in groups.items()}
            summary[n][panel] = dict(n=len(rows),seed=doc['seed'],final=final,
                                     final_first=first,strict=strict,strict_first=sum(a and b for _,a,b in flags),
                                     final_wilson95=interval(final,len(rows)),
                                     strict_wilson95=interval(strict,len(rows)),
                                     strict_by_layout=strict_by_layout,terminal=counts)
    return summary


def evidence():
    matched_rows = {}
    for n in (1,4,5,6):
        project = read(f'validation/g{n}-project.json')
        assert project['sha256'] == digest(project_path(n))
        for p in project['plates']:
            if 'g' in p:
                assert 0 <= p['support_g'] < p['g']
        for variant in ('carry','eased'):
            tr = read(f'results/g{n}-{variant}.json')
            rows = [r['inputs'] for r in tr['rows']]
            assert sum(r['ok'] for r in tr['rows']) == tr['ok']
            assert matched_rows.setdefault('transport', rows) == rows
    return dict(label='simulated, uncalibrated contact',profiles_paired=True,cycles=matched())


if __name__ == '__main__':
    print(json.dumps(evidence(),indent=2,allow_nan=False))
