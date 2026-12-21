"""Bench design screen, isolated X2D export, and toolpath accounting."""
from contextlib import contextmanager
from dataclasses import dataclass, asdict
from itertools import product
import json
import math
from pathlib import Path
import subprocess
import sys
import time
from unittest.mock import patch

from study4b import C, G4, FUNNEL, KEYED, geometry, directory, save
from brixzle.families import builders
from saddles import saddle, NAMES
from benchmark.project import inspect_project, gcode_report


@dataclass(frozen=True)
class Fork:
    width: float = 1.6
    height: float = 2.2
    tip: float = 24.8
    stroke: float = 6.4
    slope: float = .32


CHOICE = Fork()


def evaluate(f, slot=FUNNEL):
    if not (1.2 <= f.width <= 2.4 and 1.6 <= f.height <= 2.6 and slot.inner <= f.tip < 28
            and 0 <= f.slope <= .5 and 0 < f.stroke < slot.rear):
        raise ValueError('infeasible fork dimensions')
    left, right = slot.offsets(f.tip)
    # Same shock proxy, E discount and worst section as G4's mechanics note.
    h = (f.height-.15)*math.cos(math.radians(40))
    b = f.width-.15
    return dict(**asdict(f), x_mm=min(f.stroke+right, -left-f.stroke)-f.width/2,
                y_root_mm=f.tip-slot.inner, land_mm=28-f.tip,
                front_margin_mm=slot.ledge-slot.flare-f.width/2,
                vertical_reserve_mm=min(4-(slot.ledge-f.width/2), 9-f.height-f.width/2-4),
                shock_MPa=1.5*6*.72*6/(b*h*h),
                static_tip_mm=4*.24*6**3/(1800*b*h**3),
                ramp_drop_mm=f.stroke*f.slope)


def screen():
    # Independent feasibility bounds before combining the receiver and wing.
    return dict(label='predicted, quasi-static 2D', reference=evaluate(Fork(1.8,2,24.4,6.4,0), KEYED),
                funnel=[dict(slot=asdict(slot), **evaluate(Fork(1.8,2,24.4,6.4,0),slot))
                        for slot in (KEYED, FUNNEL)],
                gravity=[dict(slope=m, mu=mu, net_N=.035*(m-mu)/math.sqrt(1+m*m),
                              drop_mm=6.4*m) for m,mu in product((0,.24,.32,.4,.5),(.2,.35,.5))],
                floating=[dict(length_mm=L, thickness_mm=t, force_at_1mm_N=1800*2*t**3/(4*L**3),
                               strain_at_1mm=1.5*t/L**2)
                          for L,t in product((15,25,35),(.8,1.2))],
                pocket=[dict(depth_mm=h, remaining_skin_mm=2-h,
                             unload_margin_mm=3-(2.8-.9)-h) for h in (.4,.8,1.2)],
                joint=[evaluate(Fork(*params)) for params in product(
                    (1.4,1.6,1.8,2), (1.8,2,2.2,2.4), (24.2,24.8,25), (5.8,6.4,7))],
                selected=evaluate(CHOICE))


@contextmanager
def fork(f):
    # Keep G4's original caches keyed separately from each fork variant.
    name = f'4b-{f.width}-{f.height}-{f.tip}'
    grade = (f.width, f.height, *C.GRADES['balanced'][2:])
    with patch.dict(C.GRADES, {name: grade}), patch.object(C,'FINAL',name), patch.object(C,'TIP',f.tip):
        yield name


def brick():
    fam = geometry(FUNNEL)
    return builders.solid(fam, fam.defaults, 'A')


def export(out):
    for label in ['gripper','brick','station','print/stls']:
        (out/label).mkdir(parents=True)
    raw = C.M.write

    def modified(path, parts, plates):
        parts = parts.copy()
        _, _, params = parts.pop('saddle')
        rows = []
        for sign in (1,-1):
            name = NAMES[sign]
            obj = saddle(sign, CHOICE.slope)
            parts[name] = C.lay(obj), 2, params
            obj.exportStep(str(out/'station'/f'{name}-x2.step'))
            C.lay(obj).export(out/'station'/f'{name}-x2.stl')
            for _ in range(2):
                rows.append((name,52+50*len(rows),128,0))
        plates[4] = ('05 Handed ramps PLA',rows)
        # Gauge the inner throat width, spine tab opening and screw bore.
        gauge = C.box(-21,-7,21,7).difference(C.box(-13,0,-13+FUNNEL.rear-FUNNEL.ledge,8))
        gauge = gauge.difference(C.box(0,-1,7.8,2.1)).difference(C.Point(15,0).buffer(1.15,32))
        obj = C.extr(gauge,1.8)
        parts['fit-gauge'] = C.lay(obj),1,parts['fit-gauge'][2]
        obj.exportStep(str(out/'print/stls/fit-gauge-x1.step'))
        C.lay(obj).export(out/'print/stls/fit-gauge-x1.stl')
        raw(path,parts,plates)

    path = out/'gripper4b.3mf'
    with fork(CHOICE) as grade, patch.object(C,'HERE',out), patch.object(C,'brick',brick), patch.object(C.M,'write',modified):
        C.create(grade,path)
    # The G4 generator exports its flat saddles before the 3MF override.
    for p in (out/'station').glob('saddle-x4.*'):
        p.rename(out/p.name)
    for folder in ('brick','station','gripper','print/stls'):
        for p in (out/folder).glob('*.step'):
            p.write_text(''.join(line.rstrip()+'\n' for line in p.read_text().splitlines()))
    return path


def slice_project(path):
    out = directory('slice')
    audit = inspect_project(path)
    t = time.monotonic()
    with (out/'cli.log').open('w') as log:
        subprocess.run([sys.executable, str(G4.parent/'gripper-comparison-4-5-6/benchmark/slice_locked.py'),
                        '--slice','0','--outputdir',str(out),'--export-3mf','sliced.3mf',str(path.resolve())],
                       stdout=log,stderr=subprocess.STDOUT,check=True)
    result = json.loads((out/'result.json').read_text())
    assert result['return_code'] == 0 and len(result['sliced_plates']) == 6
    for s in result['sliced_plates']:
        plate = audit['plates'][s['id']-1]
        gcode_report(out,plate,s)
        assert all(p['watertight'] and p['islands']==1 for p in plate['objects'])
    air, load = audit['plates'][:2]
    stock = C.trimesh.load(G4.parent.parent/'22-allround/fable_allround-A.stl')
    assembled = air['g']+.2+.1
    obj = load['objects'][0]
    audit.update(seconds=time.monotonic()-t, source=str(path), hardware_g=.2, adhesive_g=.1,
                 assembled_g=assembled, brick_g=obj['g_by_extrusion'], deck_g=2.7,
                 payload_g=assembled+obj['g_by_extrusion']+2.7,
                 delta_solid_g=(obj['volume_mm3']-stock.volume)*.00124)
    save(out/'audit.json',audit)
    print(audit['assembled_g'],audit['payload_g'])


if __name__ == '__main__':
    if len(sys.argv) == 2:
        slice_project(Path(sys.argv[1]))
    else:
        out = directory('build')
        start = time.monotonic()
        save(out/'screen.json',screen())
        path = export(out)
        save(out/'build.json',dict(seconds=time.monotonic()-start, project=inspect_project(path)))
