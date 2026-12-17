"""Run from this checkout with .venv/bin/python -m pytest clean_results/gripper-allround-5."""
import math
import pytest
import g5_design as D


def test_leaf_and_stop():
    p = D.Params()
    closed, opened = [D.flex(p, a) for a in (0, p.open_deg)]
    assert 0 < opened['force_N'] < closed['force_N']
    assert closed['strain'] < 0.008
    assert 0.25 < closed['torque_Nmm'] < .5
    assert 0.003 < closed['k_N_mm'] < .008
    assert math.isclose(closed['delta_mm'] - opened['delta_mm'], 2 * math.hypot(p.tie_y, p.tie_z) * math.sin(math.radians(15)))
    assert D.arm_profile(p).is_valid and len(D.arm_profile(p).interiors) == 3
    for angle in (0, 10, 20, 30):
        assert D.leaf_clearance(p, angle) >= -1e-4
    with pytest.raises(ValueError):
        D.Params(leaf_t=0)


def test_airborne():
    p = D.Params()
    assert D.mass_table(p)['total'] + 2.7 < 40
    for s, _ in D.printed_parts(p).values():
        assert s.isValid() and len(s.Solids()) == 1 and D.to_mesh(s).is_volume
    assert abs(D.combined_com(p)[0]) < 1


def test_hub_sweep():
    p=D.Params()
    for a in range(31):
        y,z=D.G._r(p.tie_y,p.tie_z,a)
        assert D.hub(p).distance(D.Point(y,z)) > 1.12


def test_print_summary_matches_cad_and_project():
    import hashlib
    import json
    import zipfile
    from collections import Counter
    from xml.etree import ElementTree as ET

    path=D.HERE/'print'/'gripper5.3mf'
    data=json.loads((path.parent/'slice-summary.json').read_text())
    assert hashlib.sha256(path.read_bytes()).hexdigest()==data['project_sha256']
    cad=json.loads(path.with_suffix('.json').read_text())
    names=Counter(p['name'] for plate in data['plates'] for p in plate['parts'])
    assert names==Counter({k:v['count'] for k,v in cad['parts'].items()})
    with zipfile.ZipFile(path) as z:
        assert z.testzip() is None
        settings=json.loads(z.read("Metadata/project_settings.config"))
        assert settings['printer_settings_id']=='Bambu Lab X2D 0.4 nozzle'
        assert settings['filament_type']==['PLA']
        assert float(settings['layer_height'])==.2
        objects=ET.fromstring(z.read("Metadata/model_settings.config"))
        assert len(objects.findall('plate'))==5
        assert len(objects.findall('object'))==sum(names.values())
    assert all(plate['support_s']==0 for plate in data['plates'])
    leaves=[d for d in data['plates'][0]['parts'] if d['name']=='leaf']
    assert len(leaves)==2 and all(d['layers']==3 for d in leaves)
    assert all(k in names for k in D.printed_parts(D.Params()))


def test_preserved_cycle_and_no_spring_counterexample():
    import gzip
    import json
    report=json.loads((D.HERE/'results'/'validation.json').read_text())
    assert len(report['trials'])==20
    assert report['all']['cycle']['k']==sum(row['complete'] for row in report['trials'])
    assert len({r['input']['layout'] for r in report['trials']})==5
    for row in report['trials']+report['controls']:
        with gzip.open(D.HERE/'results'/'cycles'/row['log'],'rt') as f:
            trace=json.load(f)
        if row['complete']:
            assert row['pickup']['lifted_mm']>100 and row['place']['away_mm']>100
            assert row['place']['outcome']=='seated'
            assert {frame['phase'] for seq in trace['frames'] for frame in seq}>={'land','rest','climb','brake','accelerate','descend','unload'}
    assert not next(r for r in report['controls'] if r['stiffness']==0)['complete']
    assert not next(r for r in report['controls'] if r['stiffness']==2)['complete']


def test_actual_fit_window():
    import json
    rows=json.loads((D.HERE/'results'/'fit.json').read_text())['sweep']
    assert any('under' in label for row in rows if row['sink']==-6 for label in row['volumes_mm3'])
    for row in rows:
        if row['sink']>=-4:
            assert all(label.endswith('adjacentY') for label in row['volumes_mm3'])
    assert all(m.is_volume for m in D.leaves(D.Params(),0))
