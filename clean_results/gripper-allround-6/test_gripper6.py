"""Run from the repository root via .venv/bin/python -m pytest clean_results/gripper-allround-6."""
import sys
from pathlib import Path
import pytest
import numpy as np
sys.path.insert(0, str(Path(__file__).parent))
import g6_design as D


def test_lock_and_mass():
    p = D.Params()
    m = D.mass_table(p)
    assert m['total'] + 2.7 < 40
    assert m['gripper'] <= 10
    moment = D.balance(p)
    assert moment['opening_g_mm'] > 8
    assert moment['opening_at_stop_g_mm'] > 5
    assert moment['lock_g_mm'] > 4*moment['opening_g_mm']
    assert np.linalg.norm(D.combined_com(p)[:2]) < .5
    assert not any('nut' in n for n in m['parts'] if "M2" not in n)


def test_clearance():
    p = D.Params()
    assert D.brick_top_z(p) < -30
    for deg in [0, 15, 30]:
        assert D.drone_clearance(p, deg) > 1.1


def test_bad_thickness():
    with pytest.raises(ValueError):
        D.Params(arm_t=.9)


def test_gravity_release():
    import g6_sim as sim
    from g6_review import cases
    row = next(cases(n=1,radius=0))
    for k in row:
        if k.endswith(('_mm','_deg')):
            row[k] = 0.
    r=sim.cycle(row)
    assert r['pickup'] and r['transport'] and r['cycle'], r


def test_print_groups():
    import g6_print as gp
    parts,plates=gp.build('balanced',ground=False)
    assert sum(k for _,k,_ in parts.values()) == 8
    assert len(plates)==1
    assert all(m.is_volume for m,_,_ in parts.values())


def test_guide_gap():
    p=D.Params()
    assert D.arm_pieces(p)[1].bounds[0]-28 <= 2.5


def test_aggregate():
    from g6_slice import masses
    assert masses({'objects':[{'name':'arm','g_by_extrusion':2},{'name':'arm','g_by_extrusion':4}]})=={'arm':3}


def test_summary_denominators():
    from g6_run import totals
    summary=totals([dict(inputs=dict(layout='stack'),pickup=True,transport=False,seat=False,release=False,withdraw=False,cycle=False,failure='lost transport')])
    assert summary['stack']['pickup']['ok']==1
    assert summary['stack']['cycle']['ok']==0


def test_screen_declares_unknowns():
    import g6_review
    row=next(g6_review.cases())
    screen=g6_review.trial(row)
    assert screen['cycle'] is None and 'capture' in screen
    row['pick_x_mm']=50.
    assert not g6_review.trial(row)['capture']


def test_renderer():
    import g6_media as render
    assert len(render.components()) >= 15


def test_arc_segments():
    from g6_inspect import segments
    rows=list(segments(['; Z_HEIGHT: 0.20','; start printing object, unique label id: 102','G1 X1 Y0','G3 X0 Y1 I-1 J0 E1']))
    assert len(rows)==1 and len(rows[0][-1])>5
    assert abs(np.linalg.norm(rows[0][-1][4])-1)<1e-6


def test_release_mesh_and_stock():
    import g6_review as g
    import trimesh
    import json
    doc=json.loads((g.HERE/'results'/'clearances.json').read_text())
    useful=[r for r in doc['rows'] if r['sink'] in (2.,3.5)]
    assert len(useful)>=10
    assert max(max(a[k] for k in ('lower_mm3','brick_mm3','own_mm3','end_mm3')) for a in useful)<1e-4
    assert all(a['side_mm3']>1 for a in useful if a['P']==a['M']==0)
    meshes = [* (g.HERE / 'gripper').glob('*.stl'), * (g.HERE / 'station').glob('*.stl')]
    assert len(meshes) == 10
    assert all(trimesh.load(f).is_volume for f in meshes)
    assert sum(m[0] for m in D.body_props(D.Params()).values()) == pytest.approx(7.37,abs=.01)


def test_contact_audit():
    from g6_charts import summary
    d=summary()
    assert d['attempts']==50 and d['no_lift']==1 and d['jammed_after_release']==5


def test_sum_contact_force():
    from g6_reaction import force_on
    import numpy as np
    assert np.allclose(force_on(1, 2, [0, 0, 1.], {1}), [0, 0, -1])
    assert np.allclose(force_on(1, 2, [0, 0, 1.], {2}), [0, 0, 1])
    assert np.allclose(force_on(1, 2, [0, 0, 1.], {1, 2}), [0, 0, 0])
