import pytest
import numpy as np
from study4b import decision, four_placement_decision, geometry, STOCK, KEYED, FUNNEL, PLACES


def record(score):
    return dict(z=score, z_quarters=dict.fromkeys(PLACES, score))


def test_allround_uses_only_the_stack_for_acceptance():
    baseline = record(.9)
    candidate = record(-.2)
    candidate['z_quarters']['full'] = .91
    assert decision(baseline, candidate) == 'preferred'
    assert four_placement_decision(baseline, candidate) == 'reject'
    candidate['z_quarters']['full'] = .855
    assert decision(baseline, candidate) == 'benefit required'
    candidate['z_quarters']['full'] = .854
    assert decision(baseline, candidate) == 'reject'


def test_weakest_placement_can_veto_mean():
    baseline = record(.90)
    candidate = record(.90)
    candidate['z_quarters']['full'] = .8549
    assert four_placement_decision(baseline, candidate) == 'reject'
    candidate['z_quarters']['full'] = .855
    assert four_placement_decision(baseline, candidate) == 'benefit required'
    baseline['z_quarters']['full'] = -.2
    candidate['z_quarters']['full'] = -.2001
    assert four_placement_decision(baseline, candidate) == 'reject'
    with pytest.raises(ValueError):
        decision(baseline, record(float('nan')))


def test_cut_changes_both_collision_and_mass():
    from brixzle.families.builders import sim_bodies
    from scipy.spatial import ConvexHull
    bodies = [sim_bodies(geometry(spec), STOCK.defaults, 'A') for spec in (None, KEYED, FUNNEL)]
    volumes = [sum(ConvexHull(q).volume for q in b.collision) for b in bodies]
    assert volumes[0] > volumes[1] > volumes[2]
    assert bodies[0].mass_g > bodies[1].mass_g > bodies[2].mass_g
    for b in bodies:
        assert b.mesh.is_volume
        assert np.allclose(b.mesh.bounds, bodies[0].mesh.bounds)

def test_fork_and_bearing():
    from build4b import fork, evaluate, CHOICE
    from study4b import C
    assert evaluate(CHOICE)['x_mm'] > 2.7
    assert evaluate(CHOICE)['y_root_mm'] > 1.8
    with fork(CHOICE):
        assert C.airborne(C.FINAL)['fork'][0].isValid()
        assert C.GRADES[C.FINAL][0] == CHOICE.width
    assert C.FINAL == 'balanced'


def test_cycles_are_matched():
    from cycles4b import jobs
    rows = list(jobs('confirm', 3))
    assert len(rows) == 36
    for i in range(0, len(rows), 3):
        a, b, c = rows[i:i+3]
        assert a[1] == b[1] == c[1]
        assert a[1]['unload'] != 4
        assert 0 < np.hypot(a[1]['pick_x_mm'], a[1]['pick_y_mm']) <= 16
        assert 0 < np.hypot(a[1]['place_x_mm'], a[1]['place_y_mm']) <= 16


def test_sliced_project_and_mixed_stacks():
    from audit4b import project, mixed
    assert project()['plates'] == 6
    result = mixed()
    assert max(result['seat_mm3'].values()) < .001
    assert result['side_mm3'] > 0
    assert max(result['stroke_mm3'].values()) < .001


def test_incomplete_panel_cannot_be_ranked():
    from report4b import pairs
    with pytest.raises(ValueError):
        pairs([])
    with pytest.raises(ValueError):
        pairs([dict(name='4b', inputs=dict(layout='stack', i=0), outcome='pass')]*1200)


def test_slot_removed_volume_matches_collision():
    from study4b import S, collision
    from scipy.spatial import ConvexHull
    from brixzle.families import builders
    original = sum(ConvexHull(v).volume for v in STOCK.geometry.collision(STOCK.defaults,'A'))
    for spec in (KEYED, FUNNEL):
        shape = builders.solid(geometry(spec),STOCK.defaults,'A')
        removed = original - sum(ConvexHull(q).volume for q in collision(spec, STOCK.defaults, 'A'))
        assert removed == pytest.approx(builders.solid(STOCK,STOCK.defaults,'A').Volume()-shape.Volume(),abs=.01)
    assert len(collision(KEYED, STOCK.defaults,'A')) == len(S.wings())


def test_isolation_swaps_commands_without_changing_hardware():
    from isolate4b import probes
    rows = list(probes())
    assert len(rows) == 64
    for a,b in zip(rows[::2],rows[1::2]):
        assert a[0] == b[0] == '4b'
        assert a[1] | {'stage': 'maps'} == b[1]
        assert a[1]['stage'] != b[1]['stage']


def test_control_reuses_ramp_and_exact_confirm_inputs():
    from control4b import panel
    from cycles4b import jobs
    assert list(panel()) == [job for job in jobs('confirm') if job[0]=='g4-ramp']
