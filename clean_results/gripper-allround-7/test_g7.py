"""Stationless G7 regression checks. Run with pytest from the repo root."""
import numpy as np
import pytest

import g7


def test_flat_foot_support_and_sim_agree():
    b = g7.body()
    assert b.mesh.is_volume and b.mesh.body_count == 1
    assert b.mesh.bounds[0, 2] == pytest.approx(g7.FLOOR)
    points = np.vstack(b.collision)
    assert points[:, 2].min() == pytest.approx(g7.FLOOR)
    feet = points[points[:, 2] < g7.FLOOR + .001]
    for x in (-38, 20):
        foot = feet[np.abs(feet[:, 0] - x) < 8]
        assert foot[:, 1].min() < -5 and foot[:, 1].max() > 5
    assert g7.solid(g7.S.P, 'A').isValid()


def test_airborne_parts_only():
    parts = g7.airborne()
    assert 'fork' in parts and 'guide' in parts
    for shape, qty in parts.values():
        assert qty > 0 and shape.isValid() and len(shape.Solids()) == 1
    assert sum(s.Volume() * n for s, n in parts.values()) * .00126 + .3 < 5


def test_centre_cycle_requires_isolation():
    import cycle7
    result = cycle7.trial(cycle7.level())
    assert result['outcome'] == 'pass'
    assert not result['forbidden']
    assert result['air_gap_mm'] > 0
    assert result['pickup']['ok']
    assert result['log']['withdraw']['seat_mm'] <= 1.5


def test_swivel_only_during_pickup():
    import cycle7
    # A held yaw error puts the far pair outside the slots.
    result = cycle7.trial(dict(cycle7.level(), pick_yaw_deg=4., phase='pickup'),
                          yaw_scale=.001)
    assert result['pickup']['ok']
    assert not result['forbidden']


def test_exported_parts_and_print_plates():
    from verify7 import audit
    result = audit()
    assert result['max_overlap_mm3'] < .001
    assert result['max_joint_overlap_mm3'] < .001
    assert result['plates'] == 2
    assert result['nearest_row_mm3'] > 0


def test_reverse_command_clears_caught_toe():
    from cycle7 import trial, SEED
    from evaluate7 import draws, CANDIDATES
    row = next(q for q in draws(SEED,100) if q['i'] == 2)
    r = trial(row, motion=CANDIDATES['soft'])
    assert r['reverse_force_N'] == .014
    assert r['outcome'] == 'pass'
    assert r['air_gap_mm'] > 0


def test_partial_lift_gets_real_backout():
    from cycle7 import trial, SEED
    from evaluate7 import draws
    row = next(q for q in draws(SEED+1,100) if q['i'] == 21)
    result = trial(row)
    assert result['outcome'] == 'proof rejection'
    assert not result['forbidden'] and result['air_gap_mm'] > 0
    assert result['backout']['withdrawal_mm'] > 80
    assert abs(result['backout']['brick_z_mm']) < 1


def test_final_panel_and_failed_retreat_are_counted():
    from evaluate7 import stats
    import gzip
    import json

    folder = g7.HERE/'results/confirm'
    with gzip.open(folder/'rows.jsonl.gz','rt') as stream:
        rows = list(map(json.loads,stream))
    assert [r['inputs']['i'] for r in rows] == list(range(100))
    assert all(r['inputs']['layout']=='stack' for r in rows)
    assert stats(rows) == json.loads((folder/'summary.json').read_text())['groups']['return']
    assert rows[27]['outcome'] == 'failed retreat'
    assert rows[27]['backout']['withdrawal_mm'] < 1
    assert all(r['air_gap_mm'] > 0 and not r['forbidden'] for r in rows)
    assert all(r['contacts'].keys() == {'fork','guide'} for r in rows if r['outcome']=='pass')
