import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
import pytest
import trimesh
import g4_cad as c

def test_four_piece_fork():
    for v in c.GRADES:
        air = c.airborne(v)
        assert sum(k for s,k in air.values()) == 4
        assert all(len(s.Solids())==1 and s.isValid() for s,k in air.values())
        if v == c.FINAL:
            assert 3 < sum(s.Volume()*k*.00124 for s,k in air.values())+.3 < 5.01
    with pytest.raises(ValueError):
        c.airborne("bad")

def test_carry_and_stroke():
    b=c.brick()
    assert len(b.Solids())==1 and 19000 < b.Volume() < 19883
    for dx,dz in [(0,0),(0,-4),(-3,-4),(-6.4,-4),(-6.4,6)]:
        for s in c.air_parts():
            part=s.translate((dx,0,dz))
            assert part.intersect(b).Volume()<.001
            assert part.intersect(c.stock().translate((0,0,-11))).Volume()<.001

def test_manufacturing():
    import json
    import zipfile
    with zipfile.ZipFile(c.HERE/'print/gripper4.3mf') as z:
        p=json.loads(z.read('Metadata/project_settings.config'))
        assert 'X2D' in p['printer_settings_id']
        assert '0.4' in p['printer_settings_id']
        assert z.read('Metadata/model_settings.config').count(b'<model_instance>')==16
    for path in (c.HERE/'print/stls').glob('*.stl'):
        m=trimesh.load(path)
        assert m.is_volume and abs(m.bounds[0,2])<1e-4

def test_clipped_wings():
    import g4_sim as sim
    pieces=sim.wings()
    assert len(pieces)>111
    for v in pieces:
        for peak in c.PEAKS:
            assert max(abs(v[:,1]))<=22.601 or v[:,0].min()>=peak-2.801 or v[:,0].max()<=peak-9.999

def test_mass_before_initial_conditions():
    import g4_probes as probes
    import mujoco
    import numpy as np
    m=mujoco.MjModel.from_xml_string('<mujoco><worldbody><body><freejoint/><geom type="sphere" size=".05"/></body></worldbody></mujoco>')
    m0=m.body_mass.copy()
    probes.scale_before_start((m,{'bodies':[1]},None,None,0,[]),1.05)
    assert np.allclose(m.body_mass,m0*1.05)
    with pytest.raises(ValueError):
        probes.scale_before_start((m,{'bodies':[1]},None,None,0,[]),0)
