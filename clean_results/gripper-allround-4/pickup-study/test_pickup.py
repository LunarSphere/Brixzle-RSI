import math
from pathlib import Path
import sys
import pytest
sys.path.insert(0, str(Path(__file__).parent))
from pickup import samples, radial, exercise, Motion, load, replay


def test_radial():
    pts=list(radial(16,16))
    assert len(pts)==16
    assert all(abs(math.hypot(p["x"],p["y"])-16)<1e-8 for p in pts)
    assert pts[0]["x"]==16 and pts[0]["y"]==0
    with pytest.raises(ValueError):
        list(radial(-1,8))


def test_paired_controls():
    rows=list(samples(134,12))
    assert rows==list(samples(134,12))
    for p in rows:
        assert math.hypot(p["x"],p["y"])<=16
        assert max(abs(p[k]) for k in ("roll","pitch","yaw"))<=5
        assert .2<=p['mu']<=.5


def test_regression():
    rig=load()
    for ref in list(replay())[:2]:
        result=exercise(rig,ref[0],Motion())
        assert result["ok"]==ref[1]["pickup"]
        for name in ["approach","slide","lift"]:
            for a,b in zip(result[name][:3], ref[1]["log"][name]["carrier_mm"]):
                assert abs(a-b)<.03


def test_pilot_jobs():
    from study import pilot, evaluation
    pilot_jobs=list(pilot())
    assert len(set(k for k,*_ in pilot_jobs))>=4
    trial=list(evaluation(6))
    assert len(set(k for k,*_ in trial))>=5
    for key in ('normal','revised','control_noise'):
        assert [p for k,i,p,opt,dt in trial if k==key] == [p for k,i,p,opt,dt in trial if k=='normal']


def test_ramp():
    from pickup import ramp_parts, S
    import numpy as np
    raw=S.receiver()
    new=ramp_parts(.30)
    assert len(new)==len(raw)
    assert all(np.array_equal(a,b) for a,b in zip(ramp_parts(0),raw))
    changed=[(a,b) for a,b in zip(raw,new) if not np.array_equal(a,b)]
    assert len(changed)==4
    for a,b in changed:
        assert np.allclose(a[:,:2],b[:,:2])
        assert np.ptp(b[a[:,2]==a[:,2].max(),2])==pytest.approx(4.2)


def test_wedge():
    from saddles import saddle, C, install
    import numpy as np
    from pickup import ramp_parts,S
    sim=ramp_parts(.32)
    n=len(sim)-sum(len(C.rib_shapes(name)) for name,*_ in C.guides())
    for name,sign,base,mid,t in C.guides():
        n+=len(C.rib_shapes(name))
        if name!='saddle':
            continue
        part=saddle(sign)
        assert part.isValid() and len(part.Solids())==1
        assert abs(part.Volume()-C.station()['saddle'][0].Volume())<.01
        placed=install(part,sign,mid)
        for point in sim[n-1]:
            assert placed.isInside(tuple(point),1e-5)
        assert placed.intersect(C.station()['frame'][0]).Volume()<.001
    assert n==len(sim)


def test_tracking():
    from pickup import tracking
    from study import REVISED
    import numpy as np
    p=dict(x=12.,y=-10.)
    start=np.array([-6.4,0.])
    assert np.allclose(tracking(REVISED,p,start,'approach',.4),[.0012,-.004])
    assert np.allclose(tracking(REVISED,p,start,'slide',0),0)
    assert np.allclose(tracking(REVISED,p,np.zeros(2),'slide',.4),[.0048,-.004])


def test_guard_height():
    from clearance import seats
    old=seats(-6.4,0.)
    assert len(old)==4 and abs(max(old)+4.)<1.
    assert max(seats(0.,.32))-max(seats(-6.4,.32))==pytest.approx(-2.048,abs=.05)


def test_reference_struts():
    from struts import shell, rail_parts
    from pickup import ramp_parts
    import numpy as np
    parts = shell()
    assert len(parts) == 24
    for vertices in parts:
        assert np.max(np.abs(vertices[:,:2])) < 70
        assert np.linalg.matrix_rank(vertices - vertices[0]) == 3
    original = ramp_parts(.32)
    assert all(np.array_equal(a,b) for a,b in zip(original,rail_parts(.32,0.)))
    changes = [(a,b) for a,b in zip(original,rail_parts(.32,1.)) if not np.array_equal(a,b)]
    assert len(changes)==4
    for a,b in changes:
        assert np.ptp(a[:,2]-b[:,2])<1.e-6


def test_manufacturing():
    import hashlib
    import json
    import zipfile
    root = Path(__file__).parent / "print"
    project = root / "gripper4-ramp.3mf"
    audit = json.loads((root/"project-audit.json").read_text())
    assert audit["sha256"] == hashlib.sha256(project.read_bytes()).hexdigest()
    assert len(audit['plates']) == 6
    assert audit['plates'][4]['parts'] == {'saddle-plus-Y':2,'saddle-minus-Y':2}
    with zipfile.ZipFile(project) as a, zipfile.ZipFile(root.parents[1]/"print/gripper4.3mf") as b:
        assert set(a.namelist()) == set(b.namelist())
        assert {f for f in a.namelist() if a.read(f)!=b.read(f)} == {
            "Metadata/model_settings.config",*[f"3D/Objects/object_{i}.model" for i in range(12,16)]}
    paths = json.loads((root/'slice'/'lips.json').read_text())
    assert all(d['layers']==87 for d in paths.values())
    assert all(abs(d['slope'] - (.32 if int(k)>126 else -.32)) < .015 for k,d in paths.items())


def test_diagnostics():
    from evidence import contrast, diagnose
    import json
    import gzip
    rows = [json.loads(line) for line in gzip.open(Path(__file__).parent/'results/confirm/rows.jsonl.gz')]
    groups = {k:[r for r in rows if r['label']==k] for k in ('flat','ramp','soft','stiff')}
    assert all(len(group)==100 for group in groups.values())
    pair = contrast(groups['flat'],groups['ramp'])
    assert sum(pair.values())==100
    left=diagnose(groups['flat'])
    right=diagnose(groups['ramp'])
    assert right['ok']-left['ok']==pair['gained']-pair['lost']
    assert left['ok']+left['high_miss']+left['other_miss']==100
    with pytest.raises(ValueError):
        contrast(groups['flat'],groups['ramp'][1:])


def test_heading_error():
    from pickup import heading
    import numpy as np
    from scipy.spatial.transform import Rotation
    level = Rotation.identity()
    v = np.zeros(3)
    assert heading(level, v, level, 1.) == 0.
    yaw = Rotation.from_euler('z',4,degrees=True)
    assert heading(yaw,v,level,1.)==pytest.approx(-.0015)
    assert heading(yaw,v,yaw,1.)==pytest.approx(0)
    assert heading(level,v,yaw,.1)==pytest.approx(.012*math.radians(4))


def test_slide_hold():
    from pickup import tracking
    from study import REVISED
    import numpy as np
    p = dict(x=10.,y=4.,slide_gain=0.)
    assert np.allclose(tracking(REVISED,p,np.zeros(2),'approach',.4),[-.00216,.0016])
    assert np.allclose(tracking(REVISED,p,np.zeros(2),'slide',.4),0.)
    assert np.allclose(tracking(REVISED,p,np.zeros(2),'take_up',.4),0.)


def test_archive_matches_diagnostics():
    import json
    from evidence import HERE, summary, load as records
    folder = HERE/'results'
    assert summary(folder) == json.loads((folder/'diagnostics.json').read_text())
    for directory in folder.glob('*/summary.json'):
        for key,rows in records(folder,directory.parent.name).items():
            assert [r['index'] for r in rows]==list(range(len(rows)))
            assert all(0 < r['result']['peak_N'] <= 1.1771 for r in rows)
    last=records(folder,'staged')
    for group in ('disc','rim'):
        for a,b,c in zip(last[group+'_soft'],last[group+'_free'],last[group+'_staged'],strict=True):
            assert a['config']==b['config']==c['config']
            for key in ['x','y','z','roll','pitch','yaw','heading_deg','tol','mu']:
                assert a['inputs'][key]==b['inputs'][key]==c['inputs'][key]
            r=math.hypot(a['inputs']['x'],a['inputs']['y'])
            assert r<=16.000001
            if group=='rim':
                assert r==pytest.approx(16)


def test_ramp_video_replay():
    from ramp_video import trial, pose
    import numpy as np
    soft, stiff = trial()
    assert soft['result']['ok'] and not stiff['result']['ok']
    assert soft['inputs']['tracking'] < stiff['inputs']['tracking']
    for row in (soft, stiff):
        t, q = pose(row)
        assert q.shape == (2520,14)
        assert np.allclose(t[[0,-1]],[.002,5.04])
        assert abs(q[-1,2]*1000 - row['result']['brick_height']) < .001
        assert np.allclose(np.linalg.norm(q[:,3:7],axis=1),1)
