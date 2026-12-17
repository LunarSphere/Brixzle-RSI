import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from benchmark.cases import cases, interval

def test_cases():
    rows = list(cases(123, 100))
    assert rows == list(cases(123, 100))
    assert len(rows) == 500
    assert len(set(row['layout'] for row in rows)) == 5
    for prefix in ['pick', 'place']:
        radii = [math.hypot(r[prefix+'_x_mm'], r[prefix+'_y_mm']) for r in rows]
        assert 15.9 <= max(radii) <= 16
        assert 10 < sum(radii)/500 < 11.5
        assert all(abs(r[f'{prefix}_{a}_deg']) <= 5 for r in rows for a in ['yaw','pitch','roll'])
    assert 0.96 < interval(100,100)[0] < 0.97
    assert interval(0,100)[1] < 0.04

def test_slicer():
    from benchmark.slice_locked import command
    assert command(['--slice','0','a.3mf'])[1:] == ['--slice','0','a.3mf']

def test_common_reference():
    from benchmark.reference import sample, tasks
    rows = list(tasks(1, 2323, 'free'))
    assert len(rows) == 5
    assert 5 <= sample(rows[0][1])['clear'] <= 40
    assert len(list(tasks(1, 2323, 'tongs'))) == 6

def test_project():
    from benchmark.project import inspect_project, project_path
    obj = inspect_project(project_path(1))
    assert len(obj["plates"]) == 4
    assert obj["plates"][0]["parts"]["gripper-arm"] == 4
    assert all(p["min_gap_mm"] >= 3.8 for p in obj["plates"] if p["min_gap_mm"] is not None)
    assert obj["profile"]["printer_model"] == "Bambu Lab X2D"

def test_paths():
    from benchmark.project import paths
    sample = """; CHANGE_LAYER
; Z_HEIGHT: 0.2
; start printing object, unique label id: 102
G1 X1 Y1
G1 E.4 F1800
; FEATURE: Outer wall
G1 X9 E.2
G1 E-.4
; FEATURE: Support
G1 Y2 E.1
; stop printing object, unique label id: 102
"""
    assert [m[:4] for m in paths(sample.splitlines())] == [(102,.2,'Outer wall',.2),(102,.2,'Support',.1)]

def test_brick_and_neighbours():
    from benchmark.geometry import stock, overlaps, properties, neighbours
    b = stock()
    assert 24.64 < properties(b)['mass_g'] < 24.67
    assert max(overlaps([b], neighbours(b))['stack'].values()) < .01
    assert overlaps([b], {'self':{'self': b}})['self']['self'] > 19880

def test_transport_inputs():
    from benchmark.transport import inputs, command
    import numpy as np
    data = list(inputs(771,100))
    assert data == list(inputs(771,100))
    assert max(r['a'] for r in data) <= 2.
    assert min(r['mu'] for r in data) >= .2
    assert np.allclose(command(data[0],.3), -command(data[0],.65))
    assert np.allclose(command(data[0],1.), [0,0])

def test_single_object_label():
    from benchmark.project import paths
    sample = '; Z_HEIGHT: 0.2\n; OBJECT_ID: 110\n; FEATURE: Outer wall\nG1 X9 E.2'
    assert next(paths(sample.splitlines()))[0]==110

def test_eased_profile():
    from benchmark.transport import command, inputs
    import numpy as np
    r = next(inputs(11, 1))
    assert np.linalg.norm(command(r,.2,'eased')) == 0
    assert np.linalg.norm(command(r,.4,'eased')) > .8*r['a']
    assert np.linalg.norm(sum(command(r,i/1000,'eased') for i in range(1250))) < .01

def test_cycle_grading():
    from benchmark.holdout import grade
    assert grade(True, True, [0,0,0],0,102,0) == 'clear'
    assert grade(True, False, [0,0,0],0,102,0) == 'carry'
    assert grade(True, True, [0,0,1.6],0,102,0) == 'seat'
    assert grade(True, True, [0,0,0],0,102,2.1) == 'disturbed'
    assert grade(True, True, [0,0,0],0,99,0) == 'withdrawal'

def test_project_ledger():
    from benchmark.ledger import ledger
    data = ledger()
    assert set(data)=={1,4,5,6}
    assert all(abs(r['payload_deck_g']+r['margin_deck_g']-40)<1e-5 for r in data.values())
    assert all(r['support_g']<r['filament_g'] for r in data.values())
    assert data[4]['brick_g']<data[4]['brick_gross_g']

def test_frame_transforms():
    from benchmark.movie import pose
    import numpy as np
    p = np.array([0.,0.,0.,1.,0.,0.,0.,0.,0.,.1,1.,0.,0.,0.,0.,0.])
    assert np.allclose(pose(p, [0,0,100], 'P', -24, np.zeros((1,3))),0.)
    assert np.allclose(pose(p, [0,0,100], 'brick', -24, np.zeros((1,3))),0.)

def test_curves_and_layer():
    from benchmark.project import paths
    g = '; Z_HEIGHT: 0.4\n; OBJECT_ID: 1\n; FEATURE: Outer wall\nG1 X2 Y0\nG3 X0 Y2 I-2 J0 E.16'
    pts = list(paths(g.splitlines(), target=.3))
    assert len(pts)>4 and abs(sum(p[3] for p in pts)-.16)<1e-6
    assert max(abs(math.hypot(*p[5])-2) for p in pts)<.01

def test_boundary_sample():
    from benchmark.holdout import boundary
    from benchmark.cases import cases
    row = next(cases(892306, 2))
    b = boundary(row)
    for p in ('pick','place'):
        assert abs(math.hypot(b[p+'_x_mm'], b[p+'_y_mm'])-16) < 1e-6
        assert abs(b[p+'_z_mm'])==16


def test_strict_replay():
    from benchmark.score import classify
    sample = dict(result="clear", native=dict(tries=2, pre_unload_mm=[0,0,1.49],
                                              pre_unload_deg=0))
    assert classify(6,sample)==(True,False,True)
    sample["native"]["pre_unload_mm"] = [1.0,0,1.49]
    assert classify(6,sample)==(True,False,False)
    sample["result"]="seat"
    assert classify(6,sample)==(False,False,False)


def test_edition():
    from benchmark.score import matched
    results = matched()
    assert set(results)=={4,5,6}
    assert all(len(v)==2 for v in results.values())
    assert all(v["strict"]<=v["final"]<=10 for x in results.values() for v in x.values())


def test_body_axis_thrust():
    from benchmark.tilt import apply
    import numpy as np
    from scipy.spatial.transform import Rotation
    r = Rotation.identity()
    f, t = apply(np.array([.06,0,.6]),np.zeros(3),r,.12)
    assert np.allclose(f[:2],0) and .599 < f[2] < .61 and 0 < t[1] <= .006
    f, t = apply(np.array([0,0,.6]),np.zeros(3),Rotation.from_euler('x', 15, degrees=True),.12)
    assert f[1]<0 and np.isclose(np.linalg.norm(f),.6)


def test_qualification_aggregates():
    from benchmark.qualify import rates
    start = {"native":{"pickup":True, "transport":True, "tries":2,
             "release":True, "withdraw":True,"pre_unload_mm":[0,0,2.5],"pre_unload_deg":.5},"result":"clear"}
    s = rates([start])
    assert s['final']['ok']==1 and s['strict']['ok']==0 and s['first_pick']['ok']==0


def test_cad_exports():
    from benchmark.exports import compare
    from benchmark.geometry import folder
    check=compare(folder(6)/'gripper'/'arm-x4.step')
    assert check["solid_count"]==1 and check['stl_is_volume']
    assert check["rel_delta"] < .002


def test_panel_pairing():
    from benchmark.paired import panel
    assert len(list(panel()))==20
    assert [r['layout'] for r in panel()] == [l for l in ['foundation','stack','overhang1','overhang2','overhang3'] for _ in range(4)]


def test_aperture():
    from benchmark.unload import aperture
    assert aperture(0) < 28 and aperture(30)>31
    assert 27 < aperture(15)<29


def test_full_cycle_gate():
    from benchmark.review import gates
    sample = dict(result="clear", native=dict(tries=1, pre_unload_mm=[0,0,.4],pre_unload_deg=.3,cycle=False))
    assert gates(6,sample)["strict"]
    assert not gates(6,sample)["accepted"]
    sample["native"]["cycle"] = True
    assert gates(6,sample)["first_accepted"]


def test_stroke_selection():
    from benchmark.stroke import worst
    rows = list(worst())
    assert len(rows)==8 and rows[0]['inputs']['i']==9
    assert all(t['native']['max_early_sink_mm']>=6 for t in rows)


def test_release_summary():
    from benchmark.score import evidence, read
    from benchmark.review import review
    import json
    assert json.loads(json.dumps(evidence(), allow_nan=False)) == read("results/score.json")
    assert json.loads(json.dumps(review(), allow_nan=False)) == read("results/review.json")


def test_complete_documentation():
    import re
    from benchmark.geometry import folder, HERE
    targets = ["REPORT.md","ASSEMBLY.md","BENCH_PLAN.md","SHOPPING_LIST.md",
               "print/PRINT_GUIDE.md","print/slice-summary.json","results/mass-budget.json",
               "results/ITERATIONS.md","assembly.png","assembly-guide.png","sequence.png","mechanism.png"]
    for n in [4,5,6]:
        for name in targets + [f"GRIPPER{n}_MANIFEST.md",f"gripper{n}-assembly.mp4",
                               f"gripper{n}-simulation.mp4",f"print/gripper{n}.3mf"]:
            assert (folder(n)/name).stat().st_size>0
    for d in [HERE, folder(4),folder(5),folder(6)]:
        for doc in d.rglob("*.md"):
            for link in re.findall(r"\]\(([^)]+)\)",doc.read_text()):
                if not link.startswith(("http","#")):
                    assert (doc.parent/link.split("#")[0]).exists(), (doc,link)


def test_tray_isolation():
    from benchmark.score import read
    from benchmark.tray import check_plate
    record=read('validation/tray.json')
    assert check_plate(record) == (2, 3.08)
