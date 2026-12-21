"""Independent X2D project and slice audit. Supports the repo's single-part objects."""
from collections import Counter, defaultdict
from datetime import datetime, timezone
from hashlib import sha256
from itertools import combinations
import json
import math
from pathlib import Path
import re
import subprocess
import sys
import time
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import numpy as np
from shapely import polygons, union_all, area
import trimesh

HERE = Path(__file__).resolve().parents[1]
RUNS = HERE.parents[2] / 'runs'


def project_path(n):
    if n == 6:
        return HERE.parents[1] / 'gripper-allround-6/print/gripper6.3mf'
    if n == 1:
        return HERE.parent / 'gripper-allround/gripper-and-base.3mf'
    return HERE.parent / f'gripper-allround-{n}/print/gripper{n}.3mf'


def meta(node):
    return {m.get('key'):m.get('value') for m in node.findall('metadata')}


def transform(pts, node):
    mat = np.fromstring(node.get('transform','1 0 0 0 1 0 0 0 1 0 0 0'), sep=' ').reshape(4,3)
    return pts @ mat[:3] + mat[3]


def inspect_project(path):
    with ZipFile(path) as f:
        assert f.testzip() is None
        conf = ET.fromstring(f.read('Metadata/model_settings.config'))
        settings = json.loads(f.read('Metadata/project_settings.config'))
        model = ET.fromstring(f.read('3D/3dmodel.model'))
        assert settings['printer_model'] == 'Bambu Lab X2D'
        assert float(settings['nozzle_diameter'][0]) == .4
        assert settings['printable_area'] == ['0x0','256x0','256x256','0x256']
        objects = {o.get('id'):meta(o) for o in conf.findall('object')}
        links = {o.get('id'):o.find('.//{*}component') for o in model.findall('.//{*}object')}
        builds = {i.get('objectid'):i for i in model.findall('.//{*}item')}
        plates, seen = [], []
        cols = int(np.ceil(np.sqrt(len(conf.findall('plate')))))
        for i, plate in enumerate(conf.findall('plate')):
            parts, shapes = [], []
            for entry in plate.findall('model_instance'):
                key = meta(entry)['object_id']
                seen.append(key)
                link, config = links[key], objects[key]
                fp, = (v for k, v in link.attrib.items() if k.endswith('}path'))
                xml = ET.fromstring(f.read(fp.lstrip('/')))
                pts = np.array([[float(el.get(a)) for a in 'xyz'] for el in xml.findall('.//{*}vertex')])
                pts = transform(transform(pts, link), builds[key]) - [i%cols*307.2,-(i//cols)*307.2,0]
                tri = [[int(el.get(a)) for a in ('v1','v2','v3')] for el in xml.findall('.//{*}triangle')]
                mesh = trimesh.Trimesh(pts, tri)
                lo, hi = mesh.bounds
                assert builds[key].get('printable','1') == '1'
                assert abs(lo[2]) < .01 and min(lo[:2]) >= 0 and max(hi[:2]) <= 256 and hi[2] <= 260, (key, lo, hi)
                shadow = polygons(mesh.triangles[:,:,:2])
                shapes.append(union_all(shadow[area(shadow)>1e-7]))
                mat = int(config['extruder'])-1
                assert 0 <= mat < len(settings['filament_type'])
                parts.append(dict(name=config['name'], label=int(meta(entry)['identify_id']),
                                  material=settings['filament_type'][mat],
                                  depth_mm=round(float(hi[2]),3), volume_mm3=round(float(mesh.volume),3),
                                  watertight=bool(mesh.is_volume), islands=len(mesh.split(only_watertight=False)),
                                  loops=config.get('wall_loops',settings['wall_loops']),
                                  infill=config.get('sparse_infill_density',settings['sparse_infill_density']),
                                  support=config.get('enable_support',settings['enable_support'])))
            gap = min((p.distance(q) for p,q in combinations(shapes,2)), default=None)
            assert gap is None or gap > 0
            plates.append(dict(plate=i+1, title=meta(plate)['plater_name'],
                               parts=Counter(p['name'] for p in parts),
                               min_gap_mm=None if gap is None else round(gap,3), objects=parts))
        assert sorted(seen) == sorted(objects) == sorted(builds)
        keys = ('printer_model','printer_settings_id','nozzle_diameter','print_settings_id','layer_height',
                'filament_settings_id','filament_type','filament_density','filament_cost','curr_bed_type')
        return dict(sha256=sha256(path.read_bytes()).hexdigest(), profile={k:settings[k] for k in keys}, plates=plates)


def paths(lines, target=None):
    """Object-labelled positive XY extrusion, using Bambu's relative E mode."""
    oid = None
    feature = None
    z = x = y = 0.
    for line in lines:
        if line.startswith('; Z_HEIGHT:'):
            z = float(line.split(':')[1])
        elif line.startswith(('; start printing object','; OBJECT_ID:')):
            oid = int(line.split(':')[-1])
        elif line.startswith('; stop printing object'):
            oid = None
        elif line.startswith('; FEATURE:'):
            feature = line[10:].strip()
        elif line.startswith(('G0 ','G1 ','G2 ','G3 ')) and ('X' in line or 'Y' in line):
            m = dict(re.findall(r'([XYE])(-?[0-9.]+)', line.split(';')[0]))
            nx,ny,e = float(m.get('X',x)), float(m.get('Y',y)), float(m.get('E',0))
            if e > 0 and z > 0 and feature and feature != 'Custom':
                if target is not None and abs(z-target)<.11 and line.startswith(('G2 ','G3 ')):
                    ij = dict(re.findall(r'([IJ])(-?[0-9.]+)',line))
                    cx = x+float(ij.get('I',0))
                    cy = y+float(ij.get('J',0))
                    start = math.atan2(y-cy,x-cx)
                    arc = (math.atan2(ny-cy,nx-cx)-start)%(2*math.pi)
                    if line.startswith('G2 '):
                        arc -= 2*math.pi
                    radius = math.hypot(x-cx,y-cy)
                    count = max(1,math.ceil(abs(arc)*10))
                    point = (x,y)
                    for step in range(1,count+1):
                        angle = start+arc*step/count
                        end = (cx+radius*math.cos(angle),cy+radius*math.sin(angle))
                        yield oid,z,feature,e/count,point,end
                        point = end
                else:
                    yield oid,z,feature,e,(x,y),(nx,ny)
            x,y = nx,ny


def gcode_report(folder, plate, slicer):
    idx = plate['plate']
    file = folder / f'plate_{idx}.gcode'
    length, support, misc = Counter(), 0., 0.
    layers = defaultdict(set)
    segments = []
    target = .4 if min(o['depth_mm'] for o in plate['objects'])<.8 else 1.
    with file.open() as f:
        for oid,z,ft,e,a,b in paths(f, target=target):
            if ft.startswith('Support'):
                support += e
            elif not oid or ft in ('Brim','Skirt','Prime tower'):
                misc += e
            else:
                length[oid] += e
                layers[oid].add(z)
                if abs(z-target)<.081:
                    segments.append((a,b,ft))
    g = sum(x['total_used_g'] for x in slicer['filaments'])
    ratio = g/(sum(length.values())+misc+support)
    for part in plate['objects']:
        k = part['label']
        assert len(layers[k]), (k, part)
        part.update(g_by_extrusion=round(length[k]*ratio,5), layers=len(layers[k]),
                    first_z=min(layers[k]), last_z=max(layers[k]))
    plate.update(g=g, seconds=slicer['total_predication'], support_g=round(support*ratio,4),
                 other_g=round(misc*ratio,4), toolpaths=len(segments))
    return segments


def plot(segments, folder):
    from matplotlib import pyplot as plt
    from matplotlib.collections import LineCollection
    assert segments
    fig, ax = plt.subplots(figsize=(15, 6))
    colors = {'Outer wall':'#0a5564','Inner wall':'#098980','Gap infill':'#d67308'}
    ax.add_collection(LineCollection([(a,b) for a,b,_ in segments], linewidths=.6,
                                     colors=[colors.get(f,'#a4afb2') for _,_,f in segments]))
    ax.autoscale()
    ax.set_aspect('equal')
    ax.set_title("Plate 1    /    Loaded parts    •    Outer and inner walls in teal, gap fill in amber", loc='left')
    ax.set_xlabel('X  /  mm')
    ax.set_ylabel('Y  /  mm')
    fig.savefig(folder/'layer.png',dpi=150,bbox_inches='tight')
    plt.close(fig)


def audit(n):
    start = time.monotonic()
    file = project_path(n)
    folder = RUNS / f"gripper-review-X2D-{n}-{datetime.now(timezone.utc):%Y%m%dT%H%M%S%fZ}"
    folder.mkdir(parents=True)
    print(folder, flush=True)
    doc = inspect_project(file)
    with (folder/'cli.log').open('w') as log:
        subprocess.run([sys.executable, str(HERE/'benchmark/slice_locked.py'),'--slice',
                        '1' if n==1 else '0','--outputdir',str(folder),str(file)],
                       stdout=log, stderr=subprocess.STDOUT, check=True)
    result = json.loads((folder/'result.json').read_text())
    assert result['return_code'] == 0 and len(result['sliced_plates']) == (1 if n==1 else len(doc['plates']))
    for s in result['sliced_plates']:
        p = doc['plates'][s['id']-1]
        assert Counter(q['name'] for q in s['objects']) == p['parts']
        seg = gcode_report(folder, p, s)
        if s['id']==1:
            plot(seg,folder)
        print(p['title'], p['g'], p['support_g'],p['other_g'],p['seconds'],flush=True)
    assert sha256(file.read_bytes()).hexdigest()==doc['sha256']
    doc['elapsed_s'] = time.monotonic()-start
    doc['cli_messages'] = sorted(set(line.split(']')[-1].strip() for line in (folder/'cli.log').read_text().splitlines() if line))
    (folder/f'g{n}-project.json').write_text(json.dumps(doc, indent=2, allow_nan=False))


if __name__ == '__main__':
    audit(int(sys.argv[1]))
