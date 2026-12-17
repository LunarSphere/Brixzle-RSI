"""Isolate X2D infill diagnostics on the gravity gripper's ground station."""
import json
from pathlib import Path
import sys
from .project import paths, project_path
from .score import digest


def scan(where):
    records = []
    for i in range(1,7):
        d = where/str(i)
        status = json.loads((d/'result.json').read_text())
        assert status['return_code']==0 and status['plate_index']==i
        msg = (d/'cli.log').read_text()
        records.append(dict(plate=i,status=status['error_string'],zfiller=msg.count('ZFiller'),
                            tool_warnings=msg.count('Invalid T command')))
    return records


def check_plate(record):
    assert record['project'] == digest(project_path(6))
    assert all(row['status']=='Success.' for row in record['plates'])
    plate, = [row['plate'] for row in record['plates'] if row['zfiller']]
    layers = record['filament_length_mm_by_z']
    assert len(layers)==25 and all(r['wall_mm']>0 for r in layers.values())
    return plate,float(max(layers,key=lambda z:layers[z]['bridge_mm']))


def render(where):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    records = scan(where)
    src = where/'2/plate_2.gcode'
    by_layer = {}
    with src.open() as f:
        for oid,z,name,e,a,b in paths(f):
            if oid:
                row = by_layer.setdefault(z,dict(wall_mm=0.,bridge_mm=0.,extruded_mm=0.))
                row['extruded_mm'] += e
                if name=='Outer wall':
                    row['wall_mm'] += e
                if 'Bridge' in name:
                    row['bridge_mm'] += e
    target = [min(by_layer),max(by_layer,key=lambda z:by_layer[z]['bridge_mm']),max(by_layer)]
    fig,axes=plt.subplots(1,3,figsize=(13,5))
    for ax,t in zip(axes,target):
        with src.open() as f:
            seg=[(a,b,ft) for oid,z,ft,e,a,b in paths(f,target=t) if oid and z==t]
        palette={'Outer wall':'#05384f','Inner wall':'#198a8e','Bridge':'#e67e0a'}
        ax.add_collection(LineCollection([(a,b) for a,b,_ in seg],linewidths=.48,
                                         colors=[palette.get(ft,'#bfced1') for _,_,ft in seg]))
        ax.autoscale()
        ax.set_aspect('equal')
        ax.set_title(f'{t:.2f} mm',loc='left')
        ax.axis('off')
    fig.suptitle('G6   /   Plate 2     Station tray     •     Perimeters in teal, bridges in orange')
    fig.tight_layout()
    fig.savefig(where/'tray.png',dpi=120,bbox_inches='tight')
    (where/'tray.json').write_text(json.dumps(dict(project=digest(project_path(6)),plates=records,
            filament_length_mm_by_z=by_layer),indent=1,allow_nan=False))


if __name__=='__main__':
    render(Path(sys.argv[1]))
