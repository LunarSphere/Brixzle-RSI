"""Check archived toolpaths, CAD, mixed seats, and manual reverse motion."""
from hashlib import sha256, md5
import json
import time
import zipfile
import numpy as np
import trimesh

from study4b import C, G4, HERE, directory, save
from build4b import CHOICE, fork
from benchmark.geometry import solid, stock, neighbours, overlaps


def project():
    stats = json.loads((HERE/'audit.json').read_text())
    assert sha256((HERE/'gripper4b.3mf').read_bytes()).hexdigest() == stats['sha256']
    files = {}
    with zipfile.ZipFile(HERE/'sliced.3mf') as z:
        assert z.testzip() is None
        for plate in stats['plates']:
            key = "Metadata/plate_%d.gcode" % plate['plate']
            gcode = z.read(key)
            assert md5(gcode).hexdigest().upper() == z.read(key+'.md5').decode().strip()
            files[key] = sha256(gcode).hexdigest()
    assert stats['assembled_g'] <= 5 and stats['payload_g'] <= 35 and stats['delta_solid_g'] < 2
    return dict(plates=len(files), sha256=files)


def mixed():
    meshes = {'stock':stock(), 'G4':trimesh.load(G4/'brick/keyway-brick-x1.stl'),
              '4B':trimesh.load(HERE/'brick/keyway-brick-x1.stl')}
    seats = {}
    for name, mesh in meshes.items():
        groups = neighbours(mesh)
        for label, top in meshes.items():
            table = overlaps([top],groups)
            for layout, entries in table.items():
                if layout!='other':
                    seats[f'{label} on {name} {layout}'] = max(entries.values())
    with fork(CHOICE) as grade:
        parts = [solid(C.D.to_mesh(x)) for x in C.air_parts(grade)]
    groups = neighbours(meshes['4B'])
    side = sum(max(0,(p ^ groups['other']['side+']).volume()) for p in parts)
    groups.pop('other')
    targets = {k:b for group in groups.values() for k,b in group.items()}
    targets['target'] = solid(meshes['4B'])
    stroke = {}
    for x,z in [(0,0),(0,-2),*[(x,-4) for x in np.linspace(0,-6.4,9)],
                *[(-6.4,z) for z in (-2,0,2,4,8,16,24)]]:
        moved = [p.translate([x,0,z]) for p in parts]
        stroke[f'{x:.2f},{z:.2f}'] = round(sum(max(0,(p ^ b).volume())
                                               for p in moved for b in targets.values()),6)
    return dict(seat_mm3=seats, side_mm3=side, stroke_mm3=stroke)


if __name__ == '__main__':
    out = directory('audit')
    start = time.monotonic()
    verification = dict(project=project(), geometry=mixed())
    save(out/'verification.json',dict(**verification, seconds=time.monotonic()-start))
    print(verification['geometry']['stroke_mm3'])
