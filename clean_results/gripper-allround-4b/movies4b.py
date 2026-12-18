"""Render the exported 4B CAD and replay two archived free-body trajectories."""
from dataclasses import asdict
import gzip
import json
from pathlib import Path
import subprocess
import sys
import time
from unittest.mock import patch

import numpy as np
from PIL import Image
from study4b import C, G4, HERE, S, directory, save
from build4b import CHOICE, fork
from saddles import install, saddle
from cycles4b import trial


def initialize(out):
    subprocess.run(['clang','-O3','-shared',str(G4/'raster.c'),'-o',str(out/'raster.dylib')],check=True)
    with patch.object(sys,'argv',['g4_video',str(out)]):
        import g4_video as v
    v.data()
    v.H = out
    v.brick = v.tm.load(HERE/'brick/keyway-brick-x1.stl')
    with fork(CHOICE) as grade:
        v.air = [C.D.to_mesh(obj) for obj in C.air_parts(grade)]
    for i,(key,side,_,mid,_) in enumerate(C.guides(),2):
        if key=='saddle':
            v.station[i] = C.D.to_mesh(install(saddle(side, CHOICE.slope),side,mid))
    title = v.title
    v.title = lambda im,tag,*args: title(im,tag.replace('04    /','04B    /'),*args)
    return v


def assembly(v):
    for i in range(420):
        yield v.opening(i)
    for i in range(90):
        parts = [v.piece(m,[31,151,135] if j in (3,5,7,9) else v.STEEL)
                 for j,m in enumerate(v.station)]
        parts.append(v.piece(v.brick,v.BLUE))
        view = v.proj(parts,[0,0,72],635,-68+i*.28,21)
        yield v.title(view,'04B   /   RECEIVER ASSEMBLY','12    Seat both handed ramp pairs',
                      'All four green shelves descend toward +X. Fit the central nest before bonding the stops.')


def replay(v, archive):
    with gzip.open(archive,'rt') as stream:
        rows = [r for r in map(json.loads,stream) if r['name']=='4b']
    for outcome in ('pass','unseated before unload'):
        candidates = [r for r in rows if r['outcome']==outcome]
        row = max(candidates,key=lambda r: np.hypot(r['inputs']['place_x_mm'],r['inputs']['place_y_mm']))
        frames = []
        result = trial(('4b', row['inputs']), frames)
        assert result == row, 'replay differs from archived endpoints'
        opt = result['config']
        at = opt['approach_s']
        for i,(label,q) in enumerate(frames):
            if label=='pickup':
                t = .04*i
                frames[i] = ('approach pickup' if t < at-.6 else 'slide' if t<at+opt['slide_s']
                             else 'take-up' if t<at+opt['slide_s']+.24 else 'lift',q)
            elif label=='approach':
                frames[i] = ('approach stack',q)
            elif label=='reverse':
                frames[i] = ('back out',q)
        # G4 renderer labels frames every 50 ms. Select poses nearest that cadence.
        frames = [frames[round(i*1.25)] for i in range(int(len(frames)*.8))]
        record = dict(input=row['inputs'],outcome=dict(cycle=outcome=='pass'),frames=frames)
        save(v.H/(outcome.split()[0]+'.json'),dict(**record, result=result))
        yield from v.replay(record)
        for i in range(36):
            view = v.proj([v.piece(v.brick,v.BLUE)], [0,0,29],315,-64+i*.3,18)
            status = 'Seated before unload' if outcome=='pass' else 'Missed the seat before unload'
            yield v.title(view,'04B   /   TRIAL RESULT    •    SIMULATED, UNCALIBRATED CONTACT',status,
                          'At settle    %.2f mm from seat     /     %.2f degrees     •     Nominal CAD shown'
                          % (result['log']['settle']['seat_mm'],result['log']['settle']['angle_deg']))


def generate(mode):
    out = directory(mode)
    start = time.monotonic()
    v = initialize(out)
    if mode == 'assembly':
        frames, fps = assembly(v),24
    else:
        frames, fps = replay(v,Path(sys.argv[2])),20
    sheet = Image.new('RGB',(960,720))
    def inspect():
        for i,frame in enumerate(frames):
            if i%45==10 and i//45<12:
                sheet.paste(frame.resize((320,180)),(320*((i//45)%3),180*(i//135)))
            yield frame
    v.write_video(mode+'.mp4',inspect(),fps)
    sheet.save(out/'frames.png')
    save(out/'timing.json',dict(seconds=time.monotonic()-start, fork=asdict(CHOICE)))


if __name__=='__main__':
    generate(sys.argv[1])
