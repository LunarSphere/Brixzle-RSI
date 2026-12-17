"""Synchronized CAD views driven by body poses from the eased acceleration trial."""
import ctypes as ct
import json
import math
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation
import trimesh

from .geometry import HERE, RUNS, folder, design, stock
from .ledger import ledger

INK = '#102836'
TEXT = '#405c69'
BG = (246,248,246)
PALETTE = {1:(121,133,151),4:(20,164,151),5:(252,158,52),6:(76,122,221)}
LABEL = {1:'Weight-locked',4:'Fixed forks',5:'Leaf springs',6:'Gravity return'}
BASE = (97,123,137)
STEEL = (64,76,86)
W,H = 1920,1080


def pose(state,offset,group,pin,vertices):
    """Follow the horizontal carrier translation. Vertex positions start in brick CAD axes."""
    offset = np.asarray(offset)
    if group=='brick':
        r = Rotation.from_quat(np.roll(state[3:7],-1))
        return r.apply(vertices) + (state[:3]-state[7:10])*1000 + offset
    if group in ('P','M'):
        pivot = offset+[0,0,pin]
        angle = state[14] if group=='P' else -state[15]
        vertices = Rotation.from_rotvec([angle,0,0]).apply(vertices-pivot)+pivot
    return Rotation.from_quat(np.roll(state[10:14],-1)).apply(vertices-offset)+offset


def components(n,offset):
    d = design(n)
    yield 'brick',trimesh.load(next((folder(4)/'brick').glob('*.stl'))) if n==4 else stock(),BASE
    for k,color in [('guards',(52,74,86)),('frame',(70,88,98)),('props',(153,173,181))]:
        q=trimesh.load(folder(1)/'ref'/f'cf21B_{k}.stl')
        if max(q.extents)<1:
            q.apply_scale(1000)
        yield 'drone',q.apply_translation(offset),color
    if n==4:
        for part in d.C.air_parts():
            yield 'frame',d.C.D.to_mesh(part),PALETTE[n]
    else:
        D = d if n==1 else d.D
        p = D.Params()
        groups = D.assembly(p)
        for group, parts in groups.items():
            for label,solid,_ in parts:
                mesh = D.to_mesh(solid)
                color = STEEL if label.startswith(('pin','stub','tie','nut')) else PALETTE[n]
                yield group,mesh.copy().apply_translation(offset),color
        if n==5:
            for j,m in enumerate(D.leaves(p,0)):
                yield 'leaf'+str(j),m,(242,82,55)


class Render:
    def __init__(self,n,lib):
        self.n,self.lib = n,lib
        read = lambda suffix: json.loads((HERE/f'results/g{n}-{suffix}.json').read_text())
        trace = read('trace')
        self.offset = np.array(trace['offset'])
        self.frames = np.array(trace['frames'])
        self.meshes = list(components(n,self.offset))
        self.pin = 76-self.offset[2]
        self.scores = [read(k)['ok'] for k in ('carry','eased')]

    def shot(self,idx,azi,elev,zoom,drone):
        size=916
        s = self.frames[idx]
        front = np.array([math.cos(azi)*math.cos(elev),math.sin(azi)*math.cos(elev),math.sin(elev)])
        right = np.array([-math.sin(azi),math.cos(azi),0.])
        mat = np.array([right,np.cross(right,front),front]).T*zoom
        pixels = np.zeros((size,size,3),np.uint8)
        pixels[:]=BG
        depth = np.full((size,size),-1e6,np.float32)
        for group,m,color in self.meshes:
            if not drone and group=='drone':
                continue
            if group.startswith("leaf"):
                import g5_design as spring
                j=int(group[-1])
                m=list(spring.leaves(spring.Params(),math.degrees(s[14+j])))[j]
            xyz=pose(s,self.offset,group,self.pin,m.vertices)
            uv=(xyz-[0,0,55 if drone else 46])@mat + [size/2,size/2,0]
            arrays=[np.ascontiguousarray(uv,np.float32),np.ascontiguousarray(m.faces,np.int32),
                    np.asarray(color,np.uint8),depth,pixels]
            self.lib.draw(len(m.faces),size,size,*(ct.c_void_p(a.ctypes.data) for a in arrays))
        return Image.fromarray(pixels).resize((458,458),Image.Resampling.LANCZOS)


def font(sz,bold=False):
    return ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial'+(' Bold' if bold else '')+'.ttf',sz)


def show(views, mass, idx=0, mode='poster'):
    canvas=Image.new('RGB',(W,H),BG)
    g=ImageDraw.Draw(canvas)
    def label(x,y,words,sz,color=INK,bold=False):
        g.text((x,y),words,font=font(sz,bold),fill=color)
    label(52,30,'BRIXZLE     /     249                                      PASSIVE GRIPPERS     +     ALLROUND',21,TEXT,True)
    motion = mode=='motion'
    label(48,68,'How much does the brick move under braking?' if motion else 'Four ways to carry the same two-cell brick',52,INK,True)
    label(52,144,('Body-axis thrust  /  tracking camera  /  identical trial 01  /  5× slow motion' if motion else
                   'CAD at common scale   /   nominal loaded pose   /   gripper 4 needs four wing keyways'),25,TEXT)
    if motion:
        label(1630,85,f't = {idx*.01:.2f} s',34,INK,True)
    for k,v in enumerate(views):
        x=34+465*k
        colour=PALETTE[v.n]
        g.rectangle((x+12,201,x+448,207),fill=colour)
        label(x+14,229,'G'+str(v.n)+'    '+LABEL[v.n],32,INK,True)
        a=-1.01 if not motion else -1.01+idx/200
        image=v.shot(idx,a,.25,4.45 if motion else 5.95,motion)
        canvas.paste(image,(x,270))
        label(x+14,716,f"{mass[v.n]['installed_g']:.2f} g",42,INK,True)
        label(x+14,772,'installed gripper',22,TEXT)
        label(x+14,821,f"{mass[v.n]['payload_deck_g']:.2f} g   with brick and deck",24,INK)
        for j,w in enumerate(['Step','Smooth']):
            y=882+j*45
            label(x+14,y-8,w,21,TEXT,True)
            g.rectangle((x+119,y,x+358,y+11),fill=(217,226,226))
            count=v.scores[j]
            g.rectangle((x+119,y,x+119+2.39*count,y+11),fill=colour)
            label(x+375,y-10,str(count),23,INK,True)
    g.rectangle((0,980,W,H),fill=INK)
    label(48,998,'Aligned through transport   /   count per 100 starts already engaged   /   offset < 6 mm and rotation < 8°',26,'white',True)
    label(50,1039,'Simulated, uncalibrated contact     •     Seed 508912     •     Mass estimates from slices, CAD and hardware allowances     •     No physical tests',21,'#b4cfdb')
    return canvas


def main():
    out = RUNS/f"gripper-review-media-{datetime.now(timezone.utc):%Y%m%dT%H%M%S%fZ}"
    out.mkdir()
    print(out,flush=True)
    libfile=out/'triangles.dylib'
    subprocess.run(['clang','-O3','-dynamiclib',str(HERE/'benchmark/triangles.c'),'-o',str(libfile)],check=True)
    lib=ct.CDLL(str(libfile))
    lib.draw.restype=None
    views = [Render(n,lib) for n in [1,4,5,6]]
    masses = ledger()
    poster=show(views,masses)
    poster.save(out/'comparison.png')
    if 'still' in sys.argv:
        return
    proc=subprocess.Popen(['ffmpeg','-v','error','-f','rawvideo','-pix_fmt','rgb24','-s','1920x1080','-r','20',
                           '-i','-','-an','-c:v','libx264','-threads','2','-crf','18','-pix_fmt','yuv420p',
                           '-movflags','+faststart',str(out/'comparison.mp4')],stdin=subprocess.PIPE)
    for i in range(143):
        proc.stdin.write(show(views,masses,i,'motion').tobytes())
    proc.stdin.write(poster.tobytes()*1)
    for _ in range(69):
        proc.stdin.write(poster.tobytes())
    proc.stdin.close()
    assert proc.wait()==0


if __name__=='__main__':
    main()
