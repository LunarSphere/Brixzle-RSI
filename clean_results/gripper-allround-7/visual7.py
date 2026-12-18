"""Render the actual G7 solids and archived free-body case replays."""
import gzip
import json
import subprocess
import sys
import time
from unittest.mock import patch

import numpy as np
from PIL import Image, ImageDraw
import trimesh

import g7 as G
from g7 import C, S, HERE, directory, save
from study4b import G4

GOLD = [236,172,60]
GREEN = [37,139,119]
ORANGE = [236,98,40]
PURPLE = [140,94,183]
TEAL = [34,166,175]
BLUE = [50,130,180]
PAPER = '#f4f4ef'
INK = '#122b39'
COLORS = [GOLD,GREEN,ORANGE,ORANGE,PURPLE,PURPLE,TEAL,TEAL]


class Drawing:
    def __init__(self,out):
        subprocess.run(['clang','-O3','-shared',str(G4/'raster.c'),'-o',str(out/'raster.dylib')],check=True)
        with patch.object(sys,'argv',['visual7',str(out)]):
            import g4_video as v
        v.H = out
        self.v = v
        self.out = out
        self.brick = trimesh.load(HERE/'brick/flat-key-x1.stl')
        self.air = [C.D.to_mesh(q) for q in G.air_parts()]
        self.drone = [trimesh.load(C.D.REF/f'cf21B_{k}.stl') for k in ('frame','guards','props')]
        self.table = trimesh.creation.box([300,220,12]).apply_translation([0,0,G.FLOOR-6])

    def parts(self, shift=np.zeros(3), r=np.eye(3), *, drone=True, spread=0., hardware=True):
        pose = [(0,0,19),(0,0,0),(-14,0,-12),(14,0,-12),
                (-14,-6,-31),(-14,6,-31),(14,-6,-31),(14,6,-31)]
        pieces = [self.v.piece(m,color,shift+r@(spread*np.array(t)),r)
                  for m,color,t in zip(self.air,COLORS,pose)]
        if drone:
            pieces.extend(self.v.piece(m,c,shift+r@G.ZERO,r) for m,c in
                          zip(self.drone,([44,58,67],[76,92,107],[104,169,142])))
        if hardware:
            for sign in (-1,1):
                for radius,height,z,n in [(2,1.6,98.2,24),(1,8,103,24),(2.2,1.2,105.4,6)]:
                    m = trimesh.creation.cylinder(radius=radius,height=height,sections=n)
                    pieces.append(self.v.piece(m,[119,100,173],shift+r@[C.XC,sign*15,z],r))
        return pieces

    def poster(self):
        v = self.v
        im = Image.new('RGB',(1600,1060),PAPER)
        d = ImageDraw.Draw(im)
        d.rectangle((0,0,1600,121),fill=INK)
        d.text((42,19),'G7    /    ALLROUND     +     CRAZYFLIE BRUSHLESS',font=v.font(21,True),fill='#7bd7bf')
        d.text((40,49),'Direct pickup from a flat surface',font=v.font(46,True),fill=PAPER)
        d.text((1555,72),'PASSIVE    /    BENCH CONCEPT',font=v.font(21,True),fill=PAPER,anchor='rm')
        assembled = self.parts()+[v.piece(self.brick,BLUE)]
        im.paste(v.proj(assembled,[0,0,62],207,-61,18,(820,670),(.5,.5)),(8,136))
        air = self.parts(drone=False,spread=1,hardware=False)
        im.paste(v.proj(air,[21,0,61],151,-59,18,(714,626),(.5,.5)),(860,166))
        d.line((842,166,842,772),fill='#c1cfcd',width=2)
        for x,t in [(42,'01   /   Loaded'),(880,'02   /   Exploded view')]:
            d.text((x,147),t,font=v.font(24,True),fill=INK)
        for x,c,t in [(42,BLUE,'Flat keel brick'),(310,GOLD,'Mount'),(491,GREEN,'Spine'),(674,ORANGE,'Forks'),
                      (845,PURPLE,'Long guides'),(1109,TEAL,'Short heels')]:
            d.rounded_rectangle((x,808,x+25,833),radius=4,fill=tuple(c))
            d.text((x+37,806),t,font=v.font(23,True),fill=INK)
        d.rectangle((0,870,1600,1060),fill='#e1e9e6')
        for x,t,s in [(42,'01    Lower','Guide the four toes through the slots.'),
                      (569,'02    Slide and lift','Shift 6.4 mm under the crests, then lift.'),
                      (1082,'03    Release','Seat the brick, lower 4 mm, slide back.')]:
            d.text((x,904),t,font=v.font(26,True),fill=INK)
            d.text((x,950),s,font=v.font(22),fill=INK)
        d.text((42,1009),'CAD illustration   /   Both long sides must stay clear. The blue brick has modified feet and slots.',font=v.font(20),fill='#48656c')
        im.save(self.out/'assembly.png')

    def assembly(self):
        v = self.v
        for i in range(100):
            spread = 1-np.clip((i-20)/61,0,1)
            items = self.parts(drone=False,spread=spread,hardware=False)
            yield v.title(v.proj(items,[20,0,62],310,-66+i*.27,16),
                          '07    /    HAND ASSEMBLY','Fit the guides below the two orange forks',
                          'Long violet guides at the short end of the spine. Short teal heels at the far end.')
        for i in range(140):
            a,b,c,d,e = [np.clip((i-k)/20,0,1) for k in (8,34,60,86,112)]
            unload = np.clip((i-80)/6,0,1)
            delta = np.array([-6.4*(1-b+d),0,18*(1-a)-4+4*c-4*unload+22*e])
            pieces = self.parts(delta,drone=False,hardware=False)+[v.piece(self.brick,BLUE)]
            label = ['Enter the slots','Slide under the crests','Take the weight','Unload and reverse','Withdraw'][
                sum(i>=n for n in (34,60,80,112))]
            yield v.title(v.proj(pieces,[-9,-25,61],89,-82,7),
                          '07    /    KEYWAY DETAIL    •    IDEAL CAD MOTION',label,
                          'The brick is the reference. Lower the fork by 4 mm after seating. Reverse the 6.4 mm slide.')

    def replay(self,record):
        v = self.v
        placed,target,base = S.landing('stack')
        end = S.F.seat_pose(S.P,target)[0]
        start = end*np.array([1,0,0])-[0,236,0]
        setup = [v.piece(self.table,[181,196,193],start)]
        setup.extend(v.piece(self.brick,[155,168,160],S.F.seat_pose(S.P,b)[0]) for b in placed)
        baseparts = C.B.base(S.F,S.P,base[1]-base[0])[0]
        bed = trimesh.util.concatenate([trimesh.convex.convex_hull(q) for q in baseparts])
        setup.append(v.piece(bed,[109,127,137],[58*base[0],0,0]))
        row = record['inputs']
        for i,(phase,coords) in enumerate(record['frames']):
            q = np.array(coords)
            r = S.matrix(q[10:14])
            pos = q[7:10]*1000
            pieces = setup+[v.piece(self.brick,BLUE,q[:3]*1000,S.matrix(q[3:7]))]+self.parts(pos-r@G.ZERO,r)
            if phase in ('pickup','retreat','backout'):
                view = v.proj(pieces,start+[0,0,95],490,-64,13)
                if pos[2] > 198:
                    view = v.proj(pieces,start+[0,0,155],761,-64,12)
            elif phase in ('carry','brake','approach'):
                view = v.proj(pieces,(start+end)/2+[0,0,142],887,-18,12)
            else:
                view = v.proj(pieces,end+[0,0,75],408 if phase!='withdraw' else 595,-69,12)
            line = 'Pickup error (%+.1f, %+.1f) mm     Planned stack offset (%+.1f, %+.1f) mm     t = %.2f s' % (
                row['pick_x_mm'],row['pick_y_mm'],row['place_x_mm'],row['place_y_mm'],i*.04)
            yield v.title(view,'07    /    MUJOCO    •    SIMULATED, UNCALIBRATED CONTACT    /    FIXED LOWER COURSE',
                          'Stack    /    '+phase.capitalize(),line,
                          f"CASE {row['i']}    /    {record['outcome'].upper()}")


def main():
    from cycle7 import trial
    out = directory('visual')
    start = time.monotonic()
    d = Drawing(out)
    d.poster()
    if '--poster' in sys.argv:
        return
    d.v.write_video('assembly.mp4',d.assembly())
    records = []
    with gzip.open(HERE/'results/confirm/rows.jsonl.gz','rt') as f:
        rows = list(map(json.loads,f))
    for label in ('pass','proof rejection','failed retreat'):
        candidates = [r for r in rows if r['outcome']==label]
        if not candidates:
            continue
        row = max(candidates,key=lambda r:np.hypot(r['inputs']['pick_x_mm'],r['inputs']['pick_y_mm']))
        frames = []
        result = trial(row['inputs'],frames)
        assert result['outcome']==row['outcome'] and result['pickup']==row['pickup']
        records.append(dict(result,frames=frames))
    with gzip.open(out/'frames.json.gz','wt') as f:
        json.dump(records,f,allow_nan=False)
    d.v.write_video('cycles.mp4',(im for r in records for im in d.replay(r)),fps=25)
    save(out/'render.json',dict(seconds=time.monotonic()-start,
                                cases=[r['inputs']['i'] for r in records]))


if __name__=='__main__':
    main()
