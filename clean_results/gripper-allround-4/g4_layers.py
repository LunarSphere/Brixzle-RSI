"""Extract deposited segments, including Bambu circular arcs, at selected layers."""
import math
import sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from shapely import LineString
from g4_slice import ROOT
from collections import defaultdict
def read(path,chosen):
    layer=0
    x=y=0
    ft=''
    out=defaultdict(list)
    for line in path.open():
        if line.startswith('; CHANGE_LAYER'):
            layer+=1
        if line.startswith('; FEATURE: '):
            ft=line[11:].strip()
        if not layer or not line.startswith(('G1 ','G2 ','G3 ','G0 ')):
            continue
        words=line.split(';')[0].split()
        v={w[0]:float(w[1:]) for w in words[1:] if w[0] in 'XYEIJ'}
        a,b=x,y
        x=v.get('X',x)
        y=v.get('Y',y)
        if layer not in chosen or v.get('E',0)<=0 or (x,y)==(a,b):
            continue
        xy=np.array([[a,b],[x,y]])
        if 'I' in v or 'J' in v:
            c=xy[0]+[v.get('I',0),v.get('J',0)]
            radius=np.linalg.norm(xy[0]-c)
            t,u=np.arctan2(*(xy-c)[:,::-1].T)
            sign=1 if words[0]=='G3' else -1
            ang=np.linspace(t,t+sign*((u-t)*sign%(2*np.pi)),24)
            xy=c+radius*np.stack([np.cos(ang),np.sin(ang)],axis=1)
        out[layer].append((ft,xy))
    return out

def draw():
    base=Path(sys.argv[1])
    air=read(base/'plate_1.gcode',[1,6,11,19])
    brick=read(base/'plate_2.gcode',[380])
    fig,ax=plt.subplots(3,2,figsize=(12,9))
    for plot,(n,title,x,y,w,h) in zip(ax.flat,[(1,'Bed contact • fork',128,85,69,28),
            (6,'Heel and tip',156,80,13,14),(11,'Top skin and saddle slot',128,94,19,7),
            (6,'Half lap at long end',156,153,12,8),(19,'Boss and open screw bore',186,141,10,10),
            (380,'Keyway and flank • brick',116,104,30,15)]):
        paths=air[n] if n<100 else brick[n]
        plot.add_collection(LineCollection([q for _,q in paths],colors=['#d97b28' if 'Support' in ft else '#0b4965' for ft,_ in paths],linewidths=1.15))
        plot.set(xlim=(x-w/2,x+w/2),ylim=(y-h/2,y+h/2),title=f'{title}     /     layer {n}')
        plot.set_aspect('equal')
        plot.grid(alpha=.12)
    fig.suptitle('G4   /   X2D printed paths in local plate coordinates, mm',fontweight='bold')
    fig.tight_layout()
    fig.savefig(ROOT/'print/slice/toolpaths.png',dpi=130)
    vals=[]
    for i in sorted(air):
        for y in (111,141):
            dist=min(LineString(q).distance(__import__('shapely').Point(186,y)) for _,q in air[i])
            vals.append((i,y,round(dist,4)))
    print(vals)
if __name__=='__main__':
    draw()
