"""Resolve circular toolpaths and measure clear diameters, conservatively assuming a 0.42 mm track."""
from collections import defaultdict
from pathlib import Path
import json
import sys
import re
import math
from xml.etree import ElementTree as ET
from zipfile import ZipFile
import numpy as np
from shapely import LineString,Point
from PIL import Image,ImageDraw
from g6_media import font,INK
from g6_review import HERE,D,S

def segments(lines,default=None):
    x=y=z=0.
    oid=None
    cat=''
    for line in lines:
        if line.startswith('; start printing object'):
            oid=int(line.split(':')[-1])
        elif line.startswith('; stop printing object'):
            oid=None
        elif line.startswith('; Z_HEIGHT:'):
            if default:
                oid=default
            z=float(line.split(':')[-1])
        elif line.startswith('; FEATURE:'):
            cat=line.split(':')[-1].strip()
        elif line.startswith(('G1 ','G0 ','G2 ','G3 ')) and ('X' in line or 'Y' in line):
            q={k:float(v) for k,v in re.findall(r'([XYEIJ])(-?[0-9.]+)',line.split(';')[0])}
            a,b=x,y
            x,y=q.get('X',x),q.get('Y',y)
            if not oid or q.get('E',0)<=0:
                continue
            if line.startswith(('G2 ','G3 ')) and ('I' in q or 'J' in q):
                i,j=q.get('I',0),q.get('J',0)
                cx,cy=a+i,b+j
                r=math.hypot(i,j)
                u=math.atan2(-j,-i)
                da=(math.atan2(y-cy,x-cx)-u)%(2*math.pi)
                if line.startswith('G2 '):
                    da-=2*math.pi
                theta=np.linspace(u,u+da,max(8,int(abs(da)*16)))
                coords=np.column_stack([cx+r*np.cos(theta),cy+r*np.sin(theta)])
            else:
                coords=np.array([[a,b],[x,y]])
            yield oid,z,cat,coords


def main(folder):
    dest=HERE/'print'
    with ZipFile(dest/'gripper6.3mf') as mf:
        xml=ET.fromstring(mf.read('3D/3dmodel.model'))
    transforms={int(item.attrib['objectid'])+100:np.fromstring(item.attrib['transform'],sep=' ').reshape(4,3)
                for item in xml.findall('.//{*}item')}
    zones=[(102,'Arm pivot and toe',1,0.84),(110,'Hub slot and axle',1,.84),(116,'M2 pad pair',1,2.76),
           (140,'Rocker axle',5,6.6),(144,'Coupon',6,.84)]
    p=D.Params()
    def offset(shape):
        a,b,c,d=shape.bounds
        return [-(a+c)/2,-(b+d)/2]
    checks={102:np.array([[0.,0.],[8.,3.5],[-14.5,-5.]])+offset(D.arm_profile(p)),
            110:np.array([[0.,0.],[8.,3.5],[-8.,3.5]])+offset(D.hub_profile(p)),
            116:np.array([[0.,15.],[0.,-15.]]),
            140:np.array([[0.,0.]])+offset(S.lever_profile(S.StationParams())),
            144:np.array([[u-23,0.] for u in (5,14,23,32,41)])}
    im=Image.new('RGB',(1540,930),'#eff4f5')
    d=ImageDraw.Draw(im)
    d.text((32,23),'Toolpath sections    /    Bambu Studio X2D',font=font(32,True),fill=INK)
    d.text((33,68),'Object-labelled extrusion. Circular arcs resolved. Teal walls, slate fill, gold inspection points.',font=font(21),fill=INK)
    out={}
    for idx in [1,5,6]:
        data=defaultdict(list)
        with (folder/f'plate_{idx}.gcode').open() as file:
            for oid,z,ft,q in segments(file,144 if idx==6 else None):
                if oid not in checks:
                    continue
                mat=transforms[oid]
                off=np.array([(idx-1)%3*307.2,-((idx-1)//3)*307.2])
                local=(q+off-mat[-1,:2])@mat[:2,:2].T
                data[oid].append((z,ft,local))
        for k,(oid,title,j,h) in enumerate(zones):
            if idx!=j:
                continue
            lines=data[oid]
            assert lines,oid
            actual=min({v[0] for v in lines},key=lambda z:abs(z-h))
            show=[(ft,q) for z,ft,q in lines if z==actual]
            allpts=np.concatenate([q for _,q in show])
            minx,miny=allpts.min(axis=0)
            maxx,maxy=allpts.max(axis=0)
            x,y=[(28,115),(787,115),(1161,115),(28,584),(835,584)][k]
            w,b=[(735,436),(352,436),(352,436),(780,308),(680,308)][k]
            d.rounded_rectangle((x,y,x+w,y+b),radius=10,fill='white')
            d.text((x+20,y+16),title,font=font(23,True),fill=INK)
            d.text((x+20,y+49),f'Plate {idx}    /    z = {actual:.2f} mm',font=font(18),fill='#416278')
            scale=min((w-44)/(maxx-minx),(b-105)/(maxy-miny))
            def pts(p):
                return ((p-[(minx+maxx)/2,(miny+maxy)/2])*[scale,-scale]+[x+w/2,y+b/2+37]).tolist()
            for ft,q in show:
                d.line([tuple(v) for v in pts(q)],fill='#16807d' if 'wall' in ft.lower() else '#476078',width=max(1,int(scale*.34)))
            estimate=[]
            for centre in checks[oid]:
                u,v=pts(centre)
                estimate.append(round(min(Point(centre).distance(LineString(q)) for _,_,q in lines)*2-.42,3))
                d.ellipse((u-3,v-3,u+3,v+3),fill='#e99324')
            out[title]=dict(label=oid,min_clear_mm_all_layers=estimate,display_z=actual,segment_count=len(show))
    im.save(dest/'toolpaths.png')
    (dest/'toolpaths.json').write_text(json.dumps(out,indent=2,allow_nan=False))
    print(out)


if __name__=='__main__':
    main(Path(sys.argv[1]))
