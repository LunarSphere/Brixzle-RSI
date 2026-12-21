"""Overlay exact CAD on the saved MuJoCo traces or render the manual assembly sequence.
Compile raster.c to the run directory first. No OpenGL or drone connection.
"""
import ctypes as ct
import json
import sys
import subprocess
from pathlib import Path
import math
import numpy as np
import trimesh as tm
from PIL import Image,ImageDraw,ImageFont
from functools import cache
import g4_sim as S
C=S.C
H=C.HERE
LIB=ct.CDLL(str(Path(sys.argv[1])/'raster.dylib'))
LIB.render.argtypes=[ct.c_int,ct.c_int,ct.c_void_p,ct.c_void_p,ct.c_int,ct.c_void_p,ct.c_void_p]
W,HGT=1280,720
PAPER='#f4f4ef'
INK='#122b39'
RED='#bc482b'
COLORS=[[237,171,57],[25,131,122],[242,99,47],[242,99,47]]
BLUE=[47,130,177]
STEEL=[100,129,144]
METAL=[119,100,173]
IDENTITY=np.eye(3)
ZERO=np.zeros(3)

@cache
def font(size,bold=False):
    return ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial'+(' Bold' if bold else '')+'.ttf',size)

def piece(m,col,offset=ZERO,r=IDENTITY):
    return (m,col,np.asarray(offset,float),r)

def proj(meshes,target,span,az=-64,el=23,res=(W,HGT),shift=(.5,.53)):
    a,e=np.deg2rad([az,el])
    viewer=np.array([np.cos(e)*np.cos(a),np.cos(e)*np.sin(a),np.sin(e)])
    right=np.array([-np.sin(a),np.cos(a),0])
    up=np.cross(viewer,right)
    M=np.stack([right,-up,viewer]).T
    light=np.array([-.2,-.4,.83])
    w,h=res
    rgb=np.full((h,w,3),[244,244,239],dtype=np.uint8)
    z=np.full((h,w),-1e8,dtype=np.float32)
    for m,col,offset,r in meshes:
        v=(m.vertices@r.T+offset-target)@M
        v[:,:2]=v[:,:2]*(w/span)+np.array([w,h])*shift
        tris=np.ascontiguousarray(v[m.faces],dtype=np.float64)
        normal=m.face_normals@r.T
        shade=.50+.37*np.maximum(normal@light,0.)+.19*np.abs(normal@viewer)
        colors=np.ascontiguousarray(shade[:,None]*np.array(col)+7,dtype=np.float64)
        LIB.render(w,h,rgb.ctypes.data,z.ctypes.data,len(tris),tris.ctypes.data,colors.ctypes.data)
    edge=np.zeros(z.shape,bool)
    for ax in (0,1):
        edge|=(z-np.roll(z,1,axis=ax)>1)
    rgb[edge]=(rgb[edge]*.77).astype(np.uint8)
    return Image.fromarray(rgb)

def title(im,tag,headline,foot,meta=''):
    d=ImageDraw.Draw(im)
    d.rectangle((0,0,W,86),fill=INK)
    d.text((34,16),tag,font=font(17,True),fill='#6ed4bb')
    d.text((34,40),headline,font=font(31,True),fill=PAPER)
    if meta:
        d.text((W-34,46),meta,font=font(17,True),fill=PAPER,anchor='rm')
    d.rectangle((0,HGT-53,W,HGT),fill='#e3e7e4')
    d.text((34,HGT-39),foot,font=font(21),fill=INK)
    return im

def data():
    global air,drone,brick,station,screws,nuts
    air=[C.D.to_mesh(q) for q in C.air_parts()]
    drone=[tm.load(C.D.REF/f'cf21B_{n}.stl') for n in ('frame','guards','props')]
    brick=tm.load(H/'brick/keyway-brick-x1.stl')
    station=[C.D.to_mesh(q) for q in C.station_parts()]
    screws=[]
    nuts=[]
    for y in [-15,15]:
        pos=[C.XC,y,89]
        head=tm.creation.cylinder(radius=2,height=1.6).apply_translation([0,0,-.8])
        shank=tm.creation.cylinder(radius=1,height=8).apply_translation([0,0,4])
        screws.append(tm.util.concatenate([head,shank]).apply_translation(pos))
        nuts.append(tm.creation.cylinder(radius=2.2,height=1.2,sections=6).apply_translation([C.XC,y,94.8]))

def head(trans=ZERO,rot=IDENTITY,show_drone=True,screw=0,explode=ZERO):
    parts=[]
    for i,m in enumerate(air):
        off=np.array(([0,0,18*explode[0]],[0,0,0],[-21*max(0,2*explode[1]-1),0,-20*explode[1]],[21*max(0,2*explode[2]-1),0,-20*explode[2]])[i])
        parts.append(piece(m,COLORS[i],trans+rot@off,rot))
    if show_drone:
        parts += [piece(m,c,trans+rot@S.ZERO,rot) for m,c in zip(drone,([44,58,67],[76,92,107],[116,171,148]))]
    if screw is not None:
        for sign,group in ((-1,screws),(1,nuts)):
            for m in group:
                parts.append(piece(m,METAL,trans+rot@[0,0,sign*screw],rot))
    return parts

def opening(i):
    tag='04    /    KEYWAY FORK     •     ASSEMBLY ILLUSTRATION'
    def frac(start,n=30):
        f=min(1,max(0,(i-start)/n))
        return f*f*(3-2*f)
    if i<133:
        # Bring forks up into the spine from below. Fit the plate last.
        exploded=[1-frac(94),1-frac(19),1-frac(56)]
        parts=head(show_drone=False,screw=None,explode=exploded)
        labels=['01    Four printed parts','02    Seat the short-end fork','03    Match the second fork','04    Fit the mount']
        label=labels[sum(i>=v for v in (19,56,94))]
        return title(proj(parts,[20,0,73],255,-60+i*.12,22),tag,label,'Gold  /  mount       Green  /  spine       Orange  /  two identical forks       •       Square both forks before bonding.')
    if i<222:
        parts=head(show_drone=False,screw=18*(1-frac(167)))
        parts.extend(piece(m,c,S.ZERO+[0,0,34*(1-frac(133))]) for m,c in zip(drone,([44,58,67],[76,92,107],[121,177,145])))
        return title(proj(parts,[2,0,94],261,-49,13),tag,'05    Check the fit on an inert fixture','Two nylon M2 x 8 screws enter from below. Confirm nut and deck clearance separately. No powered test.')
    i0=frac(222,38)
    j=frac(260,25)
    k=frac(285,18)
    l=frac(327,20)
    a=frac(347,28)
    b=frac(375,32)
    dx=-6.4*(1-j+a)
    z=22*(1-i0)-4+4*k-4*l+22*b
    parts=head(np.array([dx,0,z]),show_drone=False)+[piece(brick,BLUE)]
    labels=['06    Enter through four keyways','07    Translate +6.4 mm','08    Lift into the crests','09    Unload 4 mm','10    Reverse 6.4 mm','11    Clear vertically']
    return title(proj(parts,[6,0,56],278,-68,14),tag,labels[sum(i>=v for v in (260,285,327,347,375))],'Manual motion relative to the brick. It must be fully supported before the reverse stroke.')

def write_video(name,frames,fps=24):
    cmd=['ffmpeg','-loglevel','error','-threads','1','-y','-f','rawvideo','-pix_fmt','rgb24','-s','1280x720','-r',str(fps),'-i','-','-c:v','libx264','-threads','2','-preset','veryfast','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(H/name)]
    with subprocess.Popen(cmd,stdin=subprocess.PIPE) as p:
        for im in frames:
            p.stdin.write(im.tobytes())
        p.stdin.close()
        if p.wait():
            raise RuntimeError(cmd)

def drawing():
    opening(2).save(H/'assembly-guide.png')
    parts=head()+[piece(brick,BLUE)]
    title(proj(parts,[2,0,57],362,-63,18),'04    /    CAD ASSEMBLY','Under the guards','Dark grey  /  envelope meshes        Gold  /  mount        Green  /  spine        Orange  /  forks        Blue  /  keyway brick').save(H/'assembly.png')
    opening(305).save(H/'mechanism.png')
    title(proj([piece(q,STEEL) for q in station]+[piece(brick,BLUE)],[0,0,67],610,-66,30),'04    /    RECEIVER','Slide along the two saddle pairs','Tall saddles support the landing struts. Narrow end stops bound the stroke. Tilt and lateral position remain free.').save(H/'station/receiver.png')
    out=Image.new('RGB',(1280,720),PAPER)
    for i,(x,z,msg) in enumerate([(-6.4,8,'1    Approach'),(-6.4,-4,'2    Insert'),(0,-4,'3    Slide'),(0,0,'4    Carry'),(-6.4,-4,'5    Unload and reverse'),(-6.4,16,'6    Withdraw')]):
        tile=proj(head(np.array([x,0,z]),show_drone=False,screw=None)+[piece(brick,BLUE)],[-10,-26,61],56,-87,5,(413,229))
        col=(i%3)*423+7
        row=123+i//3*277
        out.paste(tile,(col,row))
        ImageDraw.Draw(out).text((col+8,row-24),msg,fill=INK,font=font(19,True))
    title(out,'04    /    KEYWAY DETAIL','No hinges or springs','Front wing detail. First lower the unloaded fork by 4 mm, then reverse through the slots.').save(H/'sequence.png')
    write_video('gripper4-assembly.mp4',(opening(i) for i in range(420)))

def replay(record):
    row=record['input']
    layout=row['layout']
    placed,target,base=S.landing(layout)
    end=S.F.seat_pose(S.P,target)[0]
    start=end*np.array([1,0,0])-[0,236,0]
    stat=[piece(q,STEEL,start) for q in station]
    static=[piece(brick,[155,168,160],S.F.seat_pose(S.P,b)[0]) for b in placed]
    base_parts=C.B.base(S.F,S.P,base[1]-base[0])[0]
    base_mesh=tm.util.concatenate([tm.convex.convex_hull(v) for v in base_parts])
    static.append(piece(base_mesh,[109,127,137],[58*base[0],0,0]))
    name='PASS' if record['outcome']['cycle'] else 'FAIL'
    for i,(phase,q) in enumerate(record['frames']):
        q=np.asarray(q)
        pos=q[-7:-4]*1e3
        rot=S.matrix(q[-4:])
        obj=q[:3]*1e3
        parts=stat+static+[piece(brick,BLUE,obj,S.matrix(q[3:7]))]+head(pos-rot@S.ZERO,rot)
        if phase in ('settle','unload','back out','withdraw'):
            view=proj(parts[len(stat):],end+[0,0,54],342,-73,13)
        elif phase in ('slide','take-up'):
            view=proj(parts[:2]+parts[len(stat):],start+[0,0,48],304,-70,17)
        elif phase in ('carry','brake','approach stack'):
            view=proj(parts,(start+end)/2+[0,0,135],930,-18,16)
        else:
            view=proj(parts,start+[0,0,132],870,-46,17)
        txt='Initial XY (%+.1f, %+.1f) mm      Destination (%+.1f, %+.1f) mm      t = %.2f s' % (row['pick_x_mm'],row['pick_y_mm'],row['place_x_mm'],row['place_y_mm'],i*.05)
        yield title(view,'04    /    MUJOCO    •    SIMULATED, UNCALIBRATED CONTACT     /    FIXED SUPPORTS',layout.upper()+'    /    '+phase.capitalize()+('    •    guides hidden' if phase in ('slide','take-up') else ''),txt, f'CASE {row["i"]}    /    {name}')

def movie():
    def generate():
        for i in [0,1]:
            record=json.loads((H/f'results/replay{i}.json').read_text())
            for frame in replay(record):
                yield frame
            frame.save(H/f'results/end{i}.png')
            for _ in range(18):
                yield frame
    write_video('gripper4-simulation.mp4',generate(),20)

if __name__=='__main__':
    data()
    if len(sys.argv)>2:
        movie()
    else:
        drawing()
