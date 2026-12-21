"""Project shaded CAD meshes and encode video frames."""
import ctypes as ct
import sys
import subprocess
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from functools import cache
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

def write_video(path,frames,fps=24):
    cmd=['ffmpeg','-loglevel','error','-threads','1','-y','-f','rawvideo','-pix_fmt','rgb24','-s','1280x720','-r',str(fps),'-i','-','-c:v','libx264','-threads','2','-preset','veryfast','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(path)]
    with subprocess.Popen(cmd,stdin=subprocess.PIPE) as p:
        for im in frames:
            p.stdin.write(im.tobytes())
        p.stdin.close()
        if p.wait():
            raise RuntimeError(cmd)
