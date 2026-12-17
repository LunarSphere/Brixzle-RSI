"""Render final CAD and logged MuJoCo poses. Only the assembly sequence is keyframed."""
import argparse
import ctypes as C
import gzip
import json
import math
import subprocess
from pathlib import Path
from functools import lru_cache
import numpy as np
from PIL import Image,ImageDraw,ImageFont
import trimesh
from scipy.spatial.transform import Rotation as R
import g5_design as D
from g5_design import G,S,HERE

P=D.Params()
W,H,FPS=1152,720,15
COLORS=dict(jaw=0xe95728,hub=0x13797d,pin=0x39444e,tie=0x404e57,stub=0x525c62,plate=0x294d69,spine=0x26a293,leaf=0xe7bc19)
FONT='/System/Library/Fonts/Supplemental/Arial'
INK='#173041'
OFF='#f6f5ef'
PLATE=json.loads((HERE/'print/gripper5.json').read_text())
XC=PLATE['mount_x']


def init(tmp):
    global raster
    tmp.mkdir(exist_ok=False)
    dst=tmp/'raster.dylib'
    subprocess.run(['clang','-O3','-dynamiclib',str(HERE/'raster.c'),'-o',str(dst)],check=True)
    raster=C.CDLL(str(dst.absolute())).paint
    raster.argtypes=[C.c_void_p,C.c_void_p,C.c_int,C.c_int,C.c_void_p,C.c_int,C.c_void_p,C.c_int]
    raster.restype=None


def draw(items,center,span,title,subtitle,az=35,el=19,phys=False):
    sz=2
    w,h=sz*W,sz*H
    im=np.empty((h,w,3),dtype=np.uint8)
    im[:]=[246,245,239]
    depth=np.full((h,w),-np.inf,dtype=np.float32)
    ax,ex=map(math.radians,[az,el])
    forward=np.array([math.cos(ax)*math.cos(ex),math.sin(ax)*math.cos(ex),math.sin(ex)])
    right=np.array([-math.sin(ax),math.cos(ax),0])
    rot=np.array([right,np.cross(right,forward),forward]).T
    for mesh,col in items:
        vv=np.ascontiguousarray((mesh.vertices-center)@rot*(w/span)+[w/2,h*.54,0],dtype=np.float32)
        ff=np.ascontiguousarray(mesh.faces,dtype=np.int32)
        raster(im.ctypes.data,depth.ctypes.data,w,h,vv.ctypes.data,len(ff),ff.ctypes.data,col)
    img=Image.fromarray(im).resize((W,H),Image.Resampling.LANCZOS)
    d=ImageDraw.Draw(img)
    d.rectangle((0,0,W,76),fill=INK)
    d.rectangle((26,18,31,58),fill='#ffb342')
    d.text((49,14),title,font=ImageFont.truetype(FONT+' Bold.ttf',26),fill='white')
    d.text((50,44),subtitle,font=ImageFont.truetype(FONT+'.ttf',17),fill='#d5e4e4')
    d.text((1066,20),'G5',font=ImageFont.truetype(FONT+' Bold.ttf',35),fill='#ffb342')
    d.rectangle((0,H-31,W,H),fill=INK)
    d.text((29,H-26),'SIMULATED, UNCALIBRATED CONTACT     /     MuJoCo state replay' if phys else 'ILLUSTRATION     /     CAD geometry and equivalent leaf bend',font=ImageFont.truetype(FONT+' Bold.ttf',15),fill='white')
    return img


def base():
    """Use saved STL in its print frame. Restore the assembly transforms without re-tessellation."""
    out=[]
    def load(name):
        return trimesh.load_mesh(next((HERE/'gripper').glob(name+'-*.stl')))
    def align(m,mid):
        return m.apply_translation(np.array(mid)-m.bounds.mean(axis=0))
    def yz(q):
        return q.apply_transform(np.array([[0,0,1,0],[1,0,0,0],[0,1,0,0],[0,0,0,1]]))
    def origin(m,q):
        a,b,c,d=q.bounds
        return align(m,[(a+c)/2,(b+d)/2,0])
    for n,x,q in [('spring-hub',-3.6,D.hub(P)),('stop-hub',45.6,G.hub_profile(P))]:
        out.append(('frame','hub',yz(origin(load(n),q)).apply_translation([x,0,P.zp])))
    m=origin(load('spine'),G.spine_profile(P,XC))
    out.append(('frame','spine',m.apply_transform(trimesh.transformations.rotation_matrix(math.pi/2,[1,0,0])).apply_translation([0,0,P.zp])))
    out.append(('frame','plate',align(load('mount'),[XC,0,96.85])))
    def rod(x,y,z,l):
        return trimesh.creation.cylinder(radius=1,segment=[[x-l/2,y,z+P.zp],[x+l/2,y,z+P.zp]],sections=24)
    lengths=dict(G.rods(P))
    out.append(('frame','pin',rod(21,0,0,lengths['pin'])))
    for side,k in [('P',1),('M',-1)]:
        for x in D.stations(P)[side]:
            m=yz(origin(load('jaw'),D.arm_profile(P)))
            if k==-1:
                m.apply_scale([1,-1,1])
            out.append((side,'jaw',m.apply_translation([x,0,P.zp])))
        out.append((side,'tie',rod(21,k*P.tie_y,P.tie_z,lengths['tie '+side])))
        l=lengths['stub '+side]
        out.append((side,'stub',rod(P.stub_x-l/2,-k*P.push_y,P.push_z,l)))
    return out


@lru_cache(None)
def drone():
    parts=[]
    for k,color in [('frame',0x4d6068),('guards',0x3b4e5b),('props',0x598fa5)]:
        m=trimesh.load_mesh(G.REF/f"cf21B_{k}.stl")
        if m.extents.max()<1:
            m.apply_scale(1000.)
        parts.append((m,color))
    return parts


def airborne(a,b,at=(XC,0,100),q=(1,0,0,0),step=9,progress=1.,explode=False):
    rigid=R.from_quat(np.roll(q,-1)).as_matrix()
    def move(m):
        m.apply_translation([-XC,0,-100])
        m.vertices=m.vertices@rigid.T+at
        return m
    for team,n,mesh in AIR:
        si={'hub':0,'spine':1,'plate':2,'jaw':4,'pin':5,'tie':6,'stub':7}[n]
        if si>step:
            continue
        m=mesh.copy()
        t=0 if team=='frame' else a if team=='P' else -b
        m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(t),[1,0,0],[0,0,P.zp]))
        dx=1 if m.centroid[0]>20 else -1
        shift={'hub':[0,0,0],'spine':[0,0,17],'plate':[0,0,30],'jaw':[10*dx,0,-16],'pin':[-54,0,0],'tie':[-24,0,0],'stub':[24,0,0]}[n]
        m.apply_translation(np.array(shift)*(1-progress if si==step or explode else 0))
        yield move(m),COLORS[n]
    if step>=3:
        for i,angle in enumerate([a,b]):
            m=list(D.leaves(P,angle))[i]
            m.apply_translation([24*(1-progress) if step==3 or explode else 0,0,0])
            yield move(m),COLORS['leaf']
    if step>=8:
        for y in (-15,15):
            for radius,z,span in [(2,-5.8,1.6),(1,-1,8),(2.1,.85,1.2)]:
                part=trimesh.creation.cylinder(radius,span,sections=6 if z>0 else 24)
                part.vertices=(part.vertices+[0,y,z])@rigid.T+at+[0,0,35*(1-progress) if step==8 else 0]
                yield part,0xaba98b
        for mesh,col in drone():
            m=mesh.copy()
            m.vertices=m.vertices@rigid.T+at+[0,0,35*(1-progress) if step==8 else 0]
            yield m,col


@lru_cache(None)
def dock():
    def load(name):
        return trimesh.load_mesh(next((HERE/'station').glob('base-'+name+'-*.stl')))
    def move(m,mid):
        return m.apply_translation(np.array(mid)-m.bounds.mean(axis=0))
    # Nest z0 is 87 below the top of the stand at (70.5-1.5+4) mm.
    z0=-14.
    parts=[(move(load('nest'),[58,0,z0+50.2068/2]),0x7194a0),
           (move(load('plate'),[58+(123+XC-84.4)/2,0,z0]),0x709599),
           (move(load('see-saw-stand'),[58+109,0,z0+43.5]),0x62979d)]
    for side in (1,-1):
        for axis in (0,1):
            for k in (1,-1):
                m=load('rib')
                v=m.vertices.copy()
                r=v[:,0]-v[:,0].min()+65
                z=v[:,1]-v[:,1].min()+z0
                t=35.4*k+v[:,2]
                m.vertices=np.array([r*side,t,z] if not axis else [t,r*side,z]).T+[58+XC,0,0]
                parts.append((m,0xa8b8ba))
    return parts


def levers(angles):
    for k,angle in zip([-1,1],angles):
        m=trimesh.load_mesh(next((HERE/'station').glob('base-see-saw-x2.stl')))
        x,y,z=m.vertices.copy().T
        m.vertices=np.array([x-x.min()+59.5-105,z,y]).T
        m.apply_transform(trimesh.transformations.rotation_matrix(angle,[0,1,0]))
        yield m.apply_translation([58+105,k*11.5,69]),0x3a9685
        for dx in [-4.6,4.6]:
            nut=trimesh.creation.cylinder(radius=4.04,height=3.2,sections=6)
            nut.apply_transform(trimesh.transformations.rotation_matrix(math.pi/2,[1,0,0]))
            nut.apply_translation([144.5+dx-105,0,0])
            nut.apply_transform(trimesh.transformations.rotation_matrix(angle,[0,1,0]))
            yield nut.apply_translation([58+105,k*11.5,69]),0x333b45
    yield trimesh.creation.cylinder(radius=1,segment=[[163,-26.5,69],[163,26.5,69]]),0x303f4f


@lru_cache(None)
def support(layout):
    from g5_sim import T,F,B0,PLACES
    code=PLACES[layout]
    make=T.edge_layout if code in T.EDGE_CASES else T.rig_layout
    _,_,base=make(F.lattice(B0),code)
    parts,z0=G.B.base(F,B0,base[1]-base[0])
    return [(trimesh.convex.convex_hull(q+[base[0]*B0.U,0,0]),0x81939c) for q in parts]


def write_video(name,images):
    f=subprocess.Popen(['ffmpeg','-nostdin','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}','-r',str(FPS),'-i','-','-c:v','libx264','-threads','2','-crf','19','-pix_fmt','yuv420p',str(HERE/name)],stdin=subprocess.PIPE)
    for img in images:
        f.stdin.write(img.tobytes())
    f.stdin.close()
    if f.wait()!=0:
        raise RuntimeError('ffmpeg failed')


def assembly():
    steps=['Align the spring hub and stop hub','Seat the notched spine','Fit the mount with bosses upward','Feed the leaf roots into the spring hub','Mirror the four wing jaws','Insert the common pivot','Preload each paddle under a tie rod','Add the two station followers','Check the guard envelope']
    for i,title in enumerate(steps):
        for j in range(15):
            t=min(1,j/10)
            view=list(airborne(30,30,step=i,progress=t))
            yield draw(view,[16,0,80],178 if i<8 else 294,f'{i+1:02}    /    {title}','Assembly order   ·   motion illustrates part locations   ·   check clearances by hand',az=48,el=20)
    for angle in np.r_[np.linspace(30,0,32),np.zeros(12),np.linspace(0,30,32)]:
        yield draw(list(airborne(angle,angle,step=7)),[17,0,78],119,'Spring return    /    chord follower',
                   f'Jaws {angle:2.0f}°     ·     inferred tip displacement {D.flex(P,angle)["delta_mm"]:.1f} mm     ·     drone hidden',az=24,el=26)


def read(path):
    with gzip.open(path,'rt') as f:
        return json.load(f)


def replay(data):
    for snap in data:
        result=snap['result']
        r=result['input']
        for j,seq in enumerate(snap['frames']):
            if not seq:
                continue
            target=np.asarray(seq[-1]['bricks'][-1][0])
            for i,frame in enumerate(seq):
                pos=np.array(frame['drone'])
                items=list(airborne(*frame['a'],at=pos,q=frame['q']))
                for h,(p,q) in enumerate(frame['bricks']):
                    m=BRICK.copy()
                    m.vertices=m.vertices@R.from_quat(np.roll(q,-1)).as_matrix().T+p
                    items.append((m,0x2a8698 if h==len(frame['bricks'])-1 else 0x8c9fa4))
                if not j:
                    items+=dock()+list(levers(frame['lever']))
                    center=[90,0,95+max(0,pos[2]-150)*.82]
                    span=585
                else:
                    items+=support(r["layout"])
                    center=target+[-26,0,50+max(0,pos[2]-target[2]-108)*.36]
                    span=390+2.15*max(0,pos[2]-target[2]-108)
                title=('Dock and transit' if not j else r['layout'].capitalize())+'    /    '+frame['phase'].capitalize()
                if result['stiffness']!=1:
                    title='Spring rate ×'+str(result['stiffness'])+'    /    '+title
                prefix='pick_' if not j else 'place_'
                label=f'Radial input {math.hypot(r[prefix+"x_mm"],r[prefix+"y_mm"]):.1f} mm   ·   jaws {frame["a"][0]:.1f}°, {frame["a"][1]:.1f}°   ·   '+('cycle cleared' if result['complete'] else 'failed cycle')
                img=draw(items,center,span,title,label,az=47 if not j else 56,el=19,phys=True)
                if i in {0,next((k for k,fr in enumerate(seq) if fr['phase']==('unload' if j else 'rest')),len(seq)//2),len(seq)-1}:
                    checkpoints.append(img.copy())
                yield img
        for _ in range(10):
            yield img


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('out',type=Path)
    parser.add_argument('logs',type=Path,nargs='*')
    args=parser.parse_args()
    init(args.out)
    AIR=base()
    BRICK=trimesh.load_mesh(HERE.parent/'22-allround'/'fable_allround-A.stl')
    draw(list(airborne(0,0))+[(BRICK,0x2a8698)],[0,0,59],299,'Chord spring    /    loaded configuration','Four wing hooks   ·   two passive leaves   ·   original allround brick',az=50,el=10).save(HERE/'assembly.png')
    draw(list(airborne(22,22,step=7,progress=0,explode=True)),[12,0,80],210,'Assembly    /    exploded view','Orange jaws   ·   yellow springs   ·   graphite rods   ·   green spine and hubs',az=58,el=25).save(HERE/'assembly-guide.png')
    if args.logs:
        checkpoints=[]
        write_video('gripper5-simulation.mp4',replay(map(read,args.logs)))
        sheet=Image.new('RGB',(W,H*3//2))
        for i,img in enumerate(checkpoints[:6]):
            sheet.paste(img.resize((W//2,H//2)),((i%2)*W//2,(i//2)*H//2))
        sheet.save(HERE/'sequence.png')
    else:
        write_video('gripper5-assembly.mp4',assembly())
