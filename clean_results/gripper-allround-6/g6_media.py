"""Software depth-buffer rendering of the actual triangles and saved MuJoCo states."""
import math
import gzip
from functools import lru_cache
import json
import subprocess
import sys
from time import monotonic
import numpy as np
import trimesh
from numba import njit
from PIL import Image,ImageDraw,ImageFont
from scipy.spatial.transform import Rotation as Rot

from g6_review import HERE,meshes,D,S

P=D.Params()
W,H=1120,700
INK='#102d3d'
C={'P':'e85b32','M':'158584','frame':'efb43c','rod':'344954','brick':'517bb6',
   'support':'9dbad5','station':'9fb1b8','lever':'9152a4','drone':'263d4b'}
I=np.eye(3)
def rgb(hexstr):
    return np.array(list(bytes.fromhex(hexstr)),float)

@lru_cache(None)
def font(size,bold=False):
    for f in ('/System/Library/Fonts/Supplemental/Arial'+(' Bold' if bold else '')+'.ttf','/System/Library/Fonts/Helvetica.ttc'):
        try:
            return ImageFont.truetype(f,size)
        except OSError:
            pass
    return ImageFont.load_default()


@njit(cache=True)
def paint(view,depth,pts,tri,colours):
    h,w,_=view.shape
    for t in range(len(tri)):
        a,b,c=tri[t]
        x,y,z=pts[a]
        x1,y1,z1=pts[b]
        x2,y2,z2=pts[c]
        u,v=x1-x,y1-y
        U,V=x2-x,y2-y
        den=u*V-v*U
        if den>=-1e-7:
            continue
        for j in range(max(0,math.ceil(min(y,y1,y2))),min(h,math.floor(max(y,y1,y2))+1)):
            for i in range(max(0,math.ceil(min(x,x1,x2))),min(w,math.floor(max(x,x1,x2))+1)):
                s=((i-x)*V-(j-y)*U)/den
                r=(u*(j-y)-v*(i-x))/den
                if s>=-1e-6 and r>=-1e-6 and s+r<=1.000001:
                    k=z+s*(z1-z)+r*(z2-z)
                    if k>depth[j,i]:
                        depth[j,i]=k
                        view[j,i,0]=colours[t,0]
                        view[j,i,1]=colours[t,1]
                        view[j,i,2]=colours[t,2]


def render(items,centre,width,angle=-57,elev=17,w=W,h=H):
    x=math.radians(angle)
    e=math.radians(elev)
    eye=np.array([math.cos(x)*math.cos(e),math.sin(x)*math.cos(e),math.sin(e)])
    right=np.array([-math.sin(x),math.cos(x),0])
    camera=np.column_stack([right,-np.cross(eye,right),eye])
    view=np.full((h,w,3),[241,245,245],dtype='uint8')
    depth=np.full((h,w),-1e5,dtype=float)
    L=np.array([-.35,-.5,.81])
    for m,colour,R,T in items:
        p=(m.vertices@(R.T@camera)+(np.asarray(T)-centre)@camera)*(w/width)+[w/2,h*.525,0]
        if p[:,0].max()<0 or p[:,0].min()>=w or p[:,1].min()>=h or p[:,1].max()<0:
            continue
        n=m.face_normals@R.T
        intensity=.62+.43*np.maximum(0,n@L)+.1*np.maximum(0,n@eye)
        colour_map=np.clip(rgb(C.get(colour,colour))[None,:]*intensity[:,None],0,255).astype('uint8')
        paint(view,depth,np.asarray(p),m.faces.view(np.ndarray),colour_map)
    edge=(np.abs(depth-np.roll(depth,1,0))>5)|(np.abs(depth-np.roll(depth,1,1))>5)
    view[edge]=(view[edge]*.74).astype('uint8')
    return Image.fromarray(view)


def label(image,title,sub,bottom='G6     /     GRAVITY RETURN',tag='CAD'):
    d=ImageDraw.Draw(image)
    d.rectangle((0,0,W,82),fill=INK)
    d.text((30,12),title,font=font(29,True),fill='white')
    d.text((31,51),sub,font=font(18),fill='#c3d9df')
    d.rounded_rectangle((W-163,19,W-24,61),radius=5,fill='#efb43c')
    d.text((W-93,40),tag,anchor='mm',font=font(17,True),fill=INK)
    d.rectangle((0,H-44,W,H),fill='white')
    d.text((28,H-31),bottom,font=font(16,True),fill=INK)
    return image


@lru_cache(None)
def components():
    pieces=[]
    for k,items in meshes(P).items():
        for n,m in items:
            group=0 if n.startswith('hub') else 1 if n=='spine' else 2 if n=='plate' else 3 if n.startswith('arm') else 4 if n=='pin' else 5 if n=='tie' else 6
            pieces.append((group,k,n,m,'rod' if n in ('tie','stub','pin') else k))
    for y in [-15,15]:
        for t,r,z,l in [('head',2,-5.8,1.6),('bolt',1,-1,8),('nut',2.2,.85,1.2)]:
            m=trimesh.creation.cylinder(r,l,sections=6 if t=='nut' else 32).apply_translation([D.offset_x(P),y,z-P.pin_z])
            pieces.append((7,'frame',t,m,'rod'))
    return pieces


@lru_cache(None)
def drone():
    rows=[]
    for k in ('guards','frame','props'):
        m=trimesh.load(D.REF/f'cf21B_{k}.stl')
        if m.extents.max()<1:
            m.apply_scale(1000)
        rows.append((m,'drone' if k!='props' else '85959d'))
    return rows


def parts(a,b,origin=None,R=I,step=8,t=1.,spread=False,aircraft=False):
    if origin is None:
        origin=np.array([0,0,0.])
    items=[]
    for i,k,n,m,c in components():
        if i>step:
            continue
        sign=(1 if m.center_mass[0]>21 else -1)
        side=1 if k=='P' else -1
        move=[[sign*8,0,0],[0,0,20],[0,0,35],[sign*(25 if k=='P' else 11),0,0],
              [-46,0,0],[0,side*13,12],[29,0,-2],[0,0,11 if n=='nut' else -10]][i]
        f=1 if spread else (1-t if step==i else 0)
        if not spread and i in (4,5):
            move=[-68,0,0]
        angle={'P':a,'M':-b,'frame':0}[k]
        items.append((m,c,R@Rot.from_euler('x',angle,degrees=True).as_matrix(),origin+R@(np.asarray(move)*f)))
    if aircraft:
        for m,c in drone():
            items.append((m,c,R,origin+R@np.array([D.offset_x(P),0,-P.pin_z])))
    return items


@lru_cache(None)
def brick():
    return trimesh.load(HERE.parent/'22-allround/fable_allround-A.stl')


@lru_cache(None)
def station_parts():
    s=S.StationParams()
    q=lambda name,count: trimesh.load(HERE/'station'/f'{name}-x{count}.stl')
    floor=S.nest(s)[1]
    ox=D.offset_x(P)
    lever=s.lever_x[1]
    fixed=[(q('nest',1),'station',I,np.array([0,0,floor])),
           (q('base',1),'778c98',I,np.array([(ox-84.4+lever+18)/2,0,floor-2])),
           (q('see-saw-stand',1),'station',I,np.array([lever+4,0,floor]))]
    rib=q('rib',8)
    shape=S.unary_union(S.rib_pieces(P,s,floor))
    u,v,U,V=shape.bounds
    for a in (0,90,180,270):
        R=Rot.from_euler('z',a,degrees=True).as_matrix()
        for sign in [-1,1]:
            fixed.append((rib,'a3b5bc',R@Rot.from_euler('x',90,degrees=True).as_matrix(),
                          R@np.array([(u+U)/2,sign*S.MOTOR_XY+s.rib_t/2,(v+V)/2])+[ox,0,0]))
    fixed.append((trimesh.creation.cylinder(1,segment=[[lever,-26.5,69],[lever,26.5,69]]),'rod',I,np.zeros(3)))
    rocker=q('see-saw',2)
    f,mid,w=s.lever_x
    rocker.apply_translation([(f+w+s.lobe_mm/2)/2-mid,0,-s.lever_w/2])
    return fixed,rocker


def station(origin,angles=(0.,0.)):
    fixed,rocker=station_parts()
    items=[(m,c,r,o+origin) for m,c,r,o in fixed]
    for a,y in zip(angles,[-11.5,11.5]):
        R=Rot.from_euler('y',a).as_matrix()@Rot.from_euler('x',90,degrees=True).as_matrix()
        items.append((rocker,'lever',R,origin+[105,y,69]))
    return items


def rotation(pose):
    return Rot.from_quat(np.roll(pose[3:],-1)).as_matrix()


def replay(pose,orig):
    Dp=pose['drone']
    R=rotation(Dp)
    origin=np.array(Dp[:3])*1000+R@[-D.offset_x(P),0,P.pin_z]
    a,b=np.degrees(pose['arms'])
    items=parts(a,b,origin,R,aircraft=True)+station(orig,pose['levers'])
    for i,br in enumerate(pose['bricks']):
        items.append((brick(),'brick' if i==len(pose['bricks'])-1 else 'support',rotation(br),np.array(br[:3])*1000))
    return items,origin


def video(path,images,fps=18):
    proc=subprocess.Popen(['ffmpeg','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}','-r',str(fps),'-i','-','-an','-c:v','libx264','-threads','2','-preset','fast','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(path)],stdin=subprocess.PIPE)
    for image in images:
        proc.stdin.write(image.tobytes())
    proc.stdin.close()
    assert proc.wait()==0


STEPS=['Align the two slotted hubs','Seat the spine in both hubs','Fit the plate with its bosses up',
       'Alternate outer P and inner M hooks','Slide the axle through all six eyes','Bond each tie through its two arms',
       'Fit both stubs at the +X end','Fit the two nylon screw sets']
KEY='ORANGE   outer pair        TEAL   inner pair        GOLD   carrier        GRAPHITE   carbon or fastener'


def stills():
    label(render(parts(0,0,spread=True),[21,0,16],224,-60,19),'01    /    Parts before bonding','Four identical arms face in pairs. The central axle is fixed only to the hubs.',KEY,'EXPLODED').save(HERE/'assembly-guide.png')
    items=parts(0,0,np.array([0,0,P.zp]),aircraft=True)+[(brick(),'brick',I,np.zeros(3))]
    label(render(items,[0,0,61],300,-64,13),'G6    /    Integral gravity returns','Aboard the guarded Brushless with the original 22-allround. No steel, springs or powered latch.',KEY).save(HERE/'assembly.png')
    img=Image.new('RGB',(W,H),'white')
    for i,(a,z) in enumerate([(0,0),(30,3.5)]):
        m=parts(a,a,np.array([0,0,76-z]))+[(brick(),'brick',I,np.zeros(3))]
        crop=render(m,[0,0,51],124,0,0,w=560,h=560)
        img.paste(crop,(i*560,85))
    label(img,'02    /    At the wing','Axial views. The raised return lobes pass above the opposite wing and rotate down as the toes swing clear.',
          'LEFT   suspended with hooks shut                                               RIGHT   3.5 mm descent and 30° open').save(HERE/'mechanism.png')
    img=render(station(np.zeros(3))+[(brick(),'brick',I,np.zeros(3))],[21,0,98],564,-66,24)
    label(img,'03    /    Pickup fixture','Both purple rockers pivot under the two carbon stubs on the high-crest end of the brick.','Seat in the narrow nest. Use the tray pockets to register all eight guard guides.').save(HERE/'station.png')


def assembly_movie():
    for i,n in enumerate(STEPS):
        for t in np.linspace(0.,1.,22):
            view=render(parts(0,0,step=i,t=min(1,t*1.5)),[21,0,7],199,-57,17)
            yield label(view,f'{i+1:02d}    /    '+n,'Illustrative assembly order. Check free rotation before applying adhesive.',KEY,'CAD')
    for t in np.linspace(0,1,72):
        a=15-15*math.cos(2*math.pi*t)
        v=render(parts(a,a),[21,0,2],169,-58+60*t,16-15*t)
        yield label(v,'09    /    Check free movement','Lift the two carbon stubs to close. The integral lobes lower when unloaded.',f'Illustration     /     opening angle {a:.1f}°','CAD')


def replay_movie(rows):
    from g6_sim import F,B0,T,PLACES
    docs=json.loads((HERE/'results'/'holdout.json').read_text())
    folder=HERE/'results'/'traces'
    shots=[]
    for name in rows:
        row=next(r for r in docs['rows'] if r['trace']==name)
        with gzip.open(folder/f'{name}.json.gz','rt') as f:
            frames=json.load(f)
        inp=row['inputs']
        origin=np.round(np.array(frames[0][1]['bricks'][-1][:3])*1000,0)
        layout=PLACES[inp['layout']]
        layout_fn=T.edge_layout if layout in T.EDGE_CASES else T.rig_layout
        _,_,base=layout_fn(F.lattice(B0),layout)
        solids,_=D.B.base(F,B0,base[1]-base[0])
        floor=[(trimesh.convex.convex_hull(q),'8197a6',I,np.array([base[0]*B0.U,0,0])) for q in solids]
        for i,(phase,frame) in enumerate(frames):
            items,o=replay(frame,origin)
            items.extend(floor)
            aim=o+[0,0,-22]
            if phase in ['arrival','station rest','retry hover','lift']:
                width=512.
                aim[2]=max(98.,aim[2])
                if phase=='station rest' and i>=5:
                    width=336.
                    aim[2]=67.
            elif phase=='transport' or phase=='brake lift':
                width=408.
            else:
                width=356.
                if phase=='withdraw':
                    aim[2]=min(aim[2],95.)
                    width+=min(130,max(0,(o[2]-130)*.84))
                    if i>len(frames)-18:
                        aim=np.array(frame['bricks'][-1][:3])*1000+[0,0,26]
                        width=200.
            text=f"{inp['layout']}   /   {phase}     •     {name}"
            sub=f"Pickup XY  {inp['pick_x_mm']:+.1f}, {inp['pick_y_mm']:+.1f} mm      Placement XY  {inp['place_x_mm']:+.1f}, {inp['place_y_mm']:+.1f} mm"
            if row['failure']=='engagement' and phase=='lift' and i>len(frames)-20:
                aim=origin+[0,0,36]
                width=284.
            summary={'seat':f"JAM, final height error {row['err_mm'][2]:.1f} mm",
                     'engagement':'MISSED PICKUP, empty climb','':'COMPLETED'}[row['failure']]
            img=label(render(items,aim,width,-66,15),text,sub,
                      'SIMULATED, UNCALIBRATED CONTACT     /     Model time %.2f s     /     %s'%(i*.032,summary),'MUJOCO')
            if (len(shots)<4 and not row['failure'] and phase==['station rest','transport','settle','withdraw'][len(shots)]
                and (phase!='withdraw' or i>len(frames)-20)):
                shots.append(img.copy())
            if i==len(frames)-1 and row['failure']:
                img.save(HERE/'failure.png')
            yield img
        for j in range(12):
            yield img
    if len(shots)==4:
        img=Image.new('RGB',(W*2,H*2),'white')
        for i,g in enumerate(shots):
            img.paste(g,((i%2)*W,(i//2)*H))
        img.save(HERE/'sequence.png')


if __name__=='__main__':
    t=monotonic()
    if len(sys.argv)==1:
        stills()
        video(HERE/'gripper6-assembly.mp4',assembly_movie())
    else:
        video(HERE/'gripper6-simulation.mp4',replay_movie(sys.argv[1:]))
    print('Rendered in',monotonic()-t)
