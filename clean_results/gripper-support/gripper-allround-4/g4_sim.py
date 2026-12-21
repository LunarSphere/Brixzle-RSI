"""Free brick + free guarded carrier. Quasistatic and trajectory checks are separate.
MuJoCo uses Brixzle family convex pieces cut by the same keyways as CAD, in SI.
"""
from functools import cache
import xml.etree.ElementTree as ET
from dataclasses import replace
import time
import json
import sys
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
import mujoco
import g4_cad as C
from brixzle.engine.sim.scene import _mesh, _numbers, build_scene, activate
from brixzle.engine.sim import trials as T
from brixzle.families.interface import SimBodies
import sim as G1

F=C.D.FAMILY
P=C.D.BRICK
S=C.S
ZERO=np.array([C.XC,0,C.Z])
AIR=3.94565
HARDWARE=.3
BRICK=23.82571
DT=.001
LAYOUTS={**G1.PLACES,'foundation':0}

def clip(q,i,a,s):
    d=(q[:,i]-a)*s
    if min(d)>=-1e-7:
        return q
    if max(d)<1e-7:
        return None
    tri=ConvexHull(q).simplices
    verts=list(q[d>=-1e-7])
    for face in tri:
        for j,k in zip(face,np.roll(face,1)):
            if d[j]*d[k]<-1e-12:
                verts.append(q[j]+(q[k]-q[j])*d[j]/(d[j]-d[k]))
    pts=np.unique(np.round(verts,7),axis=0)
    return pts[ConvexHull(pts).vertices]

@cache
def wings():
    pieces=list(F.geometry.collision(P,'A'))
    for x in C.PEAKS:
        out=[]
        for q in pieces:
            if max(abs(q[:,1]))<=C.KEY or q[:,0].min()>=x-2.8 or q[:,0].max()<=x-10:
                out.append(q)
                continue
            s=np.sign(q[:,1].mean())
            a=clip(q,1,s*C.KEY,-s)
            b=clip(q,1,s*C.KEY,s)
            out.extend(v for v in [a,clip(b,0,x-10,-1),clip(b,0,x-2.8,1)] if v is not None)
        pieces=out
    return pieces

def prism(poly,t):
    return np.array([(x,y,k*t/2) for x,y in poly.exterior.coords[:-1] for k in [-1,1]])

@cache
def receiver():
    chunks=S.nest(S.StationParams())[0]
    for name,sign,base,mid,t in C.guides():
        for poly in C.rib_shapes(name):
            pts=prism(poly,t)
            a,b,z=base+sign*pts[:,0],mid+pts[:,2],pts[:,1]
            chunks.append(np.array([a,b,z] if name=='stop' else [b,a,z]).T)
    return chunks

@cache
def air_inertia():
    m=[C.D.to_mesh(s).apply_translation(-ZERO) for s in C.air_parts()]
    for q in m:
        q.density=AIR/sum(p.volume for p in m)
    dr=G1.Drone()
    rows=[(dr.mass_g,np.zeros(3),np.diag(dr.inertia)*1e9),
          (HARDWARE,np.array([0.,0.,-4.]),np.diag([50,50,50]))]
    rows.extend((q.mass,q.center_mass,q.moment_inertia) for q in m)
    total=sum(v for v,_,_ in rows)
    com=sum(v*x for v,x,_ in rows)/total
    J=sum(I+v*(np.eye(3)*np.linalg.norm(x-com)**2-np.outer(x-com,x-com)) for v,x,I in rows)
    return total,com,J

def carrier(asset,world):
    n=_numbers
    d=ET.SubElement(world,'body',name='drone',pos='0 0 1.5')
    ET.SubElement(d,'freejoint',name='drone')
    total,com,J=air_inertia()
    ET.SubElement(d,'inertial',mass=str(total*.001),pos=n(com*.001),
                  fullinertia=n(J[[0,1,2,0,0,1],[0,1,2,1,2,2]]*1e-9))
    for i,(sx,sy) in enumerate([(1,1),(-1,1),(1,-1),(-1,-1)]):
        ET.SubElement(d,'geom',type='cylinder',size='.0344 .0038',pos=n([sx*.0354,sy*.0354,.0117]))
        ET.SubElement(d,'geom',type='capsule',size='.0012',fromto=n([sx*.0354,sy*.0354,-.01414,sx*.0354,sy*.0354,0]))
        for axis in [0,1]:
            def ends(r,z):
                return [sx*r,sy*35.4,z] if axis else [sx*35.4,sy*r,z]
            for a,b in zip(S.STRUT,S.STRUT[1:]):
                ET.SubElement(d,'geom',type='capsule',size='.001',fromto=n(np.array([*ends(*a),*ends(*b)])*.001))
    w,h,*_=C.GRADES[C.FINAL]
    for i,x in enumerate(C.PEAKS):
        for j,p in enumerate(C.yoke_parts(w,h)):
            name=f'fork_{i}_{j}'
            _mesh(asset,name,prism(p,w)[:,[2,0,1]]+[x,0,0]-ZERO)
            ET.SubElement(d,'geom',name=name,type='mesh',mesh=name)
    ET.SubElement(d,'geom',type='box',size='.032 .0014 .0028',pos=n((np.array([21,0,77.8])-ZERO)*.001))

@cache
def bundle():
    b=C.trimesh.load(C.HERE/'brick/keyway-brick-x1.stl')
    b.density=BRICK/b.volume
    return SimBodies(wings(),'exact',BRICK,b.volume,b.center_mass.tolist(),b.moment_inertia.tolist(),b)

def landing(layout):
    case=LAYOUTS[layout]
    return (T.edge_layout if case in T.EDGE_CASES else T.rig_layout)(F.lattice(P),case)

def rig(layout='stack',active=False):
    # Supports can be frozen for speed, or active to detect lift-out and disruption.
    placed,target,base=landing(layout)
    end=F.seat_pose(P,target)[0]
    start=end*np.array([1,0,0])-[0,236,0]
    static=[q+start for q in receiver()]
    if not active:
        for b in placed:
            static += [q+F.seat_pose(P,b)[0] for q in wings()]
    j=len(placed) if active else 0
    m,_,info=build_scene(F,P,{'A':bundle()},[base],1+j,T.Physics(timestep=DT,friction=.35,contact_timeconst=max(.003,2*DT),iterations=35),
                         visual=False,static=static,extra=carrier)
    return m,info,start,end,j,placed

def matrix(q):
    return Rotation.from_quat(np.roll(q,-1)).as_matrix()

def run(rigdata,row,settings=None,frames=None):
    cfg=dict(k=12.,c=1.2,att=.12,damping=.003,land=.065,slide=.035,pre=.018,
             release=.004,down=.055,acc=1.,bias=.012,yaw_gain=1.,soft=False,settle=1.25,first_s=0.,approach_s=2.25,shake=0.,retreat=C.SHIFT,thrust_factor=1.)
    cfg.update(settings or {})
    m,info,start,end,j,placed=rigdata
    d=mujoco.MjData(m)
    # Lateral and longitudinal fork-spacing build bias, applied symmetrically per half.
    if not hasattr(run,'ref'):
        run.ref={}
    delta=row.get('tolerance_mm',0.)*.001
    if m not in run.ref:
        run.ref.clear()
        run.ref[m]=m.geom_pos.copy()
    m.geom_pos[:]=run.ref[m]
    for i in range(m.ngeom):
        if m.geom(i).name.startswith('fork_'):
            m.geom_pos[i,0]+=np.sign(m.geom_pos[i,0])*delta
            m.geom_pos[i,1]+=np.sign(m.geom_pos[i,1])*delta
    m.geom_friction[:,0]=row.get('mu',.35)
    for i,b in enumerate(placed[:j]):
        activate(m,d,info,i,*F.seat_pose(P,b))
    activate(m,d,info,j,start+[0,0,.2],[1,0,0,0])
    b=m.body('drone').id
    q=m.jnt_qposadr[m.joint('drone').id]
    v=m.jnt_dofadr[m.joint('drone').id]
    p=d.qpos[q:q+3]
    rot=d.qpos[q+3:q+7]
    bp=d.qpos[7*j:7*j+3]
    br=d.qpos[7*j+3:7*j+7]
    vel=d.qvel[v:v+3]
    def err(pre):
        return np.array([row.get(pre+'_'+k+'_mm',0.) for k in 'xyz'])
    def angles(pre):
        return Rotation.from_euler('xyz',[row.get(pre+'_'+k+'_deg',0.) for k in ['roll','pitch','yaw']],degrees=True)
    pick=err('pick')
    place=err('place')
    home=start+ZERO
    dest=end+ZERO
    p[:]=(home+[-C.SHIFT,0,88]+pick)*.001
    rot[:]=np.roll(angles('pick').as_quat(),1)
    mujoco.mj_forward(m,d)
    mg=m.body_mass[b]*9.81
    bw=BRICK*.00981
    thrust=G1.Drone().thrust_N*cfg['thrust_factor']
    t=0
    log={}
    def record(label):
        log[label]=dict(carrier_mm=(p*1000-home).round(3).tolist(),brick_mm=(bp*1000-start).round(3).tolist(),
                        hang_mm=float(round(np.linalg.norm((bp-p)*1000+matrix(rot)@ZERO),3)),
                        seat_mm=float(round(np.linalg.norm(bp*1000-end),3)),angle_deg=float(round(np.degrees(2*np.arccos(min(1,abs(br[0])))),3)))
    zero=np.zeros(3)
    def move(label,duration,load=0.,force=None,goal=None,attitude=None):
        nonlocal t
        N=int(duration/DT)
        origin=p.copy()
        delta=(np.array(goal)*.001-origin if goal is not None else zero)
        desired=attitude if attitude is not None else Rotation.identity()
        for i in range(N):
            s=(i+.5)/N
            a=delta*(6-12*s)/duration**2
            vt=delta*(6*s-6*s*s)/duration
            pt=origin+delta*(3*s*s-2*s**3)
            f=(pt-p)*cfg['k']+(vt-vel)*cfg['c']+a*(mg+load*bw)/9.81
            if force is not None:
                for k,g in enumerate(force):
                    if g is not None:
                        f[k]=g-cfg['c']*vel[k]
            if label=='settle' and cfg['shake'] and .9 < i*DT < 1.65:
                f[1]+=cfg['shake']*np.sin(8*np.pi*(i*DT-.9))
            f[2]+=mg+load*bw
            f[2]=np.clip(f[2],0,thrust)
            f[:2]=np.clip(f[:2],-.25*f[2],.25*f[2])
            if np.linalg.norm(f)>thrust:
                f*=thrust/np.linalg.norm(f)
            r=Rotation.from_quat(np.roll(rot,-1))
            e=(desired*r.inv()).as_rotvec()
            tor=cfg['att']*e-cfg['damping']*r.apply(d.qvel[v+3:v+6])
            if label in ('settle','unload','back out','withdraw'):
                tor[2]*=cfg['yaw_gain']
            d.xfrc_applied[b,:3]=f
            d.xfrc_applied[b,3:]=np.clip(tor,[-.006,-.006,-.0015],[.006,.006,.0015])
            mujoco.mj_step(m,d)
            if frames is not None and t%25==0:
                frames.append((label,d.qpos.copy().tolist()))
            t+=1
        record(label)
    if cfg['first_s']:
        move('enter',cfg['first_s'],force=[0,0,-cfg['land']])
    move('approach',cfg['approach_s']-cfg['first_s'],force=[-cfg['bias'],0,-cfg['land']])
    move('slide',.52,force=[cfg['slide'],0,-cfg['pre']])
    move('take-up',.24,force=[0,0,.066])
    move('lift',1.35,1.,goal=home+[0,0,190])
    pickup=log['lift']['hang_mm']<6 and bp[2]*1000>160
    if pickup:
        a=row.get('accel_m_s2',cfg['acc'])
        stop=dest+place+[0,0,190]
        move('carry',np.sqrt(6*.236/a),1.,goal=stop)
        move('brake',.22,1.,goal=stop)
    retained=pickup and log['brake']['hang_mm']<6
    if retained:
        aim=Rotation.from_euler('z',row.get('place_yaw_deg',0),degrees=True)
        move('approach stack',1.5,1.,goal=dest+place+[0,0,48],attitude=angles('place'))
        move('settle',cfg['settle'],1.,force=([0.,0.] if cfg['soft'] else [None,None])+[-cfg['down']],attitude=aim)
        move('unload',.32,0.,goal=p*1000+[0,0,-1000*cfg['release']],attitude=aim)
        move('back out',.36,0.,goal=p*1000+[-cfg['retreat'],0,0],attitude=aim)
        move('withdraw',1.,0.,goal=p*1000+[0,0,132],attitude=aim)
    seat=retained and log['settle']['seat_mm']<=1.5 and log['settle']['angle_deg']<=2
    release=retained and log['withdraw']['hang_mm']>30
    withdraw=release and p[2]*1000>dest[2]+100
    clean=withdraw and log['withdraw']['seat_mm']<=1.5 and log['withdraw']['angle_deg']<=2
    motion=max([np.linalg.norm(d.qpos[7*i:7*i+3]*1e3-F.seat_pose(P,b)[0]) for i,b in enumerate(placed[:j])] or [0.])
    return dict(pickup=bool(pickup),transport=bool(retained),seat=bool(seat),release=bool(release),
                withdraw=bool(withdraw),cycle=bool(seat and clean and motion<2.),motion_mm=float(motion) if j else None,
                log=log)

if __name__=='__main__':
    t=time.monotonic()
    data=rig(sys.argv[1] if len(sys.argv)>1 else 'foundation')
    print('mesh seconds',time.monotonic()-t)
    print(json.dumps(run(data,{},json.loads(sys.argv[2]) if len(sys.argv)>2 else {}),indent=1))
    print('seconds',time.monotonic()-t)
