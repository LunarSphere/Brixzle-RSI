"""Open-mesh and collision checks, G3 comparison. Needs manifold3d 4 and trimesh."""
from pathlib import Path
import sys
import json
import time
import math
import numpy as np
import trimesh as tm
import g4_cad as C
from brixzle.families.twinhook.base import geom
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def at(m,x=0,y=0,z=0):
    return m.copy().apply_translation([x,y,z])

def overlap(a,b):
    if (a.bounds[1]<b.bounds[0]).any() or (b.bounds[1]<a.bounds[0]).any():
        return 0.
    q=a.intersection(b,engine='manifold')
    with np.errstate(invalid='ignore'):
        return round(float(abs(q.volume)),6) if len(q.faces) else 0.

def tube(x,r,a,b):
    return tm.creation.cylinder(radius=r,height=b-a,sections=96,segment=[[x,a,18.3],[x,b,18.3]])

def horn(x,r):
    m=tm.creation.revolve([[.8,-10],[2.2,-10],[r+1.4,-16],[r,-16],[.8,-10]],
                                sections=96).apply_transform(tm.transformations.rotation_matrix(-np.pi/2,[1,0,0])).apply_translation([x,0,18.3])
    if m.volume < 0:
        m.invert()
    return m

def section(ax,m,x,color,alpha=1.,plane=0):
    normal=np.eye(3)[plane]
    from shapely.ops import polygonize
    segments=tm.intersections.mesh_plane(m,normal,normal*x)
    for obj in polygonize(segments[:,:,[1,2] if plane==0 else [0,2]].round(5)):
        xy=np.array(obj.exterior.coords)
        ax.fill(*xy.T,facecolor=color,alpha=alpha,linewidth=.5,edgecolor=color)

def plot(stock,brick,fork):
    plt.rcParams.update({'font.size':9,'axes.spines.top':False,'axes.spines.right':False})
    fig,axs=plt.subplots(2,2,figsize=(12.6,7.7))
    a,b,c,d=axs.flat
    for j,(x,r) in enumerate([(-25.8,3.8),(-25.8,6.)]):
        ax=[a,b][j]
        for body,colour in [(stock,'#215775'),(at(stock,z=-11),'#d58d30'),(horn(x,r),'#677a44'),(tube(x,.6,-36,11.5),'#cb4236')]:
            section(ax,body,x,colour,.8)
        ax.set(xlim=(-29,19),ylim=(4,35),title=f'G3    |    {2*r:g} mm as-drawn mouth, before trim',xlabel='Y  /  mm')
    for ax,dx,dz,title in ((c,0,0,'Carry at a crest'),(d,-6.4,-4,'Release at the keyway')):
        for body,colour in [(brick,'#215775'),(at(stock,z=-11),'#d58d30'),(at(fork,dx,0,dz),'#cb4236')]:
            section(ax,body,-26.5,colour,.97,1)
        ax.set(xlim=(-23,3),ylim=(43,65),title='G4    |    '+title,xlabel='X  /  mm')
    for ax in axs.flat:
        ax.set_aspect('equal')
        ax.set_ylabel('Z  /  mm')
        ax.grid(alpha=.16)
    fig.suptitle('Fork access   /   carried brick in blue, lower course in amber, fork in red',fontweight='bold',fontsize=14)
    fig.tight_layout()
    fig.savefig(C.HERE/'results/sections.png',dpi=155)
    plt.close(fig)

def main():
    start=time.monotonic()
    stock=tm.load(C.HERE.parent/'22-allround/fable_allround-A.stl')
    b=tm.load(C.HERE/'brick/keyway-brick-x1.stl')
    air=[C.D.to_mesh(q) for q in C.air_parts()]
    fork=tm.util.concatenate(air[-2:])
    m=tm.util.concatenate(air)
    g3={key:tm.load(C.HERE.parent/f'gripper-allround-3/stls/g3_brick_{key}.stl') for key in ('plain','funnel')}
    lower=at(stock,z=-11)
    plot(stock,b,fork)
    past={}
    for label,body in g3.items():
        past[label]=[overlap(body,at(body,x=x,z=-11)) for x in (0,58,-58)]
    for x in (-25.8,32.2):
        past[str(x)]={}
        for name,obj in [('wire',tube(x,.6,-36,11.5)),('untrimmed tube',tube(x,2.02,-10,10).difference(tube(x,.8,-11,11))),
                         ('untrimmed 7.6',horn(x,3.8)),('untrimmed 12',horn(x,6.0))]:
            if not obj.is_volume:
                obj.invert()
            past[str(x)][name]=[overlap(obj,at(lower,x=dx)) for dx in (0,58,-58)]
        past[str(x)]['12 self']=overlap(horn(x,6.),at(horn(x,6.),z=-11))
    cover={}
    for u,n in ((b,'G4'),(stock,'stock')):
        for v,k in ((b,'G4'),(stock,'stock')):
            cover[n+' on '+k]=[overlap(u,at(v,x=x,z=-11)) for x in (0,58,-58)]
    near={'target':b,'lower':lower,'staggered left':at(lower,x=-58),'staggered right':at(lower,x=58),
          'rear':at(stock,x=-116),'row right':at(stock,y=-56),'row left':at(stock,y=56)}
    sweep=[]
    for dx,dz in [(0,0),(0,-2)]+[(x,-4) for x in np.arange(0,-6.5,-.8)]+[(-6.4,z) for z in [-2,0,2,4,8,16,24]]:
        move=at(m,dx,0,dz)
        sweep.append(dict(x=float(dx),z=float(dz),**{k:overlap(move,q) for k,q in near.items()}))
    # Nominal slanted insertion along the family's configured approach axis.
    ax=geom(C.D.BRICK)['a']
    axis=[]
    for step in (5.,4.,3.,2.,1.,0.):
        shift=[-step*ax[0],0,-step*ax[1]]
        axis.append(dict(shift=shift,lower=overlap(at(m,*shift),lower),target_lower=overlap(at(b,*shift),lower),
                         rear=overlap(at(m,*shift),near['rear'])))
    station=C.station_parts()
    meshes=[C.D.to_mesh(s) for s in station]
    nested=[overlap(at(b,z=z),meshes[1]) for z in [0,.1,5]]
    guard=tm.load(C.D.REF/'cf21B_guards.stl')
    out=dict(units='mm and mm^3',offsets=[0,58,-58],g3=past,stock_stacks=cover,sweep=sweep,approach=axis,
             airborne_intersections=[overlap(a,t) for i,a in enumerate(air) for t in air[:i]],
             max_station_self=max(overlap(a,t) for i,a in enumerate(meshes) for t in meshes[:i]),
             station_sweep=[sum(overlap(at(m,x,0,z),t) for t in meshes) for x,z in ((-6.4,20),(-6.4,-4),(0,-4),(0,0),(0,20))],
             nest_at_0_01_5=nested,guard_to_brick_min_z_mm=C.Z-4+guard.bounds[0,2]-b.bounds[1,2],
             brick=dict(bounds=b.bounds.tolist(),com=b.center_mass.tolist(),volume=b.volume),
             stock=dict(bounds=stock.bounds.tolist(),com=stock.center_mass.tolist(),volume=stock.volume),
             seconds=time.monotonic()-start)
    (C.HERE/'results/geometry.json').write_text(json.dumps(out,allow_nan=False,indent=2))

if __name__=='__main__':
    main()
