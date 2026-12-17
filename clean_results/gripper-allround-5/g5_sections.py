"""Actual wing cuts and contact failures for G5."""
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from shapely import affinity
from shapely.geometry import LineString
from shapely.ops import polygonize,unary_union
import trimesh

import g5_design as D
from g5_design import HERE,G

P=D.Params()
BG='#f6f5ef'
INK='#193442'
JADE='#187f81'
FIRE='#d95028'


def paint(ax,q,col):
    ax.fill(*q.exterior.xy,c=col)
    for inner in q.interiors:
        ax.fill(*inner.xy,c=BG)


def profile():
    mesh=trimesh.load_mesh(HERE.parent/'22-allround/fable_allround-A.stl')
    cut=trimesh.intersections.mesh_plane(mesh,[1,0,0],[-9.79,0,0])
    lines=[LineString(np.round(s[:,1:],4)) for s in cut if np.linalg.norm(s[0]-s[1])>1e-4]
    wing=max(polygonize(unary_union(lines)),key=lambda q:q.area)
    fig,axes=plt.subplots(2,2,figsize=(13,8.4),facecolor=BG)
    for ax,(angle,z,title) in zip(axes.flat,[(0,0,'01    Carry   ·   two courses'),(10,-4,'02    Sink 4 mm   ·   opening'),
                                              (30,-4,'03    Open   ·   withdraw'),(0,-6,'04    Excess sink   ·   lower wing strike')]):
        ax.set_facecolor(BG)
        q=affinity.translate(affinity.rotate(D.arm_profile(P),angle,origin=(0,0)),0,P.zp+z)
        low=affinity.translate(wing,0,-11)
        paint(ax,low,'#96b1bc')
        paint(ax,wing,JADE)
        paint(ax,q,FIRE)
        hit=q.intersection(low)
        if hit.area>0:
            for poly in getattr(hit,'geoms',[hit]):
                if poly.area>0:
                    paint(ax,poly,'#411339')
        ax.set_title(title,loc='left',color=INK,fontsize=14,fontweight='bold')
        ax.set_xlim(16,42)
        ax.set_ylim(39,78)
        ax.set_aspect('equal')
        ax.set_xlabel('Y (mm)')
        ax.set_ylabel('Z (mm)')
        ax.spines[['right','top']].set_visible(False)
    fig.suptitle('G5    /    Wing and hook section  ·  X = −9.79 mm',fontsize=18,color=INK,fontweight='bold')
    fig.tight_layout()
    fig.savefig(HERE/'results'/'wing-sections.png',dpi=130,facecolor=BG)
    plt.close(fig)


def failures():
    path=HERE/'results'
    rows=json.loads((path/'station.json').read_text())['rows'][:100]
    data=json.loads((path/'validation.json').read_text())['trials']
    fig,axes=plt.subplots(1,3,figsize=(15,5.6),facecolor=BG)
    for ax in axes:
        ax.set_facecolor(BG)
        ax.spines[['right','top']].set_visible(False)
    for ax,arr,title in [(axes[0],rows,'Dock  /  100 pickups'),(axes[1],data,'Dock  /  20 complete-cycle starts')]:
        ax.set_title(title,loc='left',color=INK,fontweight='bold')
        ax.add_patch(plt.Circle((0,0),16,fill=False,color='#9ca6ab'))
        for row in arr:
            r=row.get('row',row.get('input'))
            ok=row.get('result',row.get('pickup'))['ok']
            col=JADE if ok else FIRE
            if ok and row.get('complete') is False:
                col='#d6a025'
            ax.scatter(r['pick_x_mm'],r['pick_y_mm'],s=43,c=col,marker='o' if ok else 'X')
        ax.set_xlim(-18,18)
        ax.set_ylim(-18,18)
        ax.set_aspect('equal')
        ax.set_xlabel('Pickup X (mm)')
        ax.set_ylabel('Pickup Y (mm)')
    ax=axes[2]
    for row in rows:
        r=row['result']
        if 'arms_landed_deg' in r:
            ax.scatter(*r['arms_landed_deg'],c=JADE if r['ok'] else FIRE,marker='o' if r['ok'] else 'X',s=43)
    ax.set_title('At rest  /  jaw angles',loc='left',color=INK,fontweight='bold')
    ax.set_xlabel('P (degrees)')
    ax.set_ylabel('M (degrees)')
    ax.set_box_aspect(1)
    fig.suptitle('G5    /    Simulated, uncalibrated contact     ·     green pickup     ·     orange miss     ·     gold transit limit',color=INK,fontsize=15,fontweight='bold')
    fig.tight_layout()
    fig.savefig(path/'failures.png',dpi=120,facecolor=BG)


def blade_section():
    from shapely.geometry import Point,box
    import math
    fig,axes=plt.subplots(2,2,figsize=(14,8.5),facecolor=BG,gridspec_kw={'width_ratios':[1,1.7]})
    for row,(angle,text) in enumerate([(0,'Load locked'),(30,'Open')]):
        ax,side=axes[row]
        for a in [ax,side]:
            a.set_facecolor(BG)
            a.spines[['right','top']].set_visible(False)
        paint(ax,D.hub(P),JADE)
        c=G._r(P.tie_y,P.tie_z,angle)
        paint(ax,Point(c).buffer(1),INK)
        for k in (1,-1):
            blade=box(P.root_r-1.2,D.neutral(P)-P.leaf_t,P.root_r+1.2,D.neutral(P))
            paint(ax,affinity.scale(affinity.rotate(blade,D.mid_angle(P),origin=(0,0)),k,1,origin=(0,0)),'#f3aa28')
        ax.set_xlim(-13,13)
        ax.set_ylim(-5,16)
        ax.set_aspect('equal')
        ax.set_title(f'{text}   ·   {angle}°',loc='left',color=INK,fontweight='bold')
        ax.set_xlabel('Across hub (mm)')
        ax.set_ylabel('Above pin (mm)')
        ax.annotate('Tie',c,xytext=(8,-2),arrowprops={'arrowstyle':'->','color':INK})
        x=np.linspace(0,39,180)
        d=D.flex(P,angle)
        y=D.neutral(P)-d['delta_mm']*(x/39)**2*(3-x/39)/2
        side.axhline(D.neutral(P),ls='--',lw=1,color='#869197')
        side.fill_between(x,y,y-.6,color='#efad20')
        side.fill_between([39,40.5],[y[-1]]*2,[y[-1]-.6]*2,color=FIRE)
        side.fill_between([0,41],[y[-1]+2]*2,[y[-1]]*2,color=INK,alpha=.68)
        side.fill_between([-1.6,0],-6,6,color=JADE)
        side.text(.8,4.8,'Spring hub',color=INK,fontsize=10)
        side.text(17,y[-1]+.8,'Carbon tie',color='white',fontsize=10)
        side.annotate('Paddle contact',(39.5,y[-1]-.3),xytext=(24,-5.55),arrowprops={'arrowstyle':'->','color':INK})
        side.set_xlim(-2,42)
        side.set_ylim(-6.3,6)
        side.set_xlabel('Blade span from inner hub face (mm)')
        side.set_ylabel('Tie travel direction (mm)')
        side.set_title(f"{d['delta_mm']:.2f} mm tip bend   /   {1000*d['force_N']:.1f} mN return",loc='left',color=INK,fontweight='bold')
    fig.suptitle('G5    /    Spring sockets and projected blade bend   ·   gold blade passes beside the tie',color=INK,fontweight='bold',fontsize=16)
    fig.tight_layout()
    fig.savefig(HERE/'mechanism.png',dpi=120,facecolor=BG)
    plt.close(fig)


if __name__=='__main__':
    blade_section()
    profile()
    failures()
