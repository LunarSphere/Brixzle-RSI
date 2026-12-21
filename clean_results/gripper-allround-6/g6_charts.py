"""Interpret the held-out scenes and inspect the deepest early unloading frame using final CAD."""
import gzip
import json
from pathlib import Path
import sys
import math
import os
import numpy as np
from scipy.spatial.transform import Rotation
from g6_review import HERE,meshes,D
from g6_media import rotation
from g6_sim import PLACES,F,B0,T

RESULTS=HERE/'results'


def summary():
    rows=json.loads((RESULTS/'holdout.json').read_text())['rows']
    return dict(attempts=len(rows),no_lift=sum(not r['pickup'] for r in rows),
                jammed_after_release=sum(r['release'] and not r['seat'] for r in rows),
                first_lifts=sum(r.get('first_pickup',False) for r in rows),
                no_retry_cycles=sum(r['tries']==1 and r['cycle'] for r in rows),
                positive_one_end=sum(r['max_one_end_deg']>0 for r in rows),
                max_station_reset_deg=max(abs(a) for r in rows for a in r['station_reset_deg']),
                gt35=sum(r['max_early_sink_mm']>3.5 for r in rows),gt5=sum(r['max_early_sink_mm']>5 for r in rows),
                worst={key:max((r[key],r['trace']) for r in rows if key in r)
                       for key in ['max_transport_error_mm','max_one_end_deg','max_early_sink_mm','peak_N','structure_shift_mm']},
                radius_mm={k:max((math.hypot(r['inputs'][k+'x_mm'],r['inputs'][k+'y_mm']),r['trace'])
                                 for r in rows if r['cycle']) for k in ['pick_','place_']})


def extremes():
    """A static CAD overlap is a contact risk, never a force or a validated clearance."""
    sys.path.insert(0,str(HERE.parents[1]/'runs'/'gripper-review-249'/'deps'))
    import manifold3d as mf
    def make(m):
        return mf.Manifold(mf.Mesh(m.vertices.astype('float32'),m.faces.astype('uint32')))
    p=D.Params()
    arms=[(k,n,make(m)) for k,items in meshes(p).items() for n,m in items if n.startswith('arm')]
    brick=make(D.brick_body().mesh)
    rows=json.loads((RESULTS/'holdout.json').read_text())['rows']
    out=[]
    for row in rows:
        if not row['pickup'] or row['inputs']['layout']=='foundation':
            continue
        with gzip.open(RESULTS/'traces'/f"{row['trace']}.json.gz") as f:
            data=json.load(f)
        early=[(i,q) for i,(phase,q) in enumerate(data) if phase in ('unload','withdraw') and min(q['arms'])<math.radians(12)]
        if not early:
            continue
        i,frame=min(early,key=lambda pair:pair[1]['drone'][2])
        d=frame['drone']
        R=rotation(d)
        pos=np.array(d[:3])*1000+R@[-D.offset_x(p),0,p.pin_z]
        placed=[]
        for v in frame['bricks'][:-1]:
            shift=np.array(v[:3])*1000
            if np.linalg.norm(shift[:2]-pos[:2])<130 and pos[2]-shift[2]<97:
                placed.append(brick.transform(np.column_stack([rotation(v),shift])))
        intersections=[]
        for key,n,shape in arms:
            a=frame['arms'][0] if key=='P' else -frame['arms'][1]
            moving=shape.transform(np.column_stack([R@Rotation.from_euler('x',a).as_matrix(),pos]))
            intersections.append(sum(max(0,(moving^b).volume()) for b in placed))
        out.append(dict(trace=row['trace'],frame=i,angles_deg=np.degrees(frame['arms']).tolist(),
                        prior_brick_mm3=sum(intersections),per_arm_mm3=intersections))
    return out


def charts():
    from matplotlib import pyplot as plt
    from matplotlib.lines import Line2D
    rows=json.loads((RESULTS/'holdout.json').read_text())['rows']
    colours=['#128583','#d35b39','#9454a2']
    fig,axes=plt.subplots(1,3,figsize=(14,5),layout='constrained')
    for ax,k,title in zip(axes[:2],['pick_','place_'],['Pickup station','Destination']):
        for r in rows:
            if k=='place_' and not r['pickup']:
                continue
            d=r['inputs']
            fail=not r['pickup'] if k=='pick_' else not r['seat']
            i=1 if fail else 2 if k=='pick_' and r['tries']>1 else 0
            ax.scatter(d[k+'x_mm'],d[k+'y_mm'],color=colours[i],marker=['o','X','D'][i],s=40 if not i else 100,edgecolor='white',linewidth=.5,zorder=3)
        ax.add_patch(plt.Circle((0,0),16,fill=False,color='#7b929b',ls='--'))
        ax.set(xlim=(-18,18),ylim=(-18,18),aspect='equal',xlabel='X (mm)',ylabel='Y (mm)')
        ax.set_title(title,loc='left',fontweight='bold')
        ax.grid(alpha=.16)
    ax=axes[-1]
    for r in rows:
        if r['pickup']:
            i=int(not r['seat'])
            ax.scatter(r['inputs']['place_pitch_deg'],r['pre_unload_mm'][2],color=colours[i],s=(100 if i else 40),marker=['o','X'][i],edgecolor='white',linewidth=.5)
    ax.set_title('Height before unloading',loc='left',fontweight='bold')
    ax.set(xlabel='Approach pitch (degrees)',ylabel='Seat error in Z (mm)',box_aspect=1)
    ax.grid(alpha=.16)
    fig.suptitle('G6   /   Simulated, uncalibrated contact    •    50 cycles    •    seed 249617',fontsize=16,x=.015,ha='left')
    fig.legend(handles=[Line2D([],[],marker=m,color=c,linestyle='',label=lab) for m,c,lab in zip(['o','X','D'],colours,['Stage passed','Miss or jam','Pickup on retry'])],ncols=3,frameon=False,loc='upper right')
    fig.savefig(RESULTS/'capture.png',dpi=140)
    plt.close(fig)
    fig,axes=plt.subplots(1,3,figsize=(14,4.5),layout='constrained')
    section=D.wing_section()
    p=D.Params()
    for ax,(a,z),title in zip(axes,[(0,0),(9,3.5),(0,6)],['Suspended','Unloading','Blocked at excessive stroke']):
        for off,col in [(0,'#4778ae'),(-11,'#afc3d6')]:
            x,y=section.exterior.xy
            # The ±1.8 mm offset is the outside edge of the hook in X.
            ax.fill(x,np.array(y)+off-D.seat_drop(p),color=col)
        poly=D.arm_polygon(p,a)
        x,y=poly.exterior.xy
        ax.fill(x,np.array(y)-z,color='#dc6330',alpha=.8)
        ax.set(xlim=(18,37),ylim=(44,66),aspect='equal',xlabel='Y (mm)',ylabel='Z (mm)')
        ax.set_title(f'{title}   /   {z:g} mm',loc='left',fontweight='bold',fontsize=12)
        ax.grid(alpha=.13)
    fig.suptitle('Wing section at the outer edge of one toe    /    orange hook, blue target, pale lower course',fontsize=15)
    fig.savefig(RESULTS/'section.png',dpi=140)
    plt.close(fig)


if __name__=='__main__':
    charts()
    d=summary()
    d['deepest_sampled_frames']=extremes()
    (RESULTS/'diagnostics.json').write_text(json.dumps(d,indent=2,allow_nan=False))
    print(d['worst'])
