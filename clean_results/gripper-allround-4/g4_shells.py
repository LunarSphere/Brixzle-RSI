"""Locate Bambu 'Floating vertical shell' features relative to supporting toolpaths."""
import sys
from pathlib import Path
import json
from collections import Counter
from shapely import LineString, STRtree
from g4_layers import read, ROOT, LineCollection, plt, np

def main(base):
    results=[]
    fig,axs=plt.subplots(2,1,figsize=(12,7))
    for n in range(1,7):
        f=base/f'plate_{n}.gcode'
        count=Counter()
        z=0.
        layer=0
        for ln in f.open():
            if ln.startswith('; CHANGE_LAYER'):
                layer+=1
            if ln.startswith('; Z_HEIGHT'):
                z=float(ln.split(':')[1])
            if ln.startswith('; FEATURE: Floating'):
                count[(layer,z)]+=1
        row=dict(plate=n,tags=sum(count.values()),tagged_layers=len(count))
        for (k,z),qty in list(count.items())[:1]:
            paths=read(f,[k-1,k])
            prev=[v for _,v in paths[k-1]]
            flagged=[v for ft,v in paths[k] if ft.startswith('Floating')]
            tree=STRtree([LineString(v) for v in prev])
            distance=tree.query_nearest([LineString(v) for v in flagged],return_distance=True)[1]
            points=np.vstack(flagged)
            row.update(first_z=z,first_layer=k,xy_bbox=[points.min(axis=0).tolist(),points.max(axis=0).tolist()],
                       centerline_min_mm=float(distance.min()),centerline_max_nearest_segment_mm=float(distance.max()))
            if n<=2:
                ax=axs[n-1]
                ax.add_collection(LineCollection(prev,colors='#2d7592',linewidths=1.1))
                ax.add_collection(LineCollection(flagged,colors='#dd5a32',linewidths=1.5))
                lo=points.min(axis=0)-2
                hi=points.max(axis=0)+2
                ax.set(xlim=(lo[0],hi[0]),ylim=(lo[1],hi[1]),title=f'Plate {n}    /    layer {k}, {z} mm    /    '+['spine interior','brick center'][n-1])
                ax.set_aspect('equal')
        results.append(row)
    fig.suptitle('Orange    /    floating vertical shell path               Blue    /    immediately preceding layer',fontweight='bold')
    fig.tight_layout()
    fig.savefig(ROOT/'print/slice/shells.png',dpi=125)
    (ROOT/'print/slice/shells.json').write_text(json.dumps(results,indent=2))
if __name__=='__main__':
    main(Path(sys.argv[1]))
