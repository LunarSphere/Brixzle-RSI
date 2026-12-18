"""Recover the longitudinal pitches from Studio's extruded centerlines."""
from collections import defaultdict
from pathlib import Path
import json
import sys

import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.collections import LineCollection
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'gripper-comparison-4-5-6'))
from benchmark.project import paths


def inspect(folder):
    data=defaultdict(lambda:defaultdict(list))
    centers={124:52,126:102,128:152,130:202}
    with (folder/'plate_5.gcode').open() as f:
        for i,z,ft,e,a,b in paths(f):
            if i in centers and min(a[0],b[0]) < centers[i]-9:
                data[i][z].append(np.array([a,b])-[centers[i]-16.65, 148.35])
    stats={}
    for i,levels in data.items():
        highest=[]
        for z,lines in levels.items():
            pts=np.array(lines).reshape(-1,2)
            # Only the inboard 3 mm of lip. The wall starts at 5.3 mm.
            highest.append([z,float(pts[pts[:,0]<3,1].max())])
        fit=np.polyfit(*np.array(highest).T,1)
        stats[i]=dict(layers=len(levels),slope=float(fit[0]),points=highest)
        print(i,len(levels),round(fit[0],4))
    assert set(stats)==set(centers)
    (folder/'lips.json').write_text(json.dumps(stats,allow_nan=False,indent=1))
    navy='#183553'
    fig,axes=plt.subplots(2,3,figsize=(10.4,6.1),layout='constrained')
    for row,oid in enumerate([124,128]):
        for j,z in enumerate([.2,6.92,13.96]):
            ax=axes[row,j]
            ax.add_collection(LineCollection(data[oid][z],linewidth=.85,color=('#087e7d','#3960ae')[row]))
            ax.set(xlim=(-.6,8.4),ylim=(-7,3.5),aspect='equal',xticks=[],yticks=[])
            ax.axvline(5.3,c='#acb9c7',lw=.7,ls='--')
            ax.axhline(0,c='#acb9c7',lw=.7,ls='--')
            if j==0:
                ax.set_ylabel(('+Y pair  •  124 / 126','−Y pair  •  128 / 130')[row],color=navy,weight='bold')
            if row==0:
                ax.set_title(f'Build Z   {z:.2f} mm',color=navy)
            for spine in ax.spines.values():
                spine.set_color('#d8e3eb')
    fig.suptitle('Plate 5    /    G4 saddle ledges in Bambu Studio toolpaths',color=navy,size=16,weight='bold')
    fig.supxlabel('One of each pair shown. Dashed lines mark wall face and nominal mid-height. Install both slopes downhill toward +X.',size=9,color=navy)
    fig.savefig(folder/'lips.png',dpi=155)


if __name__=='__main__':
    inspect(Path(sys.argv[1]))
