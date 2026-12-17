"""Audit extrusion by object, render actual toolpaths and reconcile the physical payload."""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path
import re
import shutil
import math

from PIL import Image, ImageDraw, ImageFont

HERE=Path(__file__).resolve().parent
PROJECT=HERE/'print'/'gripper5.3mf'
CAD=json.loads(PROJECT.with_suffix('.json').read_text())


def paths(path):
    holder=None
    current={}
    segments=defaultdict(list)
    lengths=Counter()
    for line in path.read_text().splitlines():
        if line.startswith('; Z_HEIGHT:'):
            z=round(float(line.split()[-1]),3)
        if line.startswith('; start printing object, unique label id:'):
            holder=int(line.split()[-1])
        if line.startswith('; stop printing object'):
            holder=None
        if not line.startswith(('G1 ','G2 ','G3 ')):
            continue
        vals={k:float(v) for k,v in re.findall(r'([XYEIJ])(-?[\d.]+)',line)}
        if holder and ('X' in vals or 'Y' in vals) and vals.get('E',0)>0:
            x,y=current['X'],current['Y']
            x1,y1=vals.get("X",x),vals.get("Y",y)
            if line.startswith(("G2 ","G3 ")) and "I" in vals and "J" in vals:
                cx,cy=x+vals["I"],y+vals["J"]
                radius=math.hypot(x-cx,y-cy)
                theta=math.atan2(y-cy,x-cx)
                sign=1 if line.startswith("G3 ") else -1
                turn=sign*((sign*(math.atan2(y1-cy,x1-cx)-theta))%(math.pi*2))
                for i in range(1,25):
                    u=theta+turn*i/24
                    xx,yy=cx+radius*math.cos(u),cy+radius*math.sin(u)
                    segments[holder,z].append((x,y,xx,yy))
                    x,y=xx,yy
            else:
                segments[holder,z].append((x,y,x1,y1))
            lengths[holder]+=vals['E']
        current.update(vals)
    return lengths,segments


def inspect(archive,run):
    result=json.loads((run/'result.json').read_text())
    assert result['return_code']==0 and len(result['sliced_plates'])==5
    out=[]
    directory=archive/'slice'
    directory.mkdir(exist_ok=True)
    shutil.copyfile(run/'result.json',directory/'result.json')
    shutil.copyfile(run/'log.txt',directory/'cli.log')
    start=102
    total=Counter()
    for i,(label,plate) in enumerate(CAD['plates'],1):
        row=result['sliced_plates'][i-1]
        g=run/f'plate_{i}.gcode'
        lengths,paths_by=paths(g)
        mass=row['filaments'][0]['total_used_g']
        parts=[]
        for n,(name,x,y,angle) in enumerate(plate):
            k=start+n*2
            grams=mass if len(plate)==1 else mass*lengths[k]/sum(lengths.values())
            assert grams>0
            total[name]+=grams
            parts.append(dict(name=name,g=grams,id=k,layers=g.read_text().count("; Z_HEIGHT:") if len(plate)==1 else len([1 for key,z in paths_by if key==k])))
        assert abs(sum(x['g'] for x in parts)-mass)<1e-4
        if i==1:
            plot(paths_by,directory/'paths.png')
        start+=len(plate)*2
        out.append(dict(plate=label,parts=parts,filament_g=mass,seconds=row["total_predication"],
                        support_s=row['feature_type_times'].get("Support",0),sha256=hashlib.sha256(g.read_bytes()).hexdigest()))
    summary=dict(slicer="Bambu Studio 02.09.02.65",project_sha256=hashlib.sha256(PROJECT.read_bytes()).hexdigest(),
                 plates=out,total_g=sum(q['filament_g'] for q in out),total_s=sum(q['seconds'] for q in out),
                 groups_g=total,method="Plate prediction allocated by relative positive XY extrusion length by label. Excludes priming, startup and retractions.")
    (archive/'slice-summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
    scales={name:total[name]/(item['solid_g']*item['count']) for name,item in CAD['parts'].items() if name in CAD['cad']['parts']}
    rod_linear_g_mm=.214*28.349523125/(48*25.4)
    rods={name:length*rod_linear_g_mm for name,length in CAD['rod_mm']}
    air=out[0]['filament_g']+sum(rods.values())+.28
    payload=air+CAD['cad']['brick']
    b=dict(printed_g=out[0]['filament_g'],cad_scales=scales,rods_g=rods,adhesive_g=.08,nylon_g=.2,
           installed_g=air,payload_g=payload,margin_g=40-payload,with_deck_g=payload+2.7,margin_deck_g=40-payload-2.7,
           station_print_g=sum(q['filament_g'] for q in out[2:]),station_rod_g=53*rod_linear_g_mm,station_nuts_est_g=.73*4)
    (archive.parent/'results'/'mass-budget.json').write_text(json.dumps(b,indent=2)+'\n')
    print(b)


def plot(paths,dst):
    img=Image.new('RGB',(1440,880),'#f4f5ee')
    draw=ImageDraw.Draw(img)
    font=ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial.ttf',24)
    for i,(k,z,name) in enumerate([(102,.4,'Jaw, pivot and stub'),(110,.4,'Angled slots and curved stops'),(116,.4,'Mount and screw bores'),
                                   (118,.2,'Leaf and paddle, layer 1'),(118,.4,'Leaf, layer 2'),(118,.6,'Leaf, layer 3')]):
        xx,yy=i%3*480,i//3*440
        data=paths[k,z]
        assert len(data)>15
        x0=min(d[0] for d in data)
        x1=max(d[0] for d in data)
        y0=min(d[1] for d in data)
        y1=max(d[1] for d in data)
        f=min(412/(x1-x0),355/(y1-y0))
        for a,b,c,d in data:
            point=lambda x,y:(xx+240+(x-(x0+x1)/2)*f,yy+240-(y-(y0+y1)/2)*f)
            draw.line((point(a,b),point(c,d)),width=max(1,round(f*.28)),fill='#046d6b' if i<3 else '#aa5128')
        draw.text((xx+20,yy+12),f'{name}    Z {z}',font=font,fill='#152c42')
    img.save(dst)


if __name__=='__main__':
    a=argparse.ArgumentParser()
    a.add_argument('run',type=Path)
    inspect(HERE/'print',a.parse_args().run)
