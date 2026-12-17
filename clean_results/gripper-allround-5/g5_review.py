"""Static necessary-condition checks. Do not equate screen passes with cycles."""
import math
import sys
from pathlib import Path
import numpy as np

import g5_design as D
from g5_design import HERE
sys.path.insert(0, str(HERE.parent/'gripper-comparison-4-5-6'/'benchmark'))
from cases import cases, RADII

P=D.Params()


def poses():
    for phase,angle,down in [('carry',0,0),('release',30,-4),('withdrawn',30,35)]:
        yield phase,[m for _,_,m in D.placed(P,angle,down)]


def trial(row, stiff=1., fault=0., hinge=.005):
    """Gravitational/elastic torque balances + station and wing mouth extent.

    Assumes well fitted holes and full translation down the funnel, no bounce. Bias
    changes approach height. Arrival tilt sets the envelope at first contact.
    """
    mu, tol, accel = row['mu'], row['tolerance_mm'], row['accel_m_s2']
    degree=math.pi/180
    yaw=abs(row['pick_yaw_deg'])*degree
    pitch=abs(row['pick_pitch_deg'])*degree
    roll=abs(row['pick_roll_deg'])*degree
    outcrop = 35.4*(math.sin(yaw)+math.cos(yaw)-1)+15.5*max(pitch,roll)
    mouth = max(abs(row['pick_x_mm']),abs(row['pick_y_mm']))+outcrop+abs(tol)
    entry = mouth < 32.6 and row['pick_z_mm'] > -35 and mu < math.tan(math.radians(65))
    # No perfect-pose assumption. Tie-to-slot play affects preload, not thickness.
    kc=D.flex(P,0)['k_N_mm']*stiff
    closed=kc*(D.flex(P,0)['delta_mm']+tol)*8.435
    opened=kc*(P.preload+tol)*8.435
    # At maximum lever tilt 15 deg use the uphill friction bound Fz*(1-mu*tan(15)).
    # 2.4 gf is a low station acceptance force. 0.08 N mm closing jaw gravity.
    station=.0024*9.81*P.push_y*(1-mu*math.tan(15*degree))
    latch=closed*1.05+hinge < station+.08
    pickup=entry and latch
    # Worst disturbance normal to wing, one jaw on light side. Estimate change
    # in support share by moment balance about CoM, height 33 mm, spacing 56 mm.
    side=accel/9.81
    light=.024654*9.81*(.5-33*side/56-max(pitch,roll)*33/56-fault)
    lock=light*(28-(P.zp-61.25+P.arm_t+.2)-abs(tol))+.08-closed
    transport=lock>0 and side < mu and .071*(9.81**2+accel**2)**.5<1.177
    # Necessary geometric entrance only. This cannot predict hook meshing,
    # false valleys, asymmetric seating or disturbance. Seat=inside entrance.
    pyaw=abs(row['place_yaw_deg'])*degree
    mouth_x=abs(row['place_x_mm'])+28*pyaw+34*abs(row['place_pitch_deg'])*degree+abs(tol)
    mouth_y=abs(row['place_y_mm'])+58*pyaw+34*abs(row['place_roll_deg'])*degree+abs(tol)
    seat=mouth_x < 25 and mouth_y<28 and row['place_z_mm'] > -35
    release=closed*.95>hinge+.085
    withdraw=opened*.95>hinge+.085
    stages=dict(pickup=pickup,transport=transport,seat=seat,release=release,withdraw=withdraw)
    return dict(**stages,cycle=all(stages.values()),failure=next((k for k,v in stages.items() if not v),''),
                mouth_mm=round(mouth,3),lock_Nmm=round(lock,4))


if __name__=='__main__':
    import json
    import argparse
    a=argparse.ArgumentParser()
    a.add_argument('out',type=Path)
    out=a.parse_args().out
    out.mkdir(exist_ok=False)
    rows=list(cases())
    matched=[dict(row=r,checks=trial(r)) for r in rows]
    sensitivity={}
    for name,kwargs in [('nominal',{}),('half',{'stiff':.5}),('double',{'stiff':2.}),
                        ('creep20',{'stiff':.8}),('unequal',{'fault':.25}),
                        ('sticky',{'hinge':.05}),('thin',{'stiff':(.55/.6)**3}),
                        ('thick',{'stiff':(.65/.6)**3})]:
        q=[trial(r,**kwargs) for r in rows]
        sensitivity[name]={k:sum(bool(v[k]) for v in q) for k in ['pickup','transport','seat','release','withdraw','cycle']}
    (out/'screen.json').write_text(json.dumps(dict(seed=249617,kind="necessary conditions only",sensitivity=sensitivity,rows=matched),allow_nan=False))
    print(sensitivity,flush=True)
    from PIL import Image,ImageDraw,ImageFont
    image=Image.new('RGB',(1320,495),'#f5f3ef')
    d=ImageDraw.Draw(image)
    def label(x,y,s,size=20):
        d.text((x,y),s,font=ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial.ttf',size),fill='#172e40')
    label(32,20,'G5    /    Necessary conditions only    ·    absolute-angle bounds at 5° per axis',26)
    for i,stage in enumerate(['pickup','seat','cycle']):
        cx=214+i*436
        label(cx-145,68,['Enter dock & close','Reach the guide faces','Clear every static check'][i],21)
        for r in RADII:
            for j in range(72 if r>0 else 1):
                a=j*math.pi/36
                x,y=r*math.cos(a),r*math.sin(a)
                q=rows[0].copy()
                for prefix in ['pick_','place_']:
                    q.update({prefix+'x_mm':x,prefix+'y_mm':y,**{prefix+ax+'_deg':5 for ax in ('roll','yaw','pitch')}})
                q.update(mu=.35,tolerance_mm=.15,accel_m_s2=1.5)
                color='#067b70' if trial(q)[stage] else '#d34c29'
                d.ellipse((cx+4*x-3,268-4*y-3,cx+4*x+3,268-4*y+3),fill=color)
        d.ellipse((cx-64,204,cx+64,332),outline='#203649',width=2)
    label(32,448,'Green passes this check    ·    orange fails    ·    dark ring 16 mm    ·    outer ring 40 mm    ·    no credit for actual seating',20)
    image.save(out/'capture.png')
