"""Summarize saved trials, and compute static margins from the final geometry."""
import gzip
import json
import math
from pathlib import Path
import numpy as np
import g5_design as D
from g5_review import P
from cases import interval, LAYOUTS

OUT=D.HERE/'results'
G,S=D.G,D.S


def stats(data):
    total=len(data)
    counted=lambda k,n: dict(k=k,n=n,ci=interval(k,n)) if n else None
    picked=[r for r in data if r['pickup']['ok']]
    carried=[r for r in data if r.get('transit',{}).get('ok')]
    finished=[r for r in data if r['complete']]
    return dict(first_pick=counted(sum(not x['pickup']['back_offs'] for x in picked),total),
                pick=counted(len(picked),total),transport=counted(len(carried),len(picked)),
                seated=counted(sum(r['place']['outcome']=='seated' for r in carried),len(carried)),
                open=counted(sum(min(r['place'].get('arms_deg',[0]))>20 for r in carried),len(carried)),
                clear=counted(sum(r['place']['away_mm']>100 for r in carried),len(carried)),
                cycle=counted(len(finished),total),
                largest_pickup_radius=max([math.hypot(r['input']['pick_x_mm'],r['input']['pick_y_mm']) for r in finished],default=0),
                largest_placement_radius=max([math.hypot(r['input']['place_x_mm'],r['input']['place_y_mm']) for r in finished],default=0))


def summarize():
    rows=[]
    for path in sorted((OUT/'cycles').glob('*.gz')):
        with gzip.open(path,'rt') as f:
            rows.append(dict(log=path.name,**json.load(f)['result']))
    trials=[r for r in rows if r['input']['i']>=0]
    by_layout={layout:stats([r for r in trials if r['input']['layout']==layout]) for layout in LAYOUTS}
    report=dict(seed=249617,method='simulated, uncalibrated contact',by_layout=by_layout,all=stats(trials),
                controls=[r for r in rows if r['input']['i']<0],trials=trials)
    (OUT/'validation.json').write_text(json.dumps(report,allow_nan=False,indent=2)+'\n')
    print(report['all'])


def static():
    p=P
    cad=json.loads((D.HERE/'print/gripper5.json').read_text())
    deck=json.loads((OUT/'mass-budget.json').read_text())
    total=(deck['with_deck_g']+37)/1000
    g=9.81
    w=cad['cad']['brick']*g/1000
    spring=D.flex(p,0)
    gravity=cad['springs']['0']['closing_gravity_Nmm']
    num=2
    r=28-(p.zp-61.25+G.seat_drop(p))
    nominal=S.lever(S.StationParams())
    high=nominal['push_g']*(105-59.5-2)/(105-p.stub_x-1)*.00981
    max_snap=high*p.push_y+gravity-D.flex(p,30)['torque_Nmm']
    closure=2*high+2*max_snap/(p.zp-61.25)*3
    conservative=.0024*g*p.push_y*(1-.5*math.tan(math.radians(15)))
    filt=dict(station=nominal,upper_vertical_contact_N=closure,unloaded_airframe_weight_N=g*total-w,
              conservative_dock_margin_Nmm=conservative+gravity-1.05*spring['torque_Nmm']-.005,
              conservative_return_margin_Nmm=D.flex(p,30)['torque_Nmm']*.95-.085-.005,
              net_release_threshold_N=2*(spring['torque_Nmm']*.95-gravity-.005)/r,
              closing_arm_mm=r,closed_weight_torque_Nmm=w*r/2,weight_N=w,hover_N=total*g,
              demand_two_m_s2_N=total*math.hypot(g,2),
              tip_twist_rad=4.5*spring['force_N']*p.length/(900*(p.leaf_w*p.leaf_t**3/3)),
              root_flexure_safety_assuming_20_MPa=20/spring['stress_MPa'])
    loads={}
    def beam(name,f,L,b,t,E=2500):
        I=b*t**3/12
        loads[name]=dict(force_N=f,L_mm=L,width_mm=b,depth_mm=t,E_MPa=E,
                         root_MPa=f*L*t/(2*I),tip_mm=f*L**3/(3*E*I))
    for label,f in [('equal',w/4),('asymmetric',w/2),('all_on_one',w),('impact_2g_two',w)]:
        beam('jaw_'+label, f,34,1.6,2.1)
    beam('across_2m_s2_one_side',w*2/g,34,2.1,1.6)
    beam('spine_2g_rear',2*w*9/58,41,4,5.5,1250)
    beam('boss_load_2g',2*w/2,15,3,2)
    beam('hook_one_side_2g',w,8,1.6,2.4)
    beam('hub_shoulder',.12,6,1.6,1.5)
    beam('stub_contact',high,20.3,2,2,70000)
    variants={}
    for v in ('light','balanced','reinforced'):
        prev=json.loads((OUT/'first-pass'/f'{v}.json').read_text())
        sl=json.loads((OUT/'first-pass'/f'{v}-slice.json').read_text())['sliced_plates'][0]
        mm=prev['parts']['jaw']['mm'][2]
        air=sl['filaments'][0]['total_used_g']+.28+sum(k for _,k in prev['rod_mm'])*.214*28.34952/(48*25.4)
        variants[v]=dict(airborne_g=air,print_s=sl['total_predication'],jaw_stiffness_ratio=mm/1.6,
                         tip_2g_mm=loads['jaw_impact_2g_two']['tip_mm']*1.6/mm,
                         reset_margin_Nmm=.95*D.flex(p,30)['torque_Nmm']-prev['springs']['30']['closing_gravity_Nmm']-.005)
    (OUT/'mechanics.json').write_text(json.dumps(dict(balance=filt,beams=loads,variants=variants),indent=2,allow_nan=False)+'\n')
    print(filt,variants)


if __name__=='__main__':
    summarize()
    static()
