"""Mass and load calculations. Conservative section method, not fatigue evidence."""
from math import cos,sin,radians,pi
from pathlib import Path
import json
import numpy as np
import g4_cad as C
H=C.HERE
def save(name,data):
    (H/'results'/name).write_text(json.dumps(data,allow_nan=False,indent=2))

def main():
    plates=json.loads((H/'print/slice-summary.json').read_text())['plates']
    cad=json.loads((H/'results/cad.json').read_text())
    geo=json.loads((H/'results/geometry.json').read_text())
    fork=plates[0]['estimated_paths_g']
    glue=.10
    fasteners=.20
    aircraft=37.
    deck=2.7
    air=plates[0]['total_g']+glue+fasteners
    brick=plates[1]['estimated_paths_g']['110']
    stock=geo['stock']['volume']*.00124
    payload=air+brick+deck
    air_cad=sum(cad[n]['cad_g']*cad[n]['quantity'] for n in ('fork','mount','spine'))
    body=C.trimesh.load(H/'brick/keyway-brick-x1.stl')
    meshes=[C.D.to_mesh(s) for s in C.air_parts()]+[body]
    masses=[fork[k] for k in ('108','106','102','104')]+[brick]
    for m,g in zip(meshes,masses):
        m.density=g/m.volume
    rows=[(q.mass,q.center_mass,q.moment_inertia) for q in meshes]
    rows.append((glue+fasteners,np.array([C.XC,0.,90.]),np.diag([50.,50.,50.])))
    com=sum(g*x for g,x,J in rows)/(air+brick)
    Jtot=sum(J+g*((v-com)@(v-com)*np.eye(3)-np.outer(v-com,v-com)) for g,v,J in rows)
    budget=dict(PLA_cad_g=air_cad,PLA_g=plates[0]['total_g'],fork_each=fork['102'],mount=fork['108'],spine=fork['106'],
                fasteners_allowance_g=fasteners,adhesive_allowance_g=glue,assembled_g=air,stock_solid_g=stock,
                keyway_solid_g=cad['keyway-brick']['cad_g'],keyway_slice_g=brick,station_pla_g=sum(r['total_g'] for r in plates[2:5]),
                payload_no_deck_g=air+brick,margin_no_deck_g=40-air-brick,payload_deck_g=payload,margin_deck_g=40-payload,
                guarded_total_g=aircraft+payload,gripper_plus_brick_com_from_motor_mm=(com-[C.XC,0,C.Z]).tolist(),
                gripper_plus_brick_I_com_kgm2=(Jtot*1e-9).tolist(),deck_g=deck)
    save('mass-budget.json',budget)
    g=9.81
    W=brick*g/1000
    cg=body.center_mass[0]
    r=(cg+8)/58
    F=W*(1-r)/2
    E=1800.
    def structure(b,h,L,F):
        return dict(width_mm=b,height_mm=h,length_mm=L,bending_MPa=6*F*L/b/h**2,deflection_mm=4*F*L**3/E/b/h**3)
    config={}
    for key,(w,h,t,d,p,*_) in C.GRADES.items():
        config[key]={}
        for f in (F,.24,.72):
            config[key][str(round(f,4))]=dict(finger=structure(w,h*cos(radians(40)),6,f),
                bridge=structure(w,3.8,30,f),spine=structure(t,d,48,f),
                mount=structure(10,p,15,f),biased_root_MPa=1.5*6*f*6/(w-.15)/((h-.15)*cos(radians(40)))**2)
    mechanical=dict(assumed_E_MPa=E,weight_N=W,near_left_right_N=F,far_left_right_N=W*r/2,
                    config=config,gravity_tip_x_ms2=g*(cg+8)/(61-body.center_mass[2]),
                    gravity_tip_y_ms2=g*C.TIP/(61-body.center_mass[2]),thrust_headroom_N=1.177-(payload+aircraft)*g/1000,
                    level_peak_horizontal_N=.25*(payload+aircraft)*g/1000,
                    preload_normal_N=.018,max_slide_friction_N=.5*.018,slide_work_mJ=.035*7.4,
                    release_min_slack_mm=2.8-.9,release_max_slack_mm=9-.9-2,nominal_slack_mm=4,
                    key_x_allowance_mm=(7.2-1.8)/2,key_y_inward_allowance_mm=C.TIP-C.KEY)
    save('mechanics.json',mechanical)
    def inside(r,angle,yaw):
        x=r*cos(angle)
        y=r*sin(angle)
        # Guard disc approximation. Bounding support requirements independent of brick seating.
        e=35.4*(abs(cos(yaw))+abs(sin(yaw)))+34.4
        return x-e>=-93.3 and x+e<=93.3+C.SHIFT and abs(y)+e<=93.3
    envelope={}
    for radius in (0,5,10,16,20,25,30,35,40):
        envelope[radius]={a:sum(inside(radius,radians(b),radians(a)) for b in range(0,360,5)) for a in [0,5]}
    save('mouth.json',dict(label='Guard cylinders inside bounding mouth only. 72 azimuths every 5 degrees, level approach. No guarantee of alignment.',inside_by_radius_and_yaw=envelope))
    print(budget,mechanical['gravity_tip_x_ms2'],envelope)
if __name__=='__main__':
    main()
