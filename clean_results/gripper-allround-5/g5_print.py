"""Export oriented G5 parts, calibration gauge, and editable X2D project."""
import argparse
import json
import sys
import zipfile
from pathlib import Path

import g5_design as D
from g5_design import G, S, HERE
from shapely.geometry import box, Point

sys.path.insert(0, str(HERE.parent / "gripper-allround-2"))
import g2_make_3mf as M

VARIANTS = {'light': (1.6,2,8),'balanced': (2.,2,15),'reinforced': (2.4,3,25)}


def source(s, final=False):
    q = json.loads((M.HERE/'bambu-x2d-settings.json').read_text())
    q.update(layer_height="0.2",initial_layer_print_height="0.2",top_shell_layers="3",bottom_shell_layers="3",
             outer_wall_speed="45",inner_wall_speed="80",initial_layer_speed="25",outer_wall_acceleration="1500",
             elephant_foot_compensation="0.10",brim_type="no_brim",seam_position="aligned")
    if final:
        (HERE/'bambu-x2d-settings.json').write_text(json.dumps(q,indent=2)+'\n')
    with zipfile.ZipFile(s) as z:
        parts = {k:z.read(k) for k in z.namelist()}
    parts["Metadata/project_settings.config"] = json.dumps(q,indent=2).encode()
    parts["3D/3dmodel.model"] = parts["3D/3dmodel.model"].replace(b"Weight-locked tongs and pickup base", b"G5 chord spring gripper")
    with zipfile.ZipFile(s,'w',zipfile.ZIP_DEFLATED) as f:
        for n,b in parts.items():
            f.writestr(n,b)


def gauge(p):
    q = box(-4,-6,30,6)
    for x,r in zip([0,6,12,18],[1.025,1.05,1.10,1.15]):
        q = q.difference(Point(x,0).buffer(r))
    q = q.difference(box(23,-.41,25.64,.41))
    return G._extrude(q,p.arm_t)


def export(out,config='balanced',full=False):
    t,walls,fill = VARIANTS[config]
    p = D.Params(arm_t=t)
    ps = {}
    slots = {}
    def add(kind,name,q,n,settings):
        m = G.to_mesh(q)
        low,high = m.bounds
        m.apply_translation([-(low[0]+high[0])/2,-(low[1]+high[1])/2,-low[2]])
        ps[name] = m,n,settings
        slots.setdefault(kind,[]).append(name)
        if full:
            path = out/"print"/"stls"/f"{name}-x{n}.stl"
            m.export(path)
            if kind!='coupon':
                m.export(out/kind/path.name)
                q.exportStep(str(out/kind/(path.stem+'.step')))
    settings = {"wall_loops":str(walls),"sparse_infill_pattern":"gyroid","sparse_infill_density":f"{fill}%"}
    for name,(q,n) in D.printed_parts(p).items():
        add("gripper",name,q,n,settings if name!="leaf" else dict(M.SOLID,wall_loops="2"))
    if full:
        add("coupon","leaf-coupon",D.printed_parts(p)['leaf'][0],1,dict(M.SOLID,wall_loops="2"))
        add("coupon","fit-gauge",gauge(p),1,settings)
        st = S.StationParams()
        parts = S.printed_parts(p,st)
        parts["plate"] = S.base_plate(p,st),1
        for name,(q,n) in parts.items():
            add("station",f"base-{name}",q,n,M.SOLID if name=="see-saw" else M.BULK)
    shapes = {n:M.outline(m) for n,(m,_,_) in ps.items()}
    def copies(names):
        return [(name,shapes[name]) for name in names for _ in range(ps[name][1])]
    def packed(names):
        return M.pack(copies(names),gap=5)
    plates = [('01 Airborne PLA', packed(slots['gripper']))]
    if full:
        ribs = copies(['base-rib'])
        plates += [('02 PLA spring and fit coupon', packed(slots['coupon'])),
                   ('03 Dock floor', packed(['base-plate'])),
                   ('04 Four capture ribs', M.pack(ribs[:4])),
                   ('05 Four ribs and closure', M.pack(ribs[4:]+copies(['base-nest','base-see-saw-stand','base-see-saw'])))]
    path = out/'print'/'gripper5.3mf' if full else out/(config+'.3mf')
    M.write(path,ps,plates)
    source(path,full)
    info = dict(plates=plates,config=config,cad=D.mass_table(p),springs=D.moments(p),stations=D.stations(p),
                rod_mm=D.rods(p),com_mm=D.combined_com(p).tolist(),mount_x=D.offset_x(p),
                parts={n:{'solid_g':m.mass*D.PLA,'count':k,'settings':c,'mm':m.extents.tolist()} for n,(m,k,c) in ps.items()})
    (path.with_suffix('.json')).write_text(json.dumps(info,indent=2,allow_nan=False)+'\n')
    print(path,info['cad'],flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument('--trials',type=Path)
    args = parser.parse_args()
    if args.trials:
        args.trials.mkdir(exist_ok=False)
        for name in VARIANTS:
            export(args.trials,name)
    else:
        export(HERE,config="light",full=True)
