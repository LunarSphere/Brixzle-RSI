"""G5 spring tips and return cartridge. Dimensions in brick mm. G1 geometry used read-only."""
import math
import sys
from dataclasses import dataclass, replace
from functools import lru_cache
from pathlib import Path

import cadquery as cq
import numpy as np
from shapely import affinity
from shapely.geometry import box, Point, Polygon
from shapely.ops import unary_union

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "gripper-allround"))
import design as G
import station as S

to_mesh = G.to_mesh
brick_body = G.brick_body
stations, rods = G.stations, G.rods
offset_x = G.offset_x
PLA = 1.26e-3
GLUE_G = .08
HARDWARE_G = G.SCREWS_G + GLUE_G


@dataclass(frozen=True)
class Params(G.Params):
    nuts: int = 0
    arm_t: float = 1.6
    leaf_t: float = .60
    leaf_w: float = 2.4
    length: float = 39.
    preload: float = 3.0
    modulus: float = 2500.  # MPa, assumption for printed PLA
    root_r: float = 13.1

    def __post_init__(self):
        if self.nuts or not all(map(math.isfinite, self.__dict__.values())) or self.open_deg != 30:
            raise ValueError("use the 30 degree slotted hub with no nuts")
        if min(self.leaf_t, self.leaf_w, self.modulus, self.preload, self.length) <= 0:
            raise ValueError("positive flexure dimensions required")
        if self.length > 40 or self.arm_t > 2.4 or self.arm_t < 1.6:
            raise ValueError("spring must fit between the hubs")


def flex(p, deg):
    """End-loaded rectangular cantilever, normal to the tie rod's mid-travel radius."""
    r = math.hypot(p.tie_y, p.tie_z)
    half = math.radians(p.open_deg / 2)
    a = math.radians(deg) - half
    k = p.modulus * p.leaf_w * p.leaf_t**3 / (4 * p.length**3)
    delta = max(0, p.preload + r * (math.sin(half) - math.sin(a)))
    eps = 1.5 * p.leaf_t * delta / p.length**2
    return dict(k_N_mm=k, delta_mm=delta, force_N=k * delta, strain=eps,
                stress_MPa=p.modulus * eps, energy_mJ=k * delta**2 / 2,
                torque_Nmm=r * math.cos(a) * k * delta)


def arm_profile(p):
    # Replace the nut pocket and oversized tail by just enough material to carry the stub.
    q = G.arm_profile(p).intersection(box(-p.push_y-2.6, -45, 45, 25))
    return unary_union([q, box(-p.push_y-2.6, -2.8, -p.push_y+2.6, 1.6)]).simplify(.012)


def mid_angle(p):
    return math.degrees(math.atan2(p.tie_z, p.tie_y)) + p.open_deg/2


def neutral(p):
    return math.hypot(p.tie_y, p.tie_z)*math.sin(math.radians(p.open_deg/2)) - p.rod_d/2 + p.preload


def socket(p):
    # YZ coordinates before rotating through mid_angle. Straight through, glue only at outer face.
    u, v = p.root_r, neutral(p) - p.leaf_t/2
    return box(u-p.leaf_w/2-.12, v-p.leaf_t/2-.11, u+p.leaf_w/2+.12, v+p.leaf_t/2+.11)


def hub(p):
    base = G.hub_profile(p)
    for side in (1, -1):
        flip = lambda q: affinity.scale(affinity.rotate(q, mid_angle(p), origin=(0,0)), side, 1, origin=(0,0))
        pad = flip(socket(p).buffer(1.48))
        bridge = unary_union([pad, Point(side*7.2, 7.6).buffer(1.3)]).convex_hull
        base = base.union(bridge).difference(flip(socket(p)))
    for ring in G.hub_profile(p).interiors:
        base = base.difference(Polygon(ring))
    return base.simplify(.01)


def blade(p):
    u, w, l = p.root_r, p.leaf_w/2, p.length
    # Rounded heel on inside of widened contact paddle. Flat on the plate, three 0.20 mm layers.
    q = unary_union([box(-p.arm_t-.4,u-w,l+1.5,u+w), box(l,7,l+1.5,u+w)])
    return q.buffer(.7).buffer(-.7).buffer(-.35).buffer(.35).simplify(.02)


def leaf_clearance(p, deg):
    # Entire free radial beam lane vs rod (paddle excluded) and slot vs rod.
    R = math.hypot(p.tie_y, p.tie_z)
    return min(p.root_r-p.leaf_w/2-R-p.rod_d/2, socket(p).distance(Point(R, 0))-p.rod_d/2)


@lru_cache(None)
def leaf_mesh(p):
    mesh = to_mesh(G._extrude(blade(p),p.leaf_t))
    # Split the long edges for the bending plot. CAD exports use the straight unstrained blade.
    import trimesh
    m = mesh
    for x in np.linspace(0,p.length,10)[:-1]:
        a = m.slice_plane([x,0,0],[1,0,0])
        b = m.slice_plane([x,0,0],[-1,0,0])
        m = trimesh.util.concatenate([a,b])
    m.merge_vertices()
    return m


def leaves(p, deg):
    """In place, linear beam tip deflection. Beam centerline is bent separately for rendering."""
    p0 = stations(p)['hub'][0]+p.arm_t/2
    d = flex(p, deg)['delta_mm']
    for side in (1, -1):
        m = leaf_mesh(p).copy()
        x, u, v = m.vertices.T.copy()
        s = np.clip(x/p.length,0,1)
        v += neutral(p)-p.leaf_t/2-d*s*s*(3-s)/2
        a = math.radians(mid_angle(p))
        m.vertices = np.array([x+p0,side*(u*math.cos(a)-v*math.sin(a)),u*math.sin(a)+v*math.cos(a)+p.zp]).T
        if side < 0:
            m.invert()
        yield m


@lru_cache(None)
def printed_parts(p):
    return {'jaw': (G._extrude(arm_profile(p),p.arm_t),4),
            'spring-hub': (G._extrude(hub(p),p.arm_t),1),
            'stop-hub': (G._extrude(G.hub_profile(p),p.arm_t),1),
            'spine': (G._extrude(G.spine_profile(p,offset_x(p)),4.),1),
            'mount': (G.plate_solid(p),1),
            'leaf': (G._extrude(blade(p),p.leaf_t),2)}


def mass_table(p):
    parts = {name: k*q.Volume()*PLA for name,(q,k) in printed_parts(p).items()}
    parts.update(carbon=sum(math.pi*p.rod_d**2*l/4*G.CARBON for _,l in rods(p)),
                 adhesive_allowance=GLUE_G, nylon_allowance=G.SCREWS_G)
    g = sum(parts.values())
    return dict(parts=parts,gripper=g,brick=brick_body().mass_g,total=g+brick_body().mass_g)


@lru_cache(None)
def assembly(p):
    """G1 positions, new shoulders, new hub, no nut or nut pocket. Drone frame mm."""
    # G1 CAD generates disposable nut volumes during assembly. Build its carrier at the
    # old datum, translate all axes to the nut-free datum, then replace the fixed spine.
    temp = G.Params(**{k:getattr(p,k) for k in G.Params.__dataclass_fields__ if k != "nuts"})
    out = G.assembly(temp)
    for key,pieces in out.items():
        out[key] = [(name,s.translate((offset_x(temp)-offset_x(p),0,0)),rho) for name,s,rho in pieces if "nut" not in name]
    solids = printed_parts(p)
    def at(name,x):
        return G._plane(solids[name][0],'yz').translate((x-offset_x(p),0,p.pin_z))
    out['frame'] = [(n, at('spring-hub',stations(p)['hub'][0]) if n == 'hub0' else obj,
                     PLA if n != 'pin' else G.CARBON) for n,obj,rho in out['frame']]
    out["frame"] = [(n,solids["mount"][0] if n=="plate" else
                    G._plane(solids["spine"][0],"xz").translate((-offset_x(p),0,p.pin_z)) if n=="spine" else obj,rho)
                    for n,obj,rho in out["frame"]]
    for side in "PM":
        out[side] = [(n,obj,rho) for n,obj,rho in out[side] if n in ('tie','stub')]
        for i,x in enumerate(stations(p)[side]):
            q = at('jaw',x)
            out[side].append((f'jaw{i}',q if side=='P' else q.mirror('XZ'), PLA))
    return out


@lru_cache(None)
def meshes(p):
    return {k:[(n,to_mesh(q),rho) for n,q,rho in items] for k,items in assembly(p).items()}


def placed(p,deg=0,down=0,minus=None):
    """Meshes in the STL brick frame."""
    import trimesh
    for team,items in meshes(p).items():
        a = deg if team=='P' else -(deg if minus is None else minus) if team=='M' else 0
        for n,q,rho in items:
            m = q.copy()
            m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(a),[1,0,0],[0,0,p.pin_z]))
            m.apply_translation([offset_x(p),0,p.zp-p.pin_z+down])
            yield team,n,m
    for i,m in enumerate(leaves(p,deg)):
        if i and minus is not None:
            m = list(leaves(p,minus))[1]
        yield 'frame',f'leaf{i}',m.apply_translation([0,0,down])


@lru_cache(None)
def body_props(p, printed_scales=()):
    out = {}
    scales = dict(printed_scales)
    for body,items in meshes(p).items():
        rows = []
        for n,q,rho in items:
            group = {'jaw0':'jaw','jaw1':'jaw','plate':'mount','hub0':'spring-hub','hub1':'stop-hub'}.get(n,n)
            m = q.copy()
            m.density = rho * scales.get("carbon" if rho==G.CARBON else group,1.)
            rows.append((m.mass,m.center_mass,m.moment_inertia))
        if body == 'frame':
            for q in leaves(p,0):
                q.apply_translation([-offset_x(p),0,p.pin_z-p.zp])
                q.density = PLA * scales.get('leaf',1.)
                rows.append((q.mass,q.center_mass,q.moment_inertia))
            rows.append((HARDWARE_G,np.array([0.,0.,-5.]),np.diag([45.,5.,50.])))
        total = sum(x for x,_,_ in rows)
        c = sum(x*y for x,y,_ in rows)/total
        inertia = sum(I+x*((y-c)@(y-c)*np.eye(3)-np.outer(y-c,y-c)) for x,y,I in rows)
        out[body] = (float(total),c,inertia)
    return out


def combined_com(p):
    rows = list(body_props(p).values()) + [(brick_body().mass_g,np.asarray(brick_body().com_mm)+[-offset_x(p),0,p.pin_z-p.zp],None)]
    return sum(m*x for m,x,_ in rows)/sum(m for m,_,_ in rows)


def moments(p):
    data = {}
    for angle in [0,15,30]:
        m,c,_=body_props(p)['P']
        y,z=G._r(c[1],c[2]-p.pin_z,angle)
        data[str(angle)] = dict(**flex(p,angle),closing_gravity_Nmm=m*.00981*y)
    return data


if __name__=='__main__':
    p=Params()
    print(hub(p).geom_type,arm_profile(p).geom_type,offset_x(p),stations(p),rods(p),flush=True)
    print(mass_table(p),flush=True);print(combined_com(p),moments(p),flush=True)
