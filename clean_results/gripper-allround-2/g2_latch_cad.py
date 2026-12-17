# From clean_results/gripper-allround/design.py @ c6a0d10 (gripper 1): _extrude(), _plane(), spine_profile(), arm_profile() are imported read only; the plane helpers are copied.
# Changed: everything here is new: gripper 2's heart-cam latch, the plunger and its yoke, a wall under the spine, and arms with a lobe tab.
"""Gripper 2's heart-cam latch as printable parts, placed in gripper 1's frame, with checks (#249).

Frames: "pin frame" = x along the brick (brick-frame x), y across, z up from the pin axis (the drone frame's z is this + pin_z). Units mm.

Layout (all of it in the free space between the two hubs, under the spine):
- the plunger: a 2 mm carbon rod at (x = 22, y = 0) from the ball tip in the brick's pit up through a guide ear, a yoke and the spine bar; a return
  spring (steel compression, OD 4) over the rod between the yoke and the bar. The pin is split (a short pin on each side) so the rod needs no hole in it.
- the yoke: a flat plate with two obround holes (the lost-motion slots) round two 2 mm carbon "lobe rods" that run through a tab on each arm at
  y = -+6.5, z = -3.75; the slot's lower face closes the arms when the plunger rises, its upper face opens them when the plunger falls.
- the rocker: a flat PLA plate on an M2 screw through the wall, y 12.0 to 14.3. Its input arm (4 mm) has a slot for a pin on the yoke's lug; its output
  arm carries a TPU arc strip whose tip (a steel pin) rides in the heart plate's track (y 14.6 to 17.6), at radius 26 mm: s = 26 atan(r / 4), as g2_heart.
- the wall: a plate (y 10 to 11.6, outside the tie rods) hanging from a flange on the spine bar's right half, carrying the screw, the guide ear and two posts for the heart plate.
"""
from dataclasses import dataclass
import math
import sys
from pathlib import Path

import cadquery as cq
import numpy as np
from shapely import affinity
from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import unary_union

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"gripper-allround"))
import design as D  # noqa: E402
import g2_heart as H  # noqa: E402
import g2_toggle_cad as TG  # noqa: E402

PLA, TPU, CARBON, STEEL = D.PLA, 1.21e-3, D.CARBON, 7.85e-3     # g/mm^3; TPU 95A about 1.21 g/cm^3 (a guess)
XR = 22.0                      # the plunger: the brick's pit
PIV = (26.0, -6.0)             # rocker pivot (x, z), pin frame
R_OUT, A_IN = H.R_OUT, H.A_IN
BETA0 = 10.0                   # deg: tip's angle from straight down at r = 0, toward +x; it decreases as the plunger rises
LOBE_Y, LOBE_Z = 6.5, -3.75    # the arm tab's hole, P arm: at y = -6.5, z = -3.75 (tail side, below the pin): opening moves it down and in, closing lifts it; found by a search (clear of the other pair's arms and the hubs by 0.4 mm)
POST_W, POST_S = 5.0, (5.0, 14.0)                  # the plate's two posts sit outside the rocker's sweep: this far outside the tip's arc (radius 26 + 5.0), at these s: clear of the brick's sloping top
Y_WALL, Y_ROCK, Y_PLATE = (10.0, 11.6), (12.0, 14.3), (14.6, 17.6)
R_CLOSE, R_OPEN = 0.3, 2.1      # plunger retraction at which the slot's lower face meets an open arm's rod, and its upper face a closed arm's rod
TIP_Z0 = -65.6                 # ball centre at r = 0 (pit floor 8.9 + radius 2 - 0.5, brick frame, minus the pin's 76)
HEART_NUTS = 0                 # M4 nuts on the heart gripper's arms: none. 48-per-case sims without them did as well as with them (results/nonuts-9810.json, nonuts-9920.json); the nut pockets stay in the arms, empty
TOG_X = {"P": 8.0, "M": 14.0}    # x of the two over-centre springs (the latch is at x 20 to 29; the hubs at -1.1 and 43.1)
TOG_T, TOG_RING_R, TOG_BOSS_R, TOG_POST_R, TOG_POST_L = 4.0, TG.SEAT, 2.0, 0.7, 2.2          # x thickness of ring and boss; ring radius; seat boss; post radius and length (mm)
TOG_BRACKET_Z = (11.8, 13.4)   # the fixed end's arm, level with the top of the spine bar (z 8 to 13.5): above the spring (its top flank at A is z 11.3), the ring (top 9.2 at 30 deg) and the tie rod, under the mount plate (z 19 to 21)
RET = dict(part="CI 008C 07", od=2.59, wire=0.2, L0=15.88, k=0.72*0.175127, solid=2.7)   # the plunger's return spring: Lee Spring stock part (catalogue row CI 008C 07: OD 0.102 in, wire 0.008 in, 0.625 in free, 0.72 lbf/in, solid 0.106 in)
OPEN_MARGIN_DEG = 7.0           # deg: the yoke drives an arm past the barrier by this much when it opens (11 deg with the 4 deg barrier, as the custom spring's 9 + 2): the stock spring has little torque just past its small barrier
RET_SLACK, RET_BORE, RET_SEAT = 0.1, 1.5, 3.0   # mm: the gap at r = 0 is the spring's free length less this (a preload of 0.01 N); the counterbores' radius; the yoke boss's counterbore depth
DEPTH = (0.6, 1.1, 1.6)        # floor depths of the track: left channel, top/pocket/right channel, bottom (a stair ramp joins them)


def slab(poly, y0, y1):
    """Extrude a shapely polygon in (x, z) between y0 and y1 (copied from gripper 1's _extrude and _plane)."""
    t = y1 - y0; s = D._extrude(poly, t)
    return D._plane(s, "xz").translate(cq.Vector(0, (y0 + y1)/2, 0))


def cyl(p0, p1, r):
    p0, p1 = np.array(p0, float), np.array(p1, float); d = p1 - p0
    return cq.Solid.makeCylinder(r, float(np.linalg.norm(d)), cq.Vector(*p0), cq.Vector(*d))


def polar(w, s, beta0=BETA0):
    """Track coordinates (w across, s along, mm) -> (x, z) in the pin frame: radius R_OUT + w about the pivot, angle beta0 - s / R_OUT from straight down."""
    b = math.radians(beta0) - s/R_OUT; rho = R_OUT + w
    return PIV[0] + rho*math.sin(b), PIV[1] - rho*math.cos(b)


def to_xz(poly_ws, seg=0.25):
    """Map a shapely polygon in (w, s) to (x, z) after densifying its edges."""
    p = poly_ws.segmentize(seg)
    ext = [polar(*c) for c in p.exterior.coords]; holes = [[polar(*c) for c in h.coords] for h in p.interiors]
    return Polygon(ext, holes)


# --- the track plate -----------------------------------------------------------------------------------------------------------------

def track_regions(t=H.Track(), r_f=0.2, play=0.1):
    """Groove polygons (w, s) for the tip's centre region grown by the tip radius and play, and their depth zones."""
    g = r_f + play; yP = t.sp + t.dp
    top = lambda x: yP + (t.xP0 - x)*t.gL/(t.xP0 - t.xLo)
    isl = Polygon([(t.xLi, t.yb1), (t.xRi, t.yb0), (t.xRi, yP + t.dr), (t.xP1, yP), (t.xP1, t.sp), (t.xP0, t.sp), (t.xP0, yP), (t.xLi, top(t.xLi))])
    big = t.s_top + 1.2
    ceil = Polygon([(t.xP0, yP + t.gap), (t.xRo, yP + t.gap + t.m*(t.xRo - t.xP0)), (t.xRo, big + 3), (t.xP0, big + 3)])
    F = box(t.xLo, 0, t.xRo, big).difference(isl).difference(ceil)
    foot = lambda x: t.yb1 + (t.yb0 - t.yb1)*(x - t.xLi)/(t.xRi - t.xLi)
    below = Polygon([(t.xLi, -1), (t.xRo, -1), (t.xRo, foot(t.xRo)), (t.xLi, t.yb1)])             # under the foot and G2
    left = box(t.xLo - 1, -1, t.xLi, top(t.xLo) + 0.0).intersection(Polygon([(t.xLo - 1, -1), (t.xLi, -1), (t.xLi, top(t.xLi)), (t.xLo - 1, top(t.xLo - 1))]))
    zones = {}
    zb = F.intersection(below)
    ramp = []
    n = 5
    for k in range(n):                                                                           # the stair ramp under the foot: depth grows to the right
        x0 = t.xLi + (t.xRi - t.xLi)*k/n; x1 = t.xLi + (t.xRi - t.xLi)*(k + 1)/n if k < n - 1 else t.xRo
        ramp.append((F.intersection(below).intersection(box(x0, -1, x1, 40)), DEPTH[0] + (DEPTH[2] - DEPTH[0])*(k + 1)/n))
    zl = F.intersection(left); zt = F.difference(below).difference(left)
    grow = lambda z: z.buffer(g, join_style=1)
    return {"left": (grow(zl), DEPTH[0]), "top": (grow(zt), DEPTH[1]), "ramp": [(grow(z), d) for z, d in ramp]}, F


def heart_plate_solid(t=H.Track()):
    zones, F = track_regions(t)
    outline = to_xz(Polygon(F.convex_hull.buffer(2.6, join_style=1).exterior)).buffer(0)
    posts = [polar(POST_W, POST_S[0]), polar(POST_W, POST_S[1])]                # outside the arc, beyond the rocker's pocket (radius 22.6 to 29.4)
    pb = [Point(*p).buffer(3.3, 24) for p in posts]
    from shapely.ops import nearest_points
    webs = [LineString([Point(*p), nearest_points(Point(*p), outline)[1]]).buffer(1.6, cap_style=1) for p in posts]       # each post is webbed to the plate
    body = unary_union([outline, *pb, *webs])
    plate = slab(body, *Y_PLATE)
    for z, d in [zones["left"], zones["top"], *zones["ramp"]]:
        mp = z.geoms if hasattr(z, "geoms") else [z]
        for g in mp:
            if g.area < 1e-6:
                continue
            plate = plate.cut(slab(to_xz(g), Y_PLATE[0] - 0.01, Y_PLATE[0] + d))
    for p in posts:
        plate = plate.cut(cyl((p[0], Y_PLATE[0] - 1, p[1]), (p[0], Y_PLATE[1] + 1, p[1]), 1.15))
    return plate, posts


# --- the rocker, the strip, the tip ----------------------------------------------------------------------------------------------------

def rocker_polygon(phi_deg=0.0):
    """Rocker in (x, z): pivot disc, input arm to the -x side with a slot for the yoke's pin, output arm to the strip's root."""
    px, pz = PIV
    disc = Point(px, pz).buffer(3.6, 24)
    arm_in = box(px - A_IN - 3.0, pz - 1.7, px, pz + 1.7)
    b_root = math.radians(BETA0 - 26.4)                              # root of the strip at r = 0, deg from straight down
    rr = R_OUT - 3.0
    arm_out = LineString([(px, pz), (px + rr*math.sin(b_root), pz - rr*math.cos(b_root))]).buffer(1.5, cap_style=1)
    pocket = Point(px + R_OUT*math.sin(b_root), pz - R_OUT*math.cos(b_root)).buffer(3.4, 16)
    body = unary_union([disc, arm_in, arm_out, pocket])
    slot = box(px - A_IN - 1.0 - 0.6, pz - 0.7, px - A_IN + 1.0 + 0.6, pz + 0.7)                   # 1.4 wide, runs along the arm
    root = Point(px + R_OUT*math.sin(b_root), pz - R_OUT*math.cos(b_root))
    body = body.difference(slot).difference(Point(px, pz).buffer(1.15, 16)).difference(strip_polygon(0.0))     # the strip sits in a socket of its own shape
    return affinity.rotate(body, -phi_deg, origin=(px, pz))          # the plunger rising turns it clockwise (x right, z up)


def strip_polygon(phi_deg=0.0):
    """TPU arc strip: radius 25.6 to 26.4, from the root (26.4 deg behind the tip) to the tip, plus a root block in the arm's pocket."""
    px, pz = PIV; b_t = math.radians(BETA0 - phi_deg); b_r = b_t - math.radians(26.4)
    n = 30; outer = [(px + 26.4*math.sin(b), pz - 26.4*math.cos(b)) for b in np.linspace(b_r, b_t, n)]
    inner = [(px + 25.6*math.sin(b), pz - 25.6*math.cos(b)) for b in np.linspace(b_t, b_r, n)]
    arc = Polygon(outer + inner)
    root = Point(px + R_OUT*math.sin(b_r), pz - R_OUT*math.cos(b_r)).buffer(2.0, 12)
    return unary_union([arc, root])


def tip_xz(phi_deg=0.0, w=0.0):
    return polar_phi(phi_deg, w)


def polar_phi(phi_deg, w=0.0):
    b = math.radians(BETA0 - phi_deg); rho = R_OUT + w
    return PIV[0] + rho*math.sin(b), PIV[1] - rho*math.cos(b)


# --- plunger, yoke, spine with a wall -------------------------------------------------------------------------------------------------------

def lobe_travel(p=D.Params()):
    """Vertical travel (mm) of the arm tab's hole between closed and open, `close_drive`, the travel that takes an open arm 2 deg short of the toggle spring's barrier (the
    chosen spring's barrier is at 4.0 deg, `g2_toggle_cad`; the custom 0.05 N/mm one's was 9.0 and the first one's 5.9), and `open_drive`, the travel down from closed that takes a closed arm 2 deg past it."""
    z = lambda th: -LOBE_Y*math.sin(math.radians(th)) + LOBE_Z*math.cos(math.radians(th))
    b = TG.tie_pivot(*TG.CHOSEN["a"], TG.CHOSEN["k"], TG.CHOSEN["L0"], solid=TG.CHOSEN["solid"], od=TG.CHOSEN["od"])["barrier"]
    return {"full": z(0.) - z(p.open_deg), "close_drive": z(b - 2.0) - z(p.open_deg), "open_drive": z(0.) - z(b + OPEN_MARGIN_DEG), "z_closed": z(0.), "z_open": z(p.open_deg), "barrier_deg": b, "open_drive_to_deg": b + OPEN_MARGIN_DEG}


def slot_height(r_close=R_CLOSE, r_open=R_OPEN, rod_d=2.0, p=D.Params()):
    """Obround hole height in the yoke: 2 rod radii plus the lost motion, from the closing and opening events (see ITERATIONS.md)."""
    return lobe_travel(p)["full"] + rod_d + r_close - r_open


def yoke_zc(p=D.Params()):
    """z of the yoke's slot centre at r = 0 (the yoke's boss is zc +- 3)."""
    lt = lobe_travel(p); return lt["z_open"] - 1.0 - R_CLOSE + slot_height(p=p)/2


def ret_top(p=D.Params()):
    """z of the return spring's upper seat (the pocket's ceiling in the spine bar): the spring's free length above the counterbore floor in the yoke's boss, less the slack."""
    return yoke_zc(p) + RET["L0"] - RET_SLACK


def lobe_y_range(p=D.Params()):
    """(y_min, y_max) of the P arm's tab hole over the arm's travel: the rod moves along an arc, so the yoke's slots are wider than the rod by this much."""
    ys = [D._r(-LOBE_Y, LOBE_Z, th)[0] for th in np.linspace(0.0, p.open_deg, 31)]
    return min(ys), max(ys)


def yoke_solid(r_close=R_CLOSE, r_open=R_OPEN, p=D.Params()):
    """The yoke: a flat plate on the rod with two obround holes (the lost-motion slots), a boss for the rod, and a lug out through the wall to the rocker's slot."""
    h = slot_height(r_close, r_open, p=p); lt = lobe_travel(p)
    z_lf0 = lt["z_open"] - 1.0 - r_close                      # lower face of the slot at r = 0 (rod centre z_open, radius 1)
    zc = z_lf0 + h/2                                           # slot centre
    y0, y1 = lobe_y_range(p)
    yz = lambda poly, x0, x1: D._plane(D._extrude(poly, x1 - x0), "yz").translate(cq.Vector((x0 + x1)/2, 0, 0))
    ymax = -y0 + 1.2 + 1.0                                     # P's slot reaches y = y0 - 1.2 on the outside; a 1 mm wall beyond it
    plate = box(-ymax, zc - h/2 - 1.0, ymax, zc + h/2 + 1.0)   # (y, z) outline: clear of the closed tie rods at y = 7 to 9, z 2.5 to 4.5
    boss = box(-2.4, zc - 3.0, 2.4, zc + 3.0)
    body = yz(plate, XR - 1.2, XR + 1.2).fuse(yz(boss, XR - 2.2, XR + 2.2))
    for sgn in (-1, 1):                                        # the lost-motion slots round the lobe rods (long in y: the rod follows an arc)
        ya, yb = sorted((sgn*(y0 - 1.2), sgn*(y1 + 1.2)))
        body = body.cut(yz(box(ya, zc - h/2, yb, zc + h/2), XR - 3, XR + 3))
    body = body.cut(cyl((XR, 0, zc - 4), (XR, 0, zc + 4), 1.15))                       # the rod's bore
    body = body.cut(cyl((XR, 0, zc), (XR, 0, zc + RET_SEAT + 1.0), RET_BORE))          # the return spring's seat: a 3 mm counterbore in the boss's top, floor at zc
    lug = box(ymax - 0.7, PIV[1] - 1.5, Y_WALL[1] + 0.2, PIV[1] + 1.5)                  # out to the rocker through the wall's window; starts beyond the M slot (y < 7.7)
    body = body.fuse(yz(lug, XR - 1.0, XR + 1.0))
    pin = cyl((XR, Y_WALL[1], PIV[1]), (XR, Y_ROCK[0] + 1.8, PIV[1]), 0.6)               # 1.2 mm pin into the rocker's slot
    return body.fuse(pin), zc, h


def spine_solid(p=D.Params()):
    """Gripper 1's spine (bar, tenon) with a 2.3 mm hole for the plunger rod at x = 22, a flange over the tie rods out to y = 11.6, and a wall hanging from it
    outside the tie rods: a strut down to the rocker's pivot, two beams to the heart plate's posts, and a guide ear (a bridge back to the rod) with a bore."""
    xc = D.offset_x(p); bar = slab(D.spine_profile(p, xc), -2.0, 2.0)
    px, pz = PIV; zear = -16.0
    posts = [polar(POST_W, POST_S[0]), polar(POST_W, POST_S[1])]
    fl = cq.Workplane("XY").box(4.4, Y_WALL[1] + 2.0, 4.0, centered=False).translate((XR + 2.3, -2.0, 9.5)).val()      # z 9.5 to 13.5, above the open tie rods (z up to 8)
    beams = [LineString([(px, pz), q]).buffer(2.2, cap_style=1) for q in posts]
    strut = box(XR + 2.3, pz - 4.0, XR + 6.7, 13.5)
    wall = slab(unary_union([strut, *beams, box(XR - 2.4, zear - 1.7, XR + 4.0, zear + 1.7)]), *Y_WALL)
    ear_s = cq.Workplane("XY").box(4.8, Y_WALL[0] + 1.9 + 0.01, 3.4, centered=False).translate((XR - 2.4, -1.9, zear - 1.7)).val()    # the ear reaches over to the rod
    s = bar.fuse(fl).fuse(wall).fuse(ear_s).fuse(cyl((XR, 0, 8.0), (XR, 0, ret_top(p) + 1.0), 2.5))       # a boss round the plunger's axis widens the 4 mm bar for the return spring's pocket
    s = s.cut(cyl((XR, 0, 6), (XR, 0, 16), 1.15)).cut(cyl((XR, 0, zear - 3), (XR, 0, zear + 3), 1.15))
    s = s.cut(cyl((XR, 0, 7.0), (XR, 0, ret_top(p)), RET_BORE))                          # the return spring's upper seat: a pocket in the bar's underside, ceiling at ret_top
    s = s.cut(cyl((px, Y_WALL[0] - 1, pz), (px, Y_WALL[1] + 1, pz), 1.1))                # the pivot screw's hole
    s = s.cut(slab(box(XR - 1.5, pz - 1.5 - 0.4, XR + 1.5, pz + 1.5 + 3.0 + 0.4), Y_WALL[0] - 0.5, Y_WALL[1] + 0.5))     # the window for the yoke's lug (it rises 3 mm)
    for q in posts:
        s = s.cut(cyl((q[0], Y_WALL[0] - 1, q[1]), (q[0], Y_WALL[1] + 1, q[1]), 1.15))
    for side in ("P", "M"):
        s = s.fuse(toggle_bracket(side))
    return s, posts


def rocker_solid(phi_deg=0.0):
    return slab(rocker_polygon(phi_deg), *Y_ROCK)


def strip_solid(phi_deg=0.0):
    return slab(strip_polygon(phi_deg), *Y_ROCK)


def parts(phi_deg=0.0, r=0.0, p=D.Params()):
    """{name: (solid, material density g/mm^3 or None for supplier mass)} in the pin frame, the plunger at retraction r and the rocker at phi."""
    spine, posts = spine_solid(p); plate, _ = heart_plate_solid(); yoke, zc, h = yoke_solid(p=p)
    rod_top = 7.0
    lift = lambda s, dz: s.translate(cq.Vector(0, 0, dz))
    out = {"spine": (spine, PLA), "heart plate": (plate, PLA), "rocker": (rocker_solid(phi_deg), PLA), "TPU strip": (strip_solid(phi_deg), TPU),
           "yoke": (lift(yoke, r), PLA)}
    out["plunger rod"] = (lift(cyl((XR, 0, TIP_Z0), (XR, 0, rod_top), 1.0), r), CARBON)
    ball = cq.Solid.makeSphere(2.0, cq.Vector(XR, 0, TIP_Z0), cq.Vector(0, 0, 1), -90, 90, 360).cut(cyl((XR, 0, TIP_Z0), (XR, 0, TIP_Z0 + 3), 1.05))
    out["tip ball"] = (lift(ball, r), PLA)
    sp0, sp1 = zc + r, ret_top(p)                                    # the spring runs from the counterbore floor in the yoke's boss to the pocket's ceiling in the bar
    out["return spring"] = (cyl((XR, 0, sp0), (XR, 0, sp1), RET["od"]/2).cut(cyl((XR, 0, sp0 - 1), (XR, 0, sp1 + 1), RET["od"]/2 - RET["wire"])), None)
    # an M2 x 6 mm pan head screw: the head (4.0 mm across, 1.6 mm high) sits on the wall's inner face (y 10), the 5.6 mm of shaft goes through the wall and the rocker into a thin M2 nut (1.3 mm)
    out["pivot screw"] = (cq.Compound.makeCompound([cyl((PIV[0], Y_WALL[0] - 1.6, PIV[1]), (PIV[0], Y_WALL[0], PIV[1]), 2.0), cyl((PIV[0], Y_WALL[0], PIV[1]), (PIV[0], Y_ROCK[1] + 1.3, PIV[1]), 1.0),
                                                    cyl((PIV[0], Y_ROCK[1], PIV[1]), (PIV[0], Y_ROCK[1] + 1.3, PIV[1]), 1.9)]), None)
    out["post rods"] = (cq.Compound.makeCompound([cyl((q[0], Y_WALL[0], q[1]), (q[0], Y_PLATE[1] - 0.4, q[1]), 1.0) for q in posts]), CARBON)
    return out


# --- the over-centre springs (g2_toggle_cad): a bracket under the spine bar, a free ring on the tie rod, a collar each side, a steel spring ----------------------

def _tog(deg, side="P"):
    """P-frame geometry of one spring at arm angle deg: the ring's centre T (on the tie rod), A, the unit vector v from T to A and the spring's seat-to-seat length."""
    ty, tz = D._r(D.Params().tie_y, D.Params().tie_z, deg); ay, az = TG.CHOSEN["a"]
    d = np.array([ay - ty, az - tz]); L = float(np.hypot(*d))
    return np.array([ty, tz]), np.array([ay, az]), d/L, L - TG.SEAT


def _mirror_to(solid, side):
    """A P-frame solid (y > 0) as the P or M spring's: the M side is the mirror in y, both are moved to the spring's x."""
    if side == "M":
        solid = solid.mirror("XZ")
    return solid.translate(cq.Vector(TOG_X[side], 0, 0))


def _line_cyl(p2d, q2d, r):
    """Cylinder along the segment p to q in the (y, z) plane at x = 0."""
    return cyl((0, p2d[0], p2d[1]), (0, q2d[0], q2d[1]), r)


def toggle_bracket(side):
    """The fixed end: an arm from the spine bar out above the spring, a web down to a seat boss that starts at A, and a post along toward the ring."""
    T15, A, v, _ = _tog(15.0); ay, az = A
    arm = cq.Workplane("XY").box(TOG_T, ay + 3.3 - 0.5, TOG_BRACKET_Z[1] - TOG_BRACKET_Z[0], centered=False).translate((-TOG_T/2, 0.5, TOG_BRACKET_Z[0])).val()
    web = cq.Workplane("XY").box(TOG_T, 2.0, TOG_BRACKET_Z[1] - 9.0, centered=False).translate((-TOG_T/2, ay + 1.3, 9.0)).val()
    boss = _line_cyl(A, A + v*2.0, TOG_BOSS_R)                      # the seat face is at A; v points from the ring to A, so the boss lies behind it
    post = _line_cyl(A, A - v*TOG_POST_L, TOG_POST_R)                # toward the ring, into the spring
    return _mirror_to(arm.fuse(web).fuse(boss).fuse(post), side)


def toggle_ring(deg, side):
    """The free ring on the tie rod, turned to line up with the spring: a ring (r 2.2, 4 mm long, 2.15 mm bore), a seat boss to 2.2 mm from the rod's centre, a post toward A."""
    T, A, v, _ = _tog(deg)
    ring = cq.Solid.makeCylinder(TOG_RING_R, TOG_T, cq.Vector(-TOG_T/2, T[0], T[1]), cq.Vector(1, 0, 0))
    boss = _line_cyl(T, T + v*TG.SEAT, TOG_BOSS_R)
    post = _line_cyl(T + v*TG.SEAT, T + v*(TG.SEAT + TOG_POST_L), TOG_POST_R)
    body = ring.fuse(boss).fuse(post).cut(cq.Solid.makeCylinder(1.075, TOG_T + 2, cq.Vector(-TOG_T/2 - 1, T[0], T[1]), cq.Vector(1, 0, 0)))
    return _mirror_to(body, side)


def toggle_collars(deg, side):
    """Two collars on the tie rod (2.0 mm bore, glued), 0.2 mm from the ring each side, 1.2 mm thick, radius 2.0 (they rotate with the arm: placed at the rod's position at deg)."""
    T, _, _, _ = _tog(deg); out = []
    for sgn in (-1, 1):
        x0 = sgn*(TOG_T/2 + 0.2) - (1.2 if sgn < 0 else 0.0)
        c = cq.Solid.makeCylinder(2.0, 1.2, cq.Vector(x0, T[0], T[1]), cq.Vector(1, 0, 0)).cut(cq.Solid.makeCylinder(1.0, 3.0, cq.Vector(x0 - 1, T[0], T[1]), cq.Vector(1, 0, 0)))
        out.append(_mirror_to(c, side))
    return out


def toggle_spring(deg, side):
    """The steel spring as a tube (the stock spring's OD 2.59, ID 2.19) from the ring's seat face to the fixed seat, 0.4 mm short of it: the fixed boss's face is square to the spring's mean
    direction (arm at 15 deg), the spring tilts up to 12 deg either side and rests on the rim of its end coil, which the rigid tube would otherwise cut into by 1.5 sin 12 = 0.3 mm."""
    T, A, v, L = _tog(deg)
    od = TG.CHOSEN["od"]; tube = _line_cyl(T + v*TG.SEAT, A - v*0.4, od/2).cut(_line_cyl(T + v*(TG.SEAT - 1), A + v, od/2 - TG.STOCK_TOGGLE["wire"]))
    return _mirror_to(tube, side)


TOGGLE_NAMES = ("toggle ring P", "toggle ring M", "toggle spring P", "toggle spring M", "toggle collar P0", "toggle collar P1", "toggle collar M0", "toggle collar M1")


def toggle_interference(p=D.Params(), angles=(0.0, 5.0, 9.0, 15.0, 22.0, 30.0), tol=0.02):
    """Overlap volumes (mm^3 > tol) between each toggle part and every other solid of the assembly (latch at rest), at several arm angles: [(angle, a, b, v)]."""
    hits = []
    for th in angles:
        a = assembly2(p, th, 0.0, 0.0); items = [(g, n, s) for g, lst in a.items() for n, s, _ in lst]
        for i, (gi, ni, si) in enumerate(items):
            for gj, nj, sj in items[i + 1:]:
                if not (ni.startswith("toggle") or nj.startswith("toggle")) or ni.startswith("toggle") and nj.startswith("toggle") and ni[-1] != nj[-1] and False:
                    continue
                if gi == gj and gi in ("P", "M"):
                    continue
                if not _bb_overlap(si, sj):
                    continue
                v = si.intersect(sj).Volume()
                if v > tol:
                    hits.append((float(th), f"{gi}/{ni}", f"{gj}/{nj}", round(v, 3)))
    return hits


# --- the whole gripper 2 in the pin frame, and its checks ---------------------------------------------------------------------------------------

def arm_profile2(p=D.Params()):
    """Gripper 1's +y arm with a lobe tab: a 2.6 mm radius boss at (-LOBE_Y, LOBE_Z) joined to the arm by a 2.8 mm web, and a 2.1 mm hole for the lobe rod."""
    from shapely.ops import nearest_points
    c = Point(-LOBE_Y, LOBE_Z); base = D.arm_profile(p)
    tab = unary_union([c.buffer(2.6, 20), LineString([c, nearest_points(c, base)[1]]).buffer(1.4, cap_style=1)])
    return unary_union([base, tab]).difference(Point(-LOBE_Y, LOBE_Z).buffer(1.05, 16))


def lobe_rods(p=D.Params()):
    """[(name, length)]: two 2 mm carbon lobe rods through the tabs: P's through the two P arms (outer), M's through the two M arms (inner)."""
    s = D.stations(p); span = lambda a: s[a][1] - s[a][0] + p.arm_t
    return [("lobe P", round(span("P"), 1)), ("lobe M", round(span("M"), 1))]


def pins(p=D.Params()):
    """Split pin: one 2 mm carbon rod each side, from the outer arm to 3 mm past the hub: [(x0, x1)]."""
    s = D.stations(p); t = p.arm_t
    return [(s["P"][0] - t/2 - 1.5, s["hub"][0] + t/2 + 1.5), (s["hub"][1] - t/2 - 1.5, s["P"][1] + t/2 + 1.5)]


def assembly2(p=D.Params(), deg=0.0, phi_deg=0.0, r=0.0):
    """{group: [(name, solid, density)]} in the pin frame: frame (pins, hubs, g2 spine, latch), arms P and M with nuts, ties, stubs, lobe rods."""
    st = D.stations(p); out = {"frame": [], "P": [], "M": [], "latch": []}
    for i, (a, b) in enumerate(pins(p)):
        out["frame"].append((f"pin{i}", cyl((a, 0, 0), (b, 0, 0), p.rod_d/2), D.CARBON))
    sp, _ = spine_solid(p); out["frame"].append(("spine", sp, PLA))
    for i, x in enumerate(st["hub"]):
        out["frame"].append((f"hub{i}", D._plane(D._extrude(D.hub_profile(p), p.arm_t), "yz").translate(cq.Vector(x, 0, 0)), PLA))
    for side, sg in (("P", 1), ("M", -1)):
        poly = affinity.rotate(arm_profile2(p), deg, origin=(0, 0)); poly = poly if sg > 0 else affinity.scale(poly, -1, 1, origin=(0, 0))
        ty, tz = D._r(p.tie_y, p.tie_z, deg); ny, nz = D._r(-p.tail, 0, deg); py, pz = D._r(-p.push_y, p.push_z, deg); L = dict(D.rods(p)); n = L[f"stub {side}"]
        out[side] = [(f"arm{i}", D._plane(D._extrude(poly, p.arm_t), "yz").translate(cq.Vector(x, 0, 0)), PLA) for i, x in enumerate(st[side])]
        out[side] += [("tie", cyl((st[side][0] - p.arm_t/2, sg*ty, tz), (st[side][1] + p.arm_t/2, sg*ty, tz), p.rod_d/2), D.CARBON),
                      ("stub", cyl((p.stub_x - n, sg*py, pz), (p.stub_x, sg*py, pz), p.rod_d/2), D.CARBON)]
        ly, lz = D._r(-sg*LOBE_Y*0 - LOBE_Y, LOBE_Z, deg); L2 = dict(lobe_rods(p))[f"lobe {side}"]
        out[side].append(("lobe rod", cyl((st[side][0] - p.arm_t/2, sg*ly, lz), (st[side][0] - p.arm_t/2 + L2, sg*ly, lz), p.rod_d/2), D.CARBON))
        for i, x in enumerate(st[side] if HEART_NUTS else ()):          # no steel nuts on the heart gripper (HEART_NUTS = 0): its arms are driven by the cam and held by the toggle springs
            vol = math.pi*(3.5**2 - 1.65**2)*D.NUT_T*p.nuts
            nut = cq.Solid.makeCylinder(3.5, D.NUT_T*p.nuts, cq.Vector(x - D.NUT_T*p.nuts/2, sg*ny, nz), cq.Vector(1, 0, 0))
            out[side].append((f"nut{i}", nut.cut(cq.Solid.makeCylinder(1.65, 20, cq.Vector(x - 10, sg*ny, nz), cq.Vector(1, 0, 0))), D.NUT_G*p.nuts/vol))
    for n, (s, rho) in parts(phi_deg, r, p).items():
        if n != "spine":
            out["latch"].append((n, s, rho))
    for side in ("P", "M"):                                      # the over-centre springs follow the arm angle (the M arms turn with the P arms)
        out["latch"].append((f"toggle ring {side}", toggle_ring(deg, side), PLA))
        out["latch"].append((f"toggle spring {side}", toggle_spring(deg, side), None))
        for i, c in enumerate(toggle_collars(deg, side)):
            out["latch"].append((f"toggle collar {side}{i}", c, PLA))
    return out


def phi_of_r(r):
    return math.degrees(math.atan(r/A_IN))


def spring_mass_g(k, od, wire, g_mpa=70000.0, rho=7.9e-3):
    """Mass of a closed-and-ground compression spring of rate k (N/mm), outside diameter od and wire (mm): (n + 2) coils, n = G d^4 / (8 D^3 k) from the textbook formula (the rate is the
    catalogue's, the coil count a prediction; the formula reproduced Lee's CI 008BC 07 within 4%)."""
    D_ = od - wire; n = g_mpa*wire**4/(8*D_**3*k)
    return (n + 2)*math.pi*D_*math.pi*(wire/2)**2*rho


def mass_table(p=D.Params()):
    a = assembly2(p); rows = {}
    for g, lst in a.items():
        for n, s, rho in lst:
            rows[f"{g}/{n}"] = s.Volume()*rho if rho else 0.
    rows[f"latch/return spring (Lee Spring {RET['part']}: steel, OD {RET['od']}, wire {RET['wire']}, free {RET['L0']}, a stock part)"] = spring_mass_g(RET["k"], RET["od"], RET["wire"])
    rows["latch/M2 screw + nut (pivot)"] = 0.15
    rows["latch/steel tip pin 0.6 x 3.5"] = 0.007
    rows["latch/shim follower strip"] = 0.
    for side in ("P", "M"):
        rows[f"latch/toggle spring {side} (Lee Spring {TG.STOCK_TOGGLE['part']}: steel, OD {TG.STOCK_TOGGLE['od']}, wire {TG.STOCK_TOGGLE['wire']}, free {TG.STOCK_TOGGLE['L0']}, a stock part)"] = spring_mass_g(TG.CHOSEN["k"], TG.STOCK_TOGGLE["od"], TG.STOCK_TOGGLE["wire"])
    return rows


STATES = {"open, plunger out": (30.0, 0.0), "closing, half": (15.0, 1.5), "latched, carrying": (0.0, 2.2), "pressed to the stop, closed": (0.0, 3.0), "pressed to the stop, open": (30.0, 3.0)}


def _bb_overlap(a, b, pad=0.0):
    A, B = a.BoundingBox(), b.BoundingBox()
    return not (A.xmax + pad < B.xmin or B.xmax + pad < A.xmin or A.ymax + pad < B.ymin or B.ymax + pad < A.ymin or A.zmax + pad < B.zmin or B.zmax + pad < A.zmin)


def interference(p=D.Params(), states=STATES, tol=0.02):
    """Overlap volumes (mm^3 > tol) between every pair of different solids, in each state: (arm angle deg, plunger retraction r mm; the rocker follows r).
    The yoke and the plunger rod rise by r; the arms are at their angle (the lobe rods follow the arms, so a state the arms and plunger cannot reach together shows
    the slot working, not a collision: the pairs involving the lobe rods and the yoke are listed separately)."""
    out = {}
    for name, (deg, r) in states.items():
        a = assembly2(p, deg, phi_of_r(r), r); items = [(g, n, s) for g, lst in a.items() for n, s, _ in lst]; hits = []
        for i in range(len(items)):
            for j in range(i + 1, len(items)):
                gi, ni, si = items[i]; gj, nj, sj = items[j]
                if gi == gj and gi in ("P", "M"):
                    continue
                if not _bb_overlap(si, sj):
                    continue
                v = si.intersect(sj).Volume()
                if v > tol:
                    hits.append((f"{gi}/{ni}", f"{gj}/{nj}", round(v, 3)))
        out[name] = hits
    return out


# --- more checks, and the export -----------------------------------------------------------------------------------------------------------

def lobe_clearance(p=D.Params(), n=16):
    """Smallest gap (mm) between the P lobe rod's surface and the other pair's arm, the hubs and the other pair's tie rod and stub, over the arm's travel (shapely, fast)."""
    P0 = D.arm_profile(p); hub = D.hub_profile(p); gap = 1e9
    for t in np.linspace(0.0, p.open_deg, n):
        Mr = affinity.scale(affinity.rotate(P0, t, origin=(0, 0)), -1, 1, origin=(0, 0))
        ty, tz = D._r(p.tie_y, p.tie_z, t); py, pz = D._r(-p.push_y, p.push_z, t)
        obstacle = unary_union([Mr, hub, Point(-ty, tz).buffer(p.rod_d/2), Point(-py, pz).buffer(p.rod_d/2)])
        y, z = D._r(-LOBE_Y, LOBE_Z, t); gap = min(gap, Point(y, z).distance(obstacle) - p.rod_d/2)
    return gap


def sweep(p=D.Params(), rs=None, tol=0.05):
    """Overlaps (mm^3) between the latch's parts and the spine as the plunger rises from 0 to 3 mm (the return spring's envelope is left out)."""
    bad = []
    for r in (np.arange(0.0, 3.01, 0.25) if rs is None else rs):
        ps = parts(phi_of_r(r), float(r), p); sp, _ = spine_solid(p); ps["spine"] = (sp, None)
        names = [n for n in ps if n != "return spring"]
        for i in range(len(names)):
            for j in range(i + 1, len(names)):
                a, b = ps[names[i]][0], ps[names[j]][0]
                if _bb_overlap(a, b):
                    v = a.intersect(b).Volume()
                    if v > tol:
                        bad.append((float(r), names[i], names[j], round(v, 3)))
    return bad


def brick_clearance(p=D.Params(), rs=(0.0, 2.2, 3.0)):
    """Smallest distance (mm) from each latch part to the brick while it is held (brick frame z = pin frame z + zp), by sampled surface points; the plunger rod and ball are in the pit by design."""
    import trimesh
    m = D.brick_body().mesh; pq = trimesh.proximity.ProximityQuery(m); out = {}
    def pts(s):
        v, f = s.tessellate(0.3, 0.3); V = np.array([[q.x, q.y, q.z] for q in v])
        return np.vstack([V, trimesh.Trimesh(V, np.array(f), process=False).sample(3000)])
    for r in rs:
        ps = {n: s for n, (s, _) in parts(phi_of_r(r), float(r), p).items() if n not in ("plunger rod", "tip ball")}; ps["spine"] = spine_solid(p)[0]
        for n, s in ps.items():
            d = -float(pq.signed_distance(pts(s) + np.array([0, 0, p.zp])).max()); out[n] = min(out.get(n, 1e9), d)
    return {k: round(v, 2) for k, v in out.items()}


def export(outdir, p=D.Params(), big=False):
    """Write STL and STEP of every printed part and `latch-checks.json` (interference, sweep, brick clearance, masses) into outdir. The heart plate's STEP (6 MB, its grooves are
    arcs cut as many short edges) and the assembly STEP (25 MB) are written only with big=True."""
    import json
    outdir = Path(outdir); outdir.mkdir(parents=True, exist_ok=True)
    ps = parts(0.0, 0.0, p); sp, _ = spine_solid(p)
    printed = {"g2_spine": sp, "g2_heart_plate": ps["heart plate"][0], "g2_rocker": ps["rocker"][0], "g2_tpu_strip": ps["TPU strip"][0], "g2_yoke": ps["yoke"][0], "g2_tip_ball": ps["tip ball"][0],
               "g2_toggle_ring": toggle_ring(15.0, "P"), "g2_toggle_collar": toggle_collars(0.0, "P")[0]}
    for n, s in printed.items():
        cq.exporters.export(cq.Workplane("XY").add(s), str(outdir/f"{n}.stl"))
        if big or n != "g2_heart_plate":
            cq.exporters.export(cq.Workplane("XY").add(s), str(outdir/f"{n}.step"))
    if big:
        asm = cq.Compound.makeCompound([s for g in assembly2(p, 0.0, phi_of_r(2.2), 2.2).values() for _, s, _ in g])
        cq.exporters.export(cq.Workplane("XY").add(asm), str(outdir/"g2_latch_assembly.step"))
    t = mass_table(p)
    ay, az = TG.CHOSEN["a"]
    tog = {"geometry": {**TG.CHOSEN, "seat_mm": TG.SEAT, "x_mm": TOG_X}, "label": "predicted, quasi-static 2D (toggle) and CAD overlaps over the swing (angles listed)", "angles_deg": [0.0, 9.0, 15.0, 22.0, 30.0],
           "metrics": TG.tie_pivot(ay, az, TG.CHOSEN["k"], TG.CHOSEN["L0"], solid=TG.CHOSEN["solid"], od=TG.CHOSEN["od"]), "interference": toggle_interference(p, angles=(0.0, 9.0, 15.0, 22.0, 30.0), tol=0.0)}
    rec = {"toggle": tog, "label": "predicted from CAD volumes (PLA 1.24, TPU 1.21 (a guess), carbon, steel g/cm^3), not weighed", "interference": interference(p, tol=0.05), "sweep": sweep(p), "brick_clearance_mm": brick_clearance(p),
           "lobe_clearance_mm": round(lobe_clearance(p), 2), "lobe_travel": lobe_travel(p), "slot_height_mm": round(slot_height(p=p), 3), "lobe_y_range": lobe_y_range(p), "mass_g": {k: round(v, 3) for k, v in t.items()},
           "mass_total_g": round(sum(t.values()), 3), "heart_track": H.printed(), "heart_clearances": H.clearances()}
    (outdir/"latch-checks.json").write_text(json.dumps(rec, indent=1, default=float))
    return rec
