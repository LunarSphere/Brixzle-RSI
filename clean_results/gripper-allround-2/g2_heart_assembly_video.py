# From clean_results/gripper-allround-2/g2_assembly_video.py (this branch, itself from gripper 1's make_video.py @ c6a0d10): the MuJoCo offscreen renderer, label and ffmpeg pipe.
# Changed: the heart-cam gripper 2 of g2_latch_cad.assembly2 (spine with a wall, yoke, rocker, TPU strip, heart plate, lobe rods), and a last clip that moves the plunger, rocker and arms.
"""Assembly video of the heart-cam gripper 2 from the CAD (#249).

    .venv/bin/python clean_results/gripper-allround-2/g2_heart_assembly_video.py

Writes gripper2-heart-assembly.mp4: the parts fly into place in assembly order, then a clip shows the mechanism working (plunger press, rocker, arms closing, release). Drawn from
the CAD solids; the rubber bands are simple loops (illustration), the return spring is a tube envelope and is hidden while the mechanism moves. Not a simulation.
"""
import math
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation as R
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"gripper-allround"))
import design as D  # noqa: E402
import g2_latch_cad as L  # noqa: E402
import g2_mount as MT  # noqa: E402

HERE = Path(__file__).parent
FPS, W, H = 30, 960, 600
P = D.Params()
XC = D.offset_x(P)
PIN_Z = P.pin_z
STEPS = [  # (title, matcher on (group, name), the offset in mm that the part flies in from)
    ("1. Spine (with its wall) and the two hubs", lambda g, n: g == "frame" and (n == "spine" or n.startswith("hub")), (0, 0, 40)),
    ("2. Mount plate onto the spine's tab (pads face up)", lambda g, n: n == "mount plate", (0, 0, 40)),
    ("3. Four arms, each with a lobe tab (no steel nuts on this gripper)", lambda g, n: g in ("P", "M") and (n.startswith("arm") or n.startswith("nut")), (0, 0, -45)),
    ("4. Split pin: one carbon rod each side of the hubs", lambda g, n: n.startswith("pin"), (-60, 0, 0)),
    ("5. Tie rods and stub rods", lambda g, n: n in ("tie", "stub"), (0, 0, -40)),
    ("5b. Over-centre springs: ring and collars on each tie rod, spring to the bracket", lambda g, n: n.startswith("toggle"), (0, 0, -40)),
    ("6. Lobe rods through the tabs", lambda g, n: n == "lobe rod", (0, 0, -40)),
    ("7. Plunger: ball tip, carbon rod, yoke (slots round the lobe rods), return spring", lambda g, n: n in ("plunger rod", "tip ball", "yoke", "return spring"), (0, 0, -50)),
    ("8. Rocker on its M2 screw, TPU strip in its socket", lambda g, n: n in ("rocker", "TPU strip", "pivot screw"), (0, 40, 0)),
    ("9. Heart plate on two carbon posts", lambda g, n: n in ("heart plate", "post rods"), (0, 40, 0)),
    ("10. Onto the Crazyflie, held by two rubber bands", lambda g, n: g == "__drone", (0, 0, 45)),
]
COL = {"toggle ring P": (.95, .8, .2, 1), "toggle ring M": (.95, .8, .2, 1), "toggle collar P": (.95, .8, .2, 1), "toggle collar M": (.95, .8, .2, 1), "toggle spring P": (.7, .72, .76, 1), "toggle spring M": (.7, .72, .76, 1),
       "arm": (.86, .22, .2, 1), "nut": (.75, .76, .78, 1), "pin": (.1, .1, .1, 1), "tie": (.1, .1, .1, 1), "stub": (.1, .1, .1, 1), "lobe rod": (.1, .1, .1, 1), "hub": (.96, .62, .16, 1),
       "spine": (.96, .62, .16, 1), "mount plate": (.3, .55, .9, 1), "yoke": (.3, .75, .45, 1), "plunger rod": (.1, .1, .1, 1), "tip ball": (.3, .75, .45, 1), "return spring": (.7, .72, .76, 1),
       "rocker": (.55, .4, .85, 1), "TPU strip": (.98, .45, .12, 1), "pivot screw": (.7, .72, .76, 1), "heart plate": (.55, .6, .65, 1), "post rods": (.1, .1, .1, 1)}


def to_drone(s):
    return s.translate(L.cq.Vector(-XC, 0, PIN_Z))


def solids():
    """[(group, name, trimesh in the drone frame, rgba)] for gripper 2 (heart cam) with its rubber-band mount plate; arms closed, plunger out, rocker at rest."""
    out = []
    for g, lst in L.assembly2(P, 0.0, 0.0, 0.0).items():
        for n, s, _ in lst:
            out.append((g, n.rstrip("0123456789") if n.startswith(("pin", "nut", "arm", "hub")) else n, to_drone(s)))
    out.append(("frame", "mount plate", MT.plate_solid()))
    res = []
    for g, n, s in out:
        key = n if n in COL else n.rstrip("0123456789")
        res.append((g, n, D.to_mesh(s), COL.get(key, (.7, .7, .7, 1))))
    return res


def drone_meshes():
    out = []
    for k, c in (("frame", (.2, .22, .26, 1)), ("guards", (.12, .12, .13, .35))):
        m = trimesh.load(D.REF/f"cf21B_{k}.stl"); m.apply_scale(1000 if m.extents.max() < 1 else 1); out.append((k, m, c))
    return out


def bands():
    pts = [(MT.SLOT_Y, -4.), (MT.SLOT_Y, 9.), (-MT.SLOT_Y, 9.), (-MT.SLOT_Y, -4.), (MT.SLOT_Y, -4.)]
    return [(x, [(x, y, z) for y, z in pts]) for x in (-3.0, 3.0)]


def build():
    asset, world = ET.Element("asset"), ET.Element("worldbody"); items = []
    def add(name, m, rgba):
        verts = np.asarray(m.vertices)*1e-3
        ET.SubElement(asset, "mesh", name=name, vertex=" ".join(f"{v:.6f}" for v in verts.ravel()), face=" ".join(str(int(i)) for i in np.ravel(m.faces)))
        b = ET.SubElement(world, "body", name=name, mocap="true", pos="0 0 0")
        ET.SubElement(b, "geom", type="mesh", mesh=name, rgba=" ".join(map(str, rgba)), contype="0", conaffinity="0")
    for i, (g, n, m, c) in enumerate(solids()):
        add(f"p{i}_{g}_{n}".replace(" ", "_"), m, c); items.append((g, n, f"p{i}_{g}_{n}".replace(" ", "_")))
    for k, m, c in drone_meshes():
        add(f"d_{k}", m, c); items.append(("__drone", "__drone", f"d_{k}"))
    for j, (x, path) in enumerate(bands()):
        for k, (a, b) in enumerate(zip(path, path[1:])):
            nm = f"band{j}_{k}"; bd = ET.SubElement(world, "body", name=nm, mocap="true", pos="0 0 0")
            ET.SubElement(bd, "geom", type="capsule", fromto=" ".join(f"{v*1e-3:.5f}" for v in (a[0], a[1], a[2], b[0], b[1], b[2])), size="0.0007", rgba=".9 .75 .1 1", contype="0", conaffinity="0")
            items.append(("__drone", "__band", nm))
    root = ET.Element("mujoco"); root.append(asset); root.append(world)
    vis = ET.SubElement(root, "visual"); ET.SubElement(vis, "global", offwidth=str(W), offheight=str(H)); ET.SubElement(vis, "headlight", ambient=".55 .55 .55", diffuse=".6 .6 .6", specular=".2 .2 .2")
    ET.SubElement(asset, "texture", type="skybox", builtin="flat", rgb1=".93 .94 .96", rgb2=".93 .94 .96", width="64", height="64")
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode")), items


def font(size):
    for f in ("/System/Library/Fonts/Helvetica.ttc", "/System/Library/Fonts/Supplemental/Arial.ttf"):
        try:
            return ImageFont.truetype(f, size)
        except OSError:
            pass
    return ImageFont.load_default()


def ease(t):
    t = min(max(t, 0.), 1.); return t*t*(3 - 2*t)


# --- the mechanism clip: the arm angle follows the plunger through the lost-motion slot ------------------------------------------------------------

def arm_push_deg(r, closing):
    """Arm angle (deg) the slot gives at plunger retraction r, from the rod's height: closing, the slot's lower face lifts the open arm's rod once r passes R_CLOSE; opening, the
    upper face pushes the closed arm's rod down once r falls below R_OPEN."""
    lt = L.lobe_travel(P); z = lambda th: -L.LOBE_Y*math.sin(math.radians(th)) + L.LOBE_Z*math.cos(math.radians(th))
    th = np.linspace(P.open_deg, 0.0, 600); zs = np.array([z(t) for t in th])
    zr = (lt["z_open"] - L.R_CLOSE + r if r > L.R_CLOSE else lt["z_open"]) if closing else (lt["z_closed"] if r > L.R_OPEN else lt["z_closed"] - (L.R_OPEN - r))
    return float(np.interp(min(max(zr, lt["z_open"]), lt["z_closed"]), zs, th))


def press_profile():
    """[(r, arm deg, label)] over time: press to the stop (the slot closes the arms, the toggle spring finishes 2 deg short of its barrier), rest in the pocket (latched), press again and let go
    (the slot opens the arms, the toggle spring finishes past its barrier), return."""
    rs = []
    def ramp(a, b, n, closing, lab):
        rs.extend((a + (b - a)*ease(k/(n - 1)), closing, lab) for k in range(n))
    ramp(0, 3.0, 40, True, "Press: the brick's weight on the ball tip; from r 0.3 the slot lifts the arms")
    ramp(3.0, 2.2, 20, True, "Let go a little: the heart track holds the plunger in its pocket (latched)")
    rs += [(2.2, True, "Latched: arms closed, carrying")]*30
    ramp(2.2, 3.0, 20, False, "Second press (the brick is on its seat, the drone's weight comes on)")
    ramp(3.0, 0.0, 40, False, "Release: the track lets the plunger out; at r 2.1 the slot pushes the arms open")
    rs += [(0.0, False, "Out and open")]*20
    out = []; a = float(P.open_deg); toggled = None; bar = L.lobe_travel()["barrier_deg"]      # the toggle spring's barrier (4.0 deg with the stock Lee spring)
    for r, closing, lab in rs:
        push = arm_push_deg(r, closing)
        if closing:
            tgt = 0.0 if push < (bar - 2.0) else push; a = min(a, push) if push >= (bar - 2.0) else max(a - 6.0, 0.0) if a < (bar - 2.0) + 1e-6 or toggled == "c" else a
            toggled = "c" if push < (bar - 2.0) else toggled
            a = min(a, push) if toggled != "c" else max(a - 6.0, 0.0)
        else:
            if push > bar or toggled == "o":
                toggled = "o"; a = min(a + 6.0, float(P.open_deg))
            else:
                a = push; toggled = None if r > L.R_OPEN else toggled
        out.append((r, a, lab))
    return out


def frames():
    m, items = build(); d = mujoco.MjData(m); r = mujoco.Renderer(m, H, W); cam = mujoco.MjvCamera(); out = []
    step_of = {}
    for si, (_, match, _) in enumerate(STEPS):
        for g, n, nm in items:
            if match(g, n):
                step_of.setdefault(nm, si)
    for _, _, nm in items:
        step_of.setdefault(nm, -1)
    opt = mujoco.MjvOption(); fly, hold, pre = int(1.4*FPS), int(1.0*FPS), int(.3*FPS); t_all = 0
    seq = [(si, k) for si in range(len(STEPS)) for k in range(pre + fly + hold)]
    for si, k in seq:
        u = ease((k - pre)/fly)
        for g, n, nm in items:
            mid = m.body(nm).mocapid[0]; s = step_of[nm]
            if s > si or (s == si and k < pre):
                d.mocap_pos[mid] = (0, 0, -5.); hide = True
            else:
                d.mocap_pos[mid] = np.array(STEPS[s][2], float)*(1 - u if s == si else 0.)*1e-3; hide = False
            m.geom_rgba[m.body(nm).geomadr[0], 3] = 0. if hide else (.35 if "guards" in nm else 1.)
        mujoco.mj_forward(m, d)
        az = 205 + 55*math.sin(t_all/FPS/6.); t_all += 1
        last = si >= len(STEPS) - 1
        cam.lookat[:] = (.021, .006, -.05 if not last else -.03); cam.distance = .20 if not last else .30; cam.azimuth = az; cam.elevation = -24
        r.update_scene(d, cam, opt); img = Image.fromarray(r.render().copy()); dr = ImageDraw.Draw(img)
        dr.rectangle((0, H - 64, W, H), fill=(20, 22, 26)); dr.text((14, H - 58), STEPS[si][0], fill=(255, 255, 255), font=font(24))
        dr.text((14, H - 26), f"heart-cam gripper 2  |  step {si+1} of {len(STEPS)}  |  CAD render, not a simulation", fill=(190, 195, 205), font=font(15))
        out.append(np.asarray(img))
    out += mechanism_frames(m, d, r, items, cam, opt)
    return out


def mechanism_frames(m, d, r, items, cam, opt):
    """Front view and side view (from +y, where the latch is) while the plunger is pressed, latched, pressed and released; arms, yoke, rocker and strip move with r."""
    for nm_ in [nm for g, n, nm in items if g == "__drone"]:
        m.geom_rgba[m.body(nm_).geomadr[0], 3] = 0.
    r2 = mujoco.Renderer(m, H, W//2); cx = np.array([0., 0., PIN_Z*1e-3]); piv = np.array([(L.PIV[0] - XC)*1e-3, 0., (L.PIV[1] + PIN_Z)*1e-3]); frs = []
    for k, (rr, a, lab) in enumerate(press_profile()):
        phi = L.phi_of_r(rr)
        for g, n, nm in items:
            mid = m.body(nm).mocapid[0]
            side = g if g in ("P", "M") else (n.split()[2][0] if n.startswith(("toggle ring", "toggle collar")) else None)       # the rings and collars turn with their arm pair (the ring's own small turn is not drawn)
            if side:
                rot = R.from_rotvec([np.radians(a)*(1 if side == "P" else -1), 0, 0]); d.mocap_quat[mid] = rot.as_quat()[[3, 0, 1, 2]]; d.mocap_pos[mid] = cx - rot.apply(cx)
            elif n in ("yoke", "plunger rod", "tip ball"):
                d.mocap_quat[mid] = (1, 0, 0, 0); d.mocap_pos[mid] = (0, 0, rr*1e-3)
            elif n in ("rocker", "TPU strip"):
                rot = R.from_rotvec([0, np.radians(phi), 0]); d.mocap_quat[mid] = rot.as_quat()[[3, 0, 1, 2]]; d.mocap_pos[mid] = piv - rot.apply(piv)
            elif n == "return spring" or n.startswith("toggle spring"):
                m.geom_rgba[m.body(nm).geomadr[0], 3] = 0.
            else:
                d.mocap_quat[mid] = (1, 0, 0, 0); d.mocap_pos[mid] = (0, 0, 0)
        mujoco.mj_forward(m, d)
        tiles = []
        for az, look, dist, el in ((0, (.021, 0., -.05), .20, -8), (270, (.015, .012, -.05), .15, -5)):       # front view (the arms) and side view from +y (the latch)
            cam.lookat[:] = look; cam.distance = dist; cam.azimuth = az; cam.elevation = el
            r2.update_scene(d, cam, opt); tiles.append(Image.fromarray(r2.render().copy()))
        img = Image.new("RGB", (W, H)); img.paste(tiles[0], (0, 0)); img.paste(tiles[1], (W//2, 0)); dr = ImageDraw.Draw(img)
        dr.rectangle((0, H - 64, W, H), fill=(20, 22, 26)); dr.text((14, H - 58), lab, fill=(255, 255, 255), font=font(22))
        dr.text((14, H - 26), f"plunger retraction r = {rr:4.2f} mm   arms {a:4.1f} deg  |  CAD render, kinematics only (no physics), return and toggle springs hidden", fill=(190, 195, 205), font=font(15))
        frs.append(np.asarray(img))
    return frs


if __name__ == "__main__":
    fr = frames(); out = HERE/"gripper2-heart-assembly.mp4"; h, w = fr[0].shape[:2]
    p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "23", str(out)], stdin=subprocess.PIPE)
    for f in fr + [fr[-1]]*FPS:
        p.stdin.write(f.tobytes())
    p.stdin.close(); p.wait(); print(out, round((len(fr) + FPS)/FPS, 1), "s")
