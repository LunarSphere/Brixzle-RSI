# From clean_results/gripper-allround/make_video.py @ c6a0d10 (gripper 1): the MuJoCo offscreen renderer, the label helper and the ffmpeg pipe.
# Changed: no physics. The CAD parts of design.assembly() are mocap bodies that fly into place in assembly order; gripper 2's rubber-band plate replaces the screw plate.
"""Assembly video of the fallback gripper (gripper 1 with the rubber-band mount plate) from the CAD (#249).

    .venv/bin/python clean_results/gripper-allround-2/g2_assembly_video.py

Writes gripper2-fallback-assembly.mp4: parts appear and move into place in the order of ASSEMBLY.md, with the step labelled. Drawn from the CAD
solids; the rubber bands are drawn as simple loops (illustration, not CAD). Not a simulation.
"""
import math
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"gripper-allround"))
import design as D  # noqa: E402
import g2_mount as MT  # noqa: E402

HERE = Path(__file__).parent
FPS, W, H = 30, 960, 600
P = D.Params()
STEPS = [  # (title, part-name matcher, offset in mm that the part flies in from)
    ("1. Spine and the two hubs", lambda b, n: b == "frame" and (n == "spine" or n.startswith("hub")), (0, 0, 40)),
    ("2. Mount plate onto the spine's tab (pads face up)", lambda b, n: n == "plate", (0, 0, 40)),
    ("3. Four arms, a nut pressed into each tail", lambda b, n: b in "PM" and (n.startswith("arm") or n.startswith("nut")), (0, 0, -45)),
    ("4. Pin through the arms and both hubs", lambda b, n: n == "pin", (-60, 0, 0)),
    ("5. Tie rods, one through each pair of arms", lambda b, n: n == "tie", (0, 0, -40)),
    ("6. Stub rods in the two back arms", lambda b, n: n == "stub", (50, 0, 0)),
    ("7. Onto the Crazyflie, held by two rubber bands", lambda b, n: n == "__drone", (0, 0, 45)),
]
COL = {"arm": (.86, .22, .2, 1), "nut": (.75, .76, .78, 1), "pin": (.1, .1, .1, 1), "tie": (.1, .1, .1, 1), "stub": (.1, .1, .1, 1), "hub": (.96, .62, .16, 1), "spine": (.96, .62, .16, 1), "plate": (.3, .55, .9, 1)}


def solids():
    """[(body, name, trimesh mesh in the drone frame, rgba)] with gripper 2's plate in place of the screw plate."""
    out = []
    for body, items in D.assembly(P, 0.).items():
        for n, s, _ in items:
            if n == "plate":
                s = MT.plate_solid()
            m = D.to_mesh(s); out.append((body, n, m, COL.get(n.rstrip("0123456789"), (.7, .7, .7, 1))))
    return out


def drone_meshes():
    out = []
    for k, c in (("frame", (.2, .22, .26, 1)), ("guards", (.12, .12, .13, .35))):
        m = trimesh.load(D.REF/f"cf21B_{k}.stl"); m.apply_scale(1000 if m.extents.max() < 1 else 1); out.append((k, m, c))
    return out


def bands():
    """Two rubber bands drawn as capsule loops through the end slots and over the top of the board (illustration)."""
    pts = [(MT.SLOT_Y, -4.), (MT.SLOT_Y, 9.), (-MT.SLOT_Y, 9.), (-MT.SLOT_Y, -4.), (MT.SLOT_Y, -4.)]
    return [(x, [(x, y, z) for y, z in pts]) for x in (-3.0, 3.0)]


def build():
    asset, world = ET.Element("asset"), ET.Element("worldbody"); items = []
    def add(name, m, rgba):
        verts = np.asarray(m.vertices)*1e-3
        ET.SubElement(asset, "mesh", name=name, vertex=" ".join(f"{v:.6f}" for v in verts.ravel()), face=" ".join(str(int(i)) for i in np.ravel(m.faces)))
        b = ET.SubElement(world, "body", name=name, mocap="true", pos="0 0 0")
        ET.SubElement(b, "geom", type="mesh", mesh=name, rgba=" ".join(map(str, rgba)), contype="0", conaffinity="0")
    for i, (body, n, m, c) in enumerate(solids()):
        add(f"p{i}_{body}_{n}", m, c); items.append((body, n, f"p{i}_{body}_{n}"))
    for k, m, c in drone_meshes():
        add(f"d_{k}", m, c); items.append(("drone", "__drone", f"d_{k}"))
    for j, (x, path) in enumerate(bands()):
        for k, (a, b) in enumerate(zip(path, path[1:])):
            nm = f"band{j}_{k}"; bd = ET.SubElement(world, "body", name=nm, mocap="true", pos="0 0 0")
            ET.SubElement(bd, "geom", type="capsule", fromto=" ".join(f"{v*1e-3:.5f}" for v in ((x, *a[1:]) if False else (a[0], a[1], a[2], b[0], b[1], b[2]))), size="0.0007", rgba=".9 .75 .1 1", contype="0", conaffinity="0")
            items.append(("band", "__drone", nm))
    root = ET.Element("mujoco"); root.append(asset); root.append(world)
    vis = ET.SubElement(root, "visual"); ET.SubElement(vis, "global", offwidth=str(W), offheight=str(H)); ET.SubElement(vis, "headlight", ambient=".55 .55 .55", diffuse=".6 .6 .6", specular=".2 .2 .2")
    ET.SubElement(asset, "texture", type="skybox", builtin="flat", rgb1=".93 .94 .96", rgb2=".93 .94 .96", width="64", height="64")
    m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode")); return m, items


def font(size):
    for f in ("/System/Library/Fonts/Helvetica.ttc", "/System/Library/Fonts/Supplemental/Arial.ttf"):
        try:
            return ImageFont.truetype(f, size)
        except OSError:
            pass
    return ImageFont.load_default()


def ease(t):
    t = min(max(t, 0.), 1.); return t*t*(3 - 2*t)


def frames():
    m, items = build(); d = mujoco.MjData(m); r = mujoco.Renderer(m, H, W); cam = mujoco.MjvCamera(); out = []
    mocap = {m.body(n).mocapid[0]: n for _, _, n in items}; step_of = {}
    for si, (_, match, _) in enumerate(STEPS):
        for b, n, nm in items:
            if match(b, n):
                step_of[nm] = si
    for nm in step_of.keys() ^ {n for _, _, n in items}:                               # parts no step names: shown from the start
        step_of.setdefault(nm, -1)
    opt = mujoco.MjvOption(); fly, hold, pre = int(1.4*FPS), int(1.2*FPS), int(.3*FPS); t_all = 0
    seq = [(si, k) for si in range(len(STEPS)) for k in range(pre + fly + hold)]
    for si, k in seq:
        u = ease((k - pre)/fly)
        for body, n, nm in items:
            mid = m.body(nm).mocapid[0]; s = step_of[nm]
            if s > si or (s == si and k < pre):
                d.mocap_pos[mid] = (0, 0, -5.); alpha_hide = True                      # far below the view: not yet there
            else:
                off = np.array(STEPS[s][2], float)*(1 - u if s == si else 0.)*1e-3
                d.mocap_pos[mid] = off; alpha_hide = False
            gi = m.body(nm).geomadr[0]; m.geom_rgba[gi, 3] = 0. if alpha_hide else (.35 if "guards" in nm else 1.)
        mujoco.mj_forward(m, d)
        az = 205 + 55*math.sin(t_all/FPS/6.); t_all += 1
        cam.lookat[:] = (.021, 0, -.05 if si < 6 else -.03); cam.distance = .17 if si < 6 else .30; cam.azimuth = az; cam.elevation = -24
        r.update_scene(d, cam, opt); img = Image.fromarray(r.render().copy()); dr = ImageDraw.Draw(img)
        dr.rectangle((0, H - 64, W, H), fill=(20, 22, 26)); dr.text((14, H - 58), STEPS[si][0], fill=(255, 255, 255), font=font(26))
        dr.text((14, H - 26), f"gripper 1 with gripper 2's rubber-band plate  |  step {si+1} of {len(STEPS)}  |  CAD render, not a simulation", fill=(190, 195, 205), font=font(15))
        out.append(np.asarray(img))
    return out


if __name__ == "__main__":
    fr = frames(); out = HERE/"gripper2-fallback-assembly.mp4"; h, w = fr[0].shape[:2]
    p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "23", str(out)], stdin=subprocess.PIPE)
    for f in fr + [fr[-1]]*FPS:
        p.stdin.write(f.tobytes())
    p.stdin.close(); p.wait(); print(out, round((len(fr) + FPS)/FPS, 1), "s")
