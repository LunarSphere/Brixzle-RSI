# From clean_results/gripper-allround/make_video.py @ c6a0d10 (gripper 1, this branch): Rec, prepare, font, label, render and the ffmpeg pipe.
# Changed: gripper 2's g2_sim.Sim (tilt, drop-zone error model) with gripper 2's rubber-band plate patched in; six clips (nominal, then corners); two views; captions
# carry "simulated, uncalibrated contact", the case and the outcome. Gripper 1's design.py and station.py are imported read only.
"""Slow-motion MuJoCo video of the fallback gripper (gripper 1 with the rubber-band plate) picking a brick up at its station and placing it (#249).

    .venv/bin/python clean_results/gripper-allround-2/g2_sim_video.py [--list]

Clips: pickup nominal, placement on the stack nominal, on overhang 2 nominal, then a worst-corner pickup and two corner placements of the
error window (one seats, one fails) (29 mm along, 28 mm across, 5 deg yaw, 5 deg tilt). The outcome of each clip is whatever the sim gave, and is printed in its caption.
Writes gripper2-fallback-simulation.mp4. Simulated, uncalibrated contact; the CAD meshes are drawn, the sim collides with convex hulls of the same parts.
"""
import argparse
from pathlib import Path
import subprocess
import sys

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"gripper-allround"))
import design as D  # noqa: E402
import g2_mount as MT  # noqa: E402
D.plate_solid = lambda p: MT.plate_solid()          # gripper 2's plate, patched in before any mass property is computed
import g2_sim as G  # noqa: E402

HERE = Path(__file__).parent
FPS, RECORD_S = 30, .008
PANEL = (560, 500)
VIEWS = (("wide", 210, -14, None), ("close-up", 35, -12, .16))
FLIGHT = dict(unload_s=.8, creep=.02, creep_s=.3)
DRONE = dict(att=(.2, 4e-3))
CLIPS = [  # (title, where, task, (dx, dy, yaw, roll, pitch))
    ("Pickup at the station, nominal (no error)", "station", "pickup", (0., 0., 0., 0., 0.)),
    ("Placement on the stack, nominal", "stack", "place", (0., 0., 0., 0., 0.)),
    ("Placement on overhang 2, nominal", "overhang2", "place", (0., 0., 0., 0., 0.)),
    ("Pickup, worst corner of the error radius (25 mm off, 5 deg yaw, 4.5 deg tilt)", "station", "pickup", (18., -17., 5., 3.2, 3.2)),
    ("Placement on overhang 1, near a corner of the drop window (24 along, 20 across, 5 deg yaw, 4.5 deg tilt)", "overhang1", "place", (-24., 20., 5., 3.2, 3.2)),
    ("Placement on overhang 1, the corner that FAILS (26 along, 25 across, 5 deg yaw, 4.5 deg tilt)", "overhang1", "place", (26., -25., 5., 3.2, 3.2)),
]


class Rec(G.Sim):
    def _step(self, frames, i, phase):
        mujoco.mj_step(self.m, self.d)
        if frames is not None and i % max(1, round(RECORD_S/self.m.opt.timestep)) == 0:
            frames.append((phase, self.d.qpos.copy()))


def prepare(s):
    for g in range(s.m.ngeom):
        name = s.m.geom(g).name
        if name.startswith("static_"):
            s.m.geom_rgba[g] = .62, .64, .68, 1
        elif name.startswith("lever"):
            s.m.geom_group[g] = 2; s.m.geom_rgba[g] = .25, .65, .35, 1
    s.m.vis.headlight.ambient[:] = .4


def font(size):
    for f in ("/System/Library/Fonts/Helvetica.ttc", "/System/Library/Fonts/Supplemental/Arial.ttf"):
        try:
            return ImageFont.truetype(f, size)
        except OSError:
            pass
    return ImageFont.load_default()


def label(img, text, size, xy):
    ImageDraw.Draw(img).text(xy, text, fill=(255, 255, 255), font=font(size), stroke_width=2, stroke_fill=(0, 0, 0))


CAPTION = {"hold": "Carrying the brick, arms locked shut by its weight", "descend": "Lowering the brick onto the seat", "settle": "Touched down: a gentle shake settles it",
           "lift": "Lifting to retry", "unload": "Sinking with the empty drone's thrust: weight off, nuts open the arms",
           "climb": "Climbing away", "land": "Drone descends into the station", "back off": "Caught on the ledges: backing off to try again", "rest": "Landed, motors off"}


def render(s, frames, title, outcome):
    r = mujoco.Renderer(s.m, PANEL[1], PANEL[0]); opt = mujoco.MjvOption(); opt.geomgroup[:] = 0; opt.geomgroup[0] = opt.geomgroup[2] = 1
    cam = mujoco.MjvCamera(); out = []
    for k, (phase, q) in enumerate(frames):
        s.d.qpos[:] = q; mujoco.mj_forward(s.m, s.d)
        drone = s.d.qpos[s.q:s.q+3].copy(); arms = np.degrees(s.d.qpos[s.arms]); tiles = []
        for name, az, el, dist in VIEWS:
            cam.lookat[:] = drone + [0, 0, (s.p.pin_z - 12)*G.MM if dist else -.03]; cam.azimuth, cam.elevation = az, el
            cam.distance = dist or (.5 if s.where == "station" else .42)
            r.update_scene(s.d, cam, opt); t = Image.fromarray(r.render().copy()); label(t, name, 16, (10, 8)); tiles.append(t)
        img = Image.new("RGB", (PANEL[0]*2, PANEL[1] + 96), (20, 22, 26))
        for j, t in enumerate(tiles):
            img.paste(t, (j*PANEL[0], 0))
        cap = CAPTION.get(phase, phase) if s.where != "station" or phase != "climb" else "Climbing: the brick's weight keeps the arms locked shut"
        label(img, title, 18, (12, PANEL[1] + 6)); label(img, f"{cap}      arms {int(round(arms[0])):3d} / {int(round(arms[1])):3d} deg", 20, (12, PANEL[1] + 34))
        label(img, f"SIMULATED, UNCALIBRATED CONTACT, about 4x slow motion.  Outcome of this run: {outcome}", 16, (12, PANEL[1] + 66))
        out.append(np.asarray(img))
    return out


def run(clip):
    title, where, task, (dx, dy, yaw, roll, pitch) = clip
    s = Rec(where=where, friction=.35, drone=G.Drone(**DRONE), looks=True); prepare(s); frames = []
    if task == "pickup":
        r = s.pickup(dx, dy, yaw, frames=frames, roll=roll, pitch=pitch); outcome = "picked up, brick hangs right" if r["ok"] else "FAILED to pick up"
    else:
        r = s.place(dx, dy, yaw, fl=G.Flight(**FLIGHT), frames=frames, roll=roll, pitch=pitch)
        outcome = f"{r['outcome']} (seat error {r['err_mm']} mm, {r['angle_deg']} deg)"
    return s, frames, title, outcome, r


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--list", action="store_true"); a = ap.parse_args(); clips = []
    for c in CLIPS:
        s, frames, title, outcome, r = run(c); print(title, "->", outcome, len(frames), "frames", flush=True)
        if not a.list:
            clips.append(render(s, frames, title, outcome))
    if not a.list:
        out = HERE/"gripper2-fallback-simulation.mp4"; h, w = clips[0][0].shape[:2]
        p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "24", str(out)], stdin=subprocess.PIPE)
        for clip in clips:
            for f in clip + [clip[-1]]*FPS:
                p.stdin.write(f.tobytes())
        p.stdin.close(); p.wait(); print(out, sum(len(c) + FPS for c in clips)/FPS, "s")
