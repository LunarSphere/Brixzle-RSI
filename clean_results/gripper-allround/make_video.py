"""Slow-motion MuJoCo video of the assembled gripper closing and opening (#249).

    uv run python clean_results/gripper-allround/make_video.py

Three clips, each in three views (wide, close-up, end-on):
1. the empty gripper, arms shut by hand, then let go: the nuts in the tails swing the arms open;
2. a pickup: the station's see-saws close the arms under the brick's wings, and the brick's weight locks them;
3. a placement on overhang 2: the brick touches down, the gripper sinks a little, the arms open, it climbs away.

Writes gripper-demo.mp4 (about 4x slow motion). Simulated, uncalibrated contact: it shows the mechanism in the
sim's model, not a real gripper. The CAD meshes are drawn; the sim collides with convex hulls of the same parts.
"""
import math
from pathlib import Path
import subprocess

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import design as D
import sim as M

HERE = Path(__file__).parent
FPS, RECORD_S = 30, .008                  # one frame per 8 ms of simulated time: about 3.75x slow motion
PANEL = (480, 540)                        # width, height of one view
VIEWS = (("wide", 210, -14, None), ("close-up", 35, -12, .16), ("end-on: the arms swing in this plane", 0, -2, .2))


class Rec(M.Sim):
    """The sim, keeping a frame every RECORD_S instead of every 33 ms."""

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


def label(img, text, small, xy=(10, 8)):
    d = ImageDraw.Draw(img); d.text(xy, text, fill=(255, 255, 255), font=font(small), stroke_width=2, stroke_fill=(0, 0, 0))


def render(s, frames, caption, title):
    """Yield one composed RGB frame per recorded frame: three views, a title, a caption and the arms' angles."""
    r = mujoco.Renderer(s.m, PANEL[1], PANEL[0]); opt = mujoco.MjvOption(); opt.geomgroup[:] = 0; opt.geomgroup[0] = opt.geomgroup[2] = 1
    cam = mujoco.MjvCamera(); out = []
    for phase, q in frames:
        s.d.qpos[:] = q; mujoco.mj_forward(s.m, s.d)
        drone = s.d.qpos[s.q:s.q+3].copy(); arms = np.degrees(s.d.qpos[s.arms]); carrying = s.hangs()[0] < 6 and s.j < s.m.nbody
        tiles = []
        for name, az, el, dist in VIEWS:
            cam.lookat[:] = drone + [0, 0, (s.p.pin_z - 12)*M.MM if dist else -.03]; cam.azimuth, cam.elevation = az, el
            cam.distance = dist or (.5 if s.where == "station" else .42)
            r.update_scene(s.d, cam, opt); t = Image.fromarray(r.render().copy()); label(t, name, 16, (10, 8)); tiles.append(t)
        img = Image.new("RGB", (PANEL[0]*3, PANEL[1] + 70), (20, 22, 26))
        for k, t in enumerate(tiles):
            img.paste(t, (k*PANEL[0], 0))
        label(img, f"{title}   (simulated, about 4x slow motion)", 20, (12, PANEL[1] + 8))
        label(img, f"{caption(phase, arms, carrying)}      arms: {arms[0]:4.0f} deg / {arms[1]:4.0f} deg", 22, (12, PANEL[1] + 38))
        out.append(np.asarray(img))
    return out


def pickup_caption(phase, arms, carrying):
    if phase in ("land", "back off"):
        return "Drone descends into the station, arms open" if arms.max() > 25 else "Still settling: the see-saws push the tails up and the arms close"
    if phase == "rest":
        return "Landed on the ledges, arms shut"
    return "Climbing: the brick's weight keeps the arms locked shut" if carrying else "Climbing"


def place_caption(phase, arms, carrying):
    return {"hold": "Carrying the brick, arms locked shut by its weight", "descend": "Lowering the brick onto the seat",
            "settle": "Touched down: a gentle shake settles it", "lift": "Lifting to retry",
            "unload": "Gripper sinks 0.1 m/s: the weight comes off and the nuts swing the arms open",
            "climb": "Climbing away, arms open, brick stays seated"}[phase]


def empty_clip():
    """The gripper alone, arms shut by hand, then let go."""
    s = Rec(where="stack", looks=True); prepare(s); m, d = s.m, s.d; mujoco.mj_resetData(m, d)
    for k, b in enumerate(s.placed):
        M.activate(m, d, s.info, k, *M.F.seat_pose(M.B0, b))
    M.activate(m, d, s.info, s.j, [3000., 3000., 100.], [1, 0, 0, 0])                        # the brick, out of the way
    s.set_drone([0., 0., 600.], arm_deg=0.); o = d.qpos[s.q:s.q+7].copy(); frames = []; held = True
    for i in range(int(1.6/m.opt.timestep)):
        t = i*m.opt.timestep
        if t > .5:
            held = False
        for a in "PM":                                                                     # a hand holds them shut: a soft spring, then nothing
            j = m.joint(a); k = m.jnt_dofadr[j.id]
            d.qfrc_applied[k] = (-.004*d.qpos[m.jnt_qposadr[j.id]] - 1e-4*d.qvel[k]) if held else 0.
        r = s.pose()[1]
        d.xfrc_applied[s.b, :3] = 2000*(o[:3] - d.qpos[s.q:s.q+3]) - 12*d.qvel[s.v:s.v+3]
        d.xfrc_applied[s.b, 3:] = -20*r.as_rotvec() - .05*r.apply(d.qvel[s.v+3:s.v+6])
        s._step(frames, i, "held" if held else "free")
    cap = lambda phase, arms, carrying: "Shut by hand" if phase == "held" else "Let go: the nuts in the tails swing the arms open, no motor"
    return render(s, frames, cap, "1. Empty gripper")


def pickup_clip():
    s = Rec(where="station", looks=True); prepare(s); frames = []; r = s.pickup(18., -14., 4., frames=frames); assert r["ok"], r
    return render(s, frames, pickup_caption, "2. Pickup, arriving 23 mm and 4 deg off")


def place_clip():
    s = Rec(where="overhang2", looks=True); prepare(s); frames = []; r = s.place(9., -8., 3., frames=frames); assert r["outcome"] == "seated", r
    return render(s, frames, place_caption, "3. Placing on overhang 2, arriving 12 mm and 3 deg off")


if __name__ == "__main__":
    clips = [empty_clip(), pickup_clip(), place_clip()]
    out = HERE/"gripper-demo.mp4"; first = clips[0][0]; h, w = first.shape[:2]
    p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", str(FPS), "-i", "-",
                          "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "24", str(out)], stdin=subprocess.PIPE)
    for clip in clips:
        for f in clip + [clip[-1]]*FPS:                                                    # hold the last frame for a second
            p.stdin.write(f.tobytes())
    p.stdin.close(); p.wait(); print(out, sum(len(c) + FPS for c in clips)/FPS, "s")
