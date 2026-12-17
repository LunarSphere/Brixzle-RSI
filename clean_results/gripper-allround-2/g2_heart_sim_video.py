# From clean_results/gripper-allround-2/g2_sim_video.py (this branch, itself from gripper 1's make_video.py @ c6a0d10): prepare, font, label, render and the ffmpeg pipe.
# Changed: the heart-cam gripper 2 (g2_plunger.PlungerSim with the heart track, configured as in results/heart-confirm-9810.json), a third panel that draws the track follower and the
# plunger's retraction, and the clips are picked from that run's samples (so the failing one is a sample the run really failed).
"""Slow-motion MuJoCo video of the heart-cam gripper 2 picking a brick up at the station and placing it (#249).

    .venv/bin/python clean_results/gripper-allround-2/g2_heart_sim_video.py [--list]

Clips: pickup nominal, placement on the stack and on overhang 2 nominal, then the pickup and the overhang-1 placement of seed 9810 that lie farthest from nominal and
succeeded, and an overhang-1 placement of that run that failed. Each clip is run again here and its outcome is the one the sim gives now (compared with the run's row).
Writes gripper2-heart-simulation.mp4. Simulated, uncalibrated contact. The plunger's ball and rod are not bodies in the sim (the sink is read from the drone's height); the
follower in the heart track is modelled (g2_heart.py) and drawn in the third panel; the cam that drives the arms is an ideal servo (see ITERATIONS.md).
"""
import argparse
import json
import math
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
import g2_heart as H  # noqa: E402
import g2_plunger as P  # noqa: E402
import g2_plunger_eval as EV  # noqa: E402
import g2_sim as G  # noqa: E402
import g2_heart_assembly_video as V  # noqa: E402
import g2_latch_cad as L  # noqa: E402
from brixzle.engine.sim.scene import _mesh  # noqa: E402
import xml.etree.ElementTree as ET  # noqa: E402
from scipy.spatial.transform import Rotation as R  # noqa: E402
from g2_tabs import Flight  # noqa: E402

HERE = Path(__file__).parent
RES = HERE/"results"/"stock-springs-open7-9810.json"          # the run with the stock Lee springs (toggle CI 008C 05, return CI 008C 07), no steel nuts, the opening drive to 11 deg; run this script with G2_NUT_G=0 so the sim here has no nuts either
FPS, RECORD_S = 30, .008
PANEL = (440, 500); TRK = 260
VIEWS = (("wide", 210, -14, None), ("close-up", 35, -12, .16), ("latch, from +y", 270, -10, .13))


_OVERLAY = []


def overlay_parts():
    """The CAD of gripper 2 (arms with tabs, lobe rods, spine with a wall, yoke, rocker, strip, heart plate, plunger) in the drone frame, built once."""
    if not _OVERLAY:
        _OVERLAY.extend((g, n, m, c) for g, n, m, c in V.solids())
    return _OVERLAY


class Rec(P.PlungerSim):
    def _bodies(self, asset, world):
        """The sim's own bodies, then the CAD parts as visual-only mocap bodies (no mass, no contact): drawn in place of gripper 1's visuals, moved at render time."""
        super()._bodies(asset, world)
        for i, (g, n, mesh, rgba) in enumerate(overlay_parts()):
            if n == "return spring":
                continue
            _mesh(asset, f"g2v{i}", mesh.vertices, mesh.faces)
            b = ET.SubElement(world, "body", name=f"g2v{i}", mocap="true", pos="0 0 0")
            ET.SubElement(b, "geom", type="mesh", mesh=f"g2v{i}", rgba=" ".join(map(str, rgba)), mass="0", group="2", contype="0", conaffinity="0")

    def _step(self, frames, i, phase):
        P.PlungerSim._step(self, None, i, phase)
        if frames is not None and i % max(1, round(RECORD_S/self.m.opt.timestep)) == 0:
            frames.append((phase, self.d.qpos.copy(), (self.hf.p.copy(), self.r_now(), bool(self.cmd), self.sink_rel())))


def build(where, latched, cfg):
    pcfg = {k: v for k, v in cfg.items() if k != "station_down"}
    kw = dict(station=G.S.StationParams(down=cfg.get("station_down", -8.))) if where == "station" else {}
    s = Rec(P.Plunger(start_latched=latched, **pcfg), where=where, drone=G.Drone(**EV.DRONE), looks=True, **kw)
    EV.reset(s, latched)
    for g in range(s.m.ngeom):
        name = s.m.geom(g).name
        if name.startswith("static_"):
            s.m.geom_rgba[g] = .62, .64, .68, 1
        elif name.startswith("lever"):
            s.m.geom_group[g] = 2; s.m.geom_rgba[g] = .25, .65, .35, 1
    for g in range(s.m.ngeom):                         # gripper 1's own visual meshes (group 2, "see_frame_*", "see_P_*", "see_M_*") give way to the CAD of gripper 2
        mesh = s.m.geom_dataid[g]
        if s.m.geom_group[g] == 2 and mesh >= 0 and any(s.m.mesh(mesh).name.startswith(f"see_{b}_") for b in ("frame", "P", "M")):
            s.m.geom_rgba[g, 3] = 0.
    s.m.vis.headlight.ambient[:] = .4
    return s


def pose_overlay(s, rr):
    """Put the CAD parts where the sim's drone, arms and plunger are: the drone's pose, the arms' hinge angles, the plunger's retraction rr (mm)."""
    m, d = s.m, s.d; pos = d.qpos[s.q:s.q+3].copy(); rd = R.from_quat(np.roll(d.qpos[s.q+3:s.q+7], -1))
    ang = {"P": float(d.qpos[s.arms[0]]), "M": -float(d.qpos[s.arms[1]])}
    cx = np.array([0., 0., V.PIN_Z*1e-3]); piv = np.array([(L.PIV[0] - V.XC)*1e-3, 0., (L.PIV[1] + V.PIN_Z)*1e-3]); phi = L.phi_of_r(rr)
    for i, (g, n, mesh, rgba) in enumerate(overlay_parts()):
        if n == "return spring":
            continue
        mid = m.body(f"g2v{i}").mocapid[0]; rot, c, sh = R.identity(), np.zeros(3), np.zeros(3)
        if g in ("P", "M"):
            rot, c = R.from_rotvec([ang[g], 0, 0]), cx
        elif n in ("yoke", "plunger rod", "tip ball"):
            sh = np.array([0., 0., rr*1e-3])
        elif n in ("rocker", "TPU strip"):
            rot, c = R.from_rotvec([0, math.radians(phi), 0]), piv
        loc = c - rot.apply(c) + sh
        d.mocap_pos[mid] = pos + rd.apply(loc); d.mocap_quat[mid] = np.roll((rd*rot).as_quat(), 1)


def font(size):
    for f in ("/System/Library/Fonts/Helvetica.ttc", "/System/Library/Fonts/Supplemental/Arial.ttf"):
        try:
            return ImageFont.truetype(f, size)
        except OSError:
            pass
    return ImageFont.load_default()


def label(img, text, size, xy):
    ImageDraw.Draw(img).text(xy, text, fill=(255, 255, 255), font=font(size), stroke_width=2, stroke_fill=(0, 0, 0))


CAPTION = {"hold": "Carrying the brick, arms locked shut", "descend": "Lowering the brick onto the seat", "settle": "Touched down: a gentle shake settles it",
           "lift": "Lifting to retry", "unload": "Sinking with the empty drone's thrust: the second press opens the arms",
           "climb": "Climbing away", "land": "Drone descends into the station", "back off": "Caught on the ledges: backing off to try again", "rest": "Landed, motors off"}


def track_panel(trail, r, latched_cmd, t):
    """The heart track (w across, s along the arc) with the follower and its last positions, and the plunger's retraction gauge."""
    import g2_latch_cad as C
    img = Image.new("RGB", (TRK, PANEL[1]), (30, 33, 38)); dr = ImageDraw.Draw(img); k = 24.; ox, oy = 70, PANEL[1] - 60
    px = lambda w, s: (ox + (w - t.xLo)*k, oy - s*k)
    zones, F = C.track_regions(t)
    for g in (F.geoms if hasattr(F, "geoms") else [F]):
        dr.polygon([px(*c) for c in g.exterior.coords], fill=(78, 84, 96))
        for h in g.interiors:
            dr.polygon([px(*c) for c in h.coords], fill=(30, 33, 38))
    for (w0, s0), (w1, s1) in zip(trail, trail[1:]):
        dr.line([px(w0, s0), px(w1, s1)], fill=(255, 160, 40), width=2)
    w, s = trail[-1]; x, y = px(w, s); dr.ellipse((x - 5, y - 5, x + 5, y + 5), fill=(255, 90, 30))
    dr.text((8, 8), "heart track (tip centre)", fill=(255, 255, 255), font=font(14)); dr.text((8, 28), "ARMS COMMANDED CLOSED" if latched_cmd else "ARMS COMMANDED OPEN", fill=(120, 220, 140) if latched_cmd else (240, 200, 90), font=font(13))
    gx = TRK - 50; dr.rectangle((gx, oy - 3.2*30, gx + 16, oy), outline=(200, 200, 200))
    for val, name in ((H.L_REST, "pocket"), (H.B_STROKE, "stop"), (0.3, "close"), (2.1, "open")):
        yy = oy - val*30; dr.line((gx - 4, yy, gx + 20, yy), fill=(150, 150, 160)); dr.text((gx - 44, yy - 7), name, fill=(170, 170, 180), font=font(11))
    dr.rectangle((gx + 2, oy - max(r, 0)*30, gx + 14, oy), fill=(255, 90, 30)); dr.text((gx - 6, oy + 6), f"r {r:.2f}", fill=(255, 255, 255), font=font(13))
    return img


def render(s, frames, title, outcome, t):
    r = mujoco.Renderer(s.m, PANEL[1], PANEL[0]); opt = mujoco.MjvOption(); opt.geomgroup[:] = 0; opt.geomgroup[0] = opt.geomgroup[2] = 1
    cam = mujoco.MjvCamera(); out = []; trail = []
    for k, (phase, q, (hp, rr, cmd, sink)) in enumerate(frames):
        s.d.qpos[:] = q; pose_overlay(s, rr); mujoco.mj_forward(s.m, s.d); trail.append((float(hp[0]), float(hp[1]))); trail = trail[-60:]
        drone = s.d.qpos[s.q:s.q+3].copy(); arms = np.degrees(s.d.qpos[s.arms]); tiles = []
        for name, az, el, dist in VIEWS:
            cam.lookat[:] = drone + [0, 0, (s.p.pin_z - 12)*G.MM if dist else -.03]; cam.azimuth, cam.elevation = az, el
            if name.startswith("latch"):                                          # the latch hangs on the +y side, centred 15 mm along, 12 across, 44 under the motor plane
                cam.lookat[:] = drone + R.from_quat(np.roll(s.d.qpos[s.q+3:s.q+7], -1)).apply([.015, .012, -.044])
            cam.distance = dist or (.5 if s.where == "station" else .42)
            r.update_scene(s.d, cam, opt); tl = Image.fromarray(r.render().copy()); label(tl, name, 16, (10, 8)); tiles.append(tl)
        tiles.append(track_panel(trail, rr, cmd, t))
        img = Image.new("RGB", (PANEL[0]*3 + TRK, PANEL[1] + 96), (20, 22, 26)); x = 0
        for tl in tiles:
            img.paste(tl, (x, 0)); x += tl.width
        cap = CAPTION.get(phase, phase)
        label(img, title, 18, (12, PANEL[1] + 6)); label(img, f"{cap}      arms {int(round(arms[0])):3d} / {int(round(arms[1])):3d} deg      sink {sink:4.1f} mm", 20, (12, PANEL[1] + 34))
        label(img, f"SIMULATED, UNCALIBRATED CONTACT, about 4x slow motion.  Outcome of this run: {outcome}", 16, (12, PANEL[1] + 66))
        out.append(np.asarray(img))
    return out


def pick(rows):
    far = lambda r: math.hypot(r["sample"][0], r["sample"][1])
    pk = max((r for r in rows if r["task"] == "pickup" and r["ok"]), key=far)
    ok1 = max((r for r in rows if r["where"] == "overhang1" and r["ok"]), key=far)
    bad1 = next(r for r in rows if r["where"] == "overhang1" and not r["ok"])
    return pk, ok1, bad1


def clips():
    res = json.loads(RES.read_text()); rows = res["rows"]; pk, ok1, bad1 = pick(rows); z = [0., 0., 0., 0., 0., 0.]
    d = lambda r: f"{r['sample'][0]:.0f} along / {r['sample'][1]:.0f} across, yaw {r['sample'][2]:.1f}, tilt {math.hypot(r['sample'][4], r['sample'][5]):.1f} deg"
    return res, [
        ("Pickup at the station, nominal (no error)", "station", "pickup", z, None),
        ("Placement on the stack, nominal", "stack", "place", z, None),
        ("Placement on overhang 2, nominal", "overhang2", "place", z, None),
        (f"Pickup, a far sample of seed 9810 ({d(pk)})", "station", "pickup", pk["sample"], pk),
        (f"Placement on overhang 1, a far sample of seed 9810 that seats ({d(ok1)})", "overhang1", "place", ok1["sample"], ok1),
        (f"Placement on overhang 1, a sample of seed 9810 that FAILED ({d(bad1)})", "overhang1", "place", bad1["sample"], bad1),
    ]


def run(res, clip):
    title, where, task, smp, row = clip; cfg = res["plunger"]; fl = {k: v for k, v in res["flight"].items() if not k.startswith("pickup_")}
    s = build(where, task == "place", cfg); frames = []
    if task == "pickup":
        r = P.station_pickup(s, *smp[:3], roll=smp[4], pitch=smp[5], frames=frames, creep=res["flight"].get("pickup_creep", 0.), creep_s=res["flight"].get("pickup_creep_s", 0.))
        outcome = "picked up, brick hangs right" if r["ok"] else "FAILED to pick up"; ok = bool(r["ok"])
    else:
        r = s.place(*smp[:3], fl=Flight(**fl), frames=frames, roll=smp[4], pitch=smp[5]); ok = r["outcome"] == "seated" and r["released"]
        outcome = f"{r['outcome']}{'' if r['released'] else ' (not released)'} (seat error {r['err_mm']} mm, {r['angle_deg']} deg)"
    same = "" if row is None else ("  [same as the run's row]" if ok == bool(row["ok"]) else "  [DIFFERS from the run's row]")
    return s, frames, title, outcome + same, ok


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--list", action="store_true"); a = ap.parse_args(); res, cl = clips(); out_clips = []
    t = H.Track(**res["plunger"]["heart_track"])
    for c in cl:
        s, frames, title, outcome, ok = run(res, c); print(title, "->", outcome, len(frames), "frames", flush=True)
        if not a.list:
            stride = math.ceil(len(frames)/650)                                   # a long clip (the arms hang for seconds) is played faster, and says so
            out_clips.append(render(s, frames[::stride], title + (f"  [played {stride}x faster]" if stride > 1 else ""), outcome, t))
    if not a.list:
        out = HERE/"gripper2-heart-simulation.mp4"; h, w = out_clips[0][0].shape[:2]
        p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "24", str(out)], stdin=subprocess.PIPE)
        for clip in out_clips:
            for f in clip + [clip[-1]]*FPS:
                p.stdin.write(f.tobytes())
        p.stdin.close(); p.wait(); print(out, sum(len(c) + FPS for c in out_clips)/FPS, "s")
