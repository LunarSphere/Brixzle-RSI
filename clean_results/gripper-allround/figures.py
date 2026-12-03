"""Figures, parts and the station's board template (#249): uv run python clean_results/gripper-allround/figures.py"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np
from shapely import affinity

import design as D
import sim as M
import station as S

HERE = Path(__file__).parent
P, SP = D.Params(), S.StationParams()


def camera(look, az, el, dist):
    c = mujoco.MjvCamera(); c.lookat[:] = look; c.azimuth, c.elevation, c.distance = az, el, dist; return c


def shot(s, r, cam, hide_static=False):
    o = mujoco.MjvOption(); o.geomgroup[:] = 0; o.geomgroup[0] = o.geomgroup[2] = 1
    r.update_scene(s.d, cam, o); r.scene.flags[mujoco.mjtRndFlag.mjRND_SKYBOX] = 0; return r.render().copy()


def assembly():
    s = M.Sim(where="stack", looks=True); m, d = s.m, s.d; mujoco.mj_resetData(m, d)
    c = np.array([0., 0., 900.]); M.activate(m, d, s.info, s.j, c, [1, 0, 0, 0]); s.set_drone(c + s.to_drone())
    for k in range(s.j):                                  # out of sight
        M.activate(m, d, s.info, k, [3000., 3000., 100.], [1, 0, 0, 0])
    m.geom_rgba[:, 3] = np.where((m.geom_bodyid == 0), 0., m.geom_rgba[:, 3]); r = mujoco.Renderer(m, 900, 1200)
    m.vis.headlight.ambient[:] = .45; m.vis.headlight.diffuse[:] = .6
    look = (c + s.to_drone())*1e-3 - [0, 0, .042]
    views = [("three-quarter view", (-50, -12, .23)), ("from below", (-140, 22, .24)), ("end view: locked under the wings", (0, -3, .22)), ("side view", (90, -3, .23))]
    fig, ax = plt.subplots(2, 2, figsize=(13, 9.8))
    for a, (t, v) in zip(ax.flat, views):
        im = shot(s, r, camera(look, *v)); im[im.sum(2) < 6] = 255; a.imshow(im); a.set_title(t, fontsize=12); a.axis("off")
    fig.suptitle("Weight-locked tongs on a Crazyflie 2.1 Brushless with prop guards, carrying 22-allround", fontsize=14)
    fig.tight_layout(); fig.savefig(HERE/"assembly.png", dpi=110); plt.close(fig)


def section():
    wing = D.wing_section(); full = wing.union(affinity.scale(wing, -1, 1, origin=(0, 0))); low = affinity.translate(wing, 0, -D.seat_drop(P))
    fig, ax = plt.subplots(1, 3, figsize=(15, 5.4))
    def put(a, g, **k):
        for q in getattr(g, "geoms", [g]):
            a.fill(*q.exterior.xy, **k)
            for h in q.interiors: a.fill(*h.xy, color="white")
    for a, deg, u, t in ((ax[0], 0, 0, "Carrying: the weight turns the fingers in"), (ax[1], P.open_deg, -4, "Brick seated, gripper 4 mm lower: the tails open the arms")):
        for k in (1, -1):
            put(a, affinity.scale(affinity.translate(wing, 0, 0), k, 1, origin=(0, 0)), color="#4c8fd0", alpha=.8)
            put(a, affinity.translate(affinity.scale(D.arm_polygon(P, deg), k, 1, origin=(0, 0)), 0, u), color="#d8403a", alpha=.85)
        put(a, affinity.translate(D.hub_profile(P), 0, P.zp + u), color="#f2a33c", alpha=.55)
        a.set_title(t, fontsize=11); a.set_aspect("equal"); a.set_xlim(-45, 45); a.set_ylim(42, 96); a.set_xlabel("y (mm)"); a.set_ylabel("z in the brick frame (mm)")
    th = np.arange(0, P.open_deg + .1, 1.); us = np.arange(-7, 6.1, .5)
    z = np.array([[any(affinity.translate(D.arm_polygon(P, float(t)), 0, u - .02).intersection(w).area > .02 for w in (wing, low)) for t in th] for u in us])
    ax[2].pcolormesh(th, us, z, cmap=matplotlib.colors.ListedColormap(["#e8f1e4", "#4c8fd0"]), shading="nearest")
    ax[2].axhline(0, color="k", lw=.8, ls=":"); ax[2].set_xlabel("arm angle (deg)"); ax[2].set_ylabel("gripper height above carrying height (mm)")
    ax[2].set_title("Blue: the finger would cut the wing.\nLocked at 0 mm, free about 2 mm lower", fontsize=11)
    fig.tight_layout(); fig.savefig(HERE/"mechanism.png", dpi=110); plt.close(fig)


def sequence():
    fig, ax = plt.subplots(2, 5, figsize=(18, 8.2))
    s = M.Sim(where="station", looks=True); fr = []; res = s.pickup(18., -14., 4., frames=fr); assert res["ok"], res
    land = [i for i, (p, _) in enumerate(fr) if p == "land"]; rest = [i for i, (p, _) in enumerate(fr) if p == "rest"]; up = [i for i, (p, _) in enumerate(fr) if p == "climb"]
    for g in range(s.m.ngeom):                            # the station is drawn from its collision pieces
        if s.m.geom(g).name.startswith("static_"): s.m.geom_rgba[g] = .62, .64, .68, 1
        if s.m.geom(g).name.startswith("lever"): s.m.geom_group[g] = 2; s.m.geom_rgba[g] = .25, .65, .35, 1
    r = mujoco.Renderer(s.m, 800, 900); look = np.array([65., 0, 75])*1e-3
    s.m.vis.headlight.ambient[:] = .4
    for a, i, t in zip(ax[0], (land[2], land[len(land)//2], rest[-1], up[6], up[-8]), ("arrives 23 mm and 4° off", "the ribs centre it", "stands on the ledges, arms shut", "takes the weight", "away")):
        s.d.qpos[:] = fr[i][1]; mujoco.mj_forward(s.m, s.d); a.imshow(shot(s, r, camera(look + [0, 0, .035], -25, -14, .62))); a.set_title("Pickup: " + t, fontsize=11); a.axis("off")
    s = M.Sim(where="overhang2", looks=True); fr = []; res = s.place(9., -8., 3., frames=fr); assert res["outcome"] == "seated", res
    ph = [p for p, _ in fr]; first = lambda n: ph.index(n); last = lambda n: len(ph) - 1 - ph[::-1].index(n)
    r = mujoco.Renderer(s.m, 800, 900); tp = np.array(M.F.seat_pose(M.B0, s.target)[0])*1e-3; s.m.vis.headlight.ambient[:] = .4
    for a, i, t in zip(ax[1], (first("descend"), last("descend") - 12, last("settle"), last("unload"), last("climb") - 14), ("12 mm and 3° off", "touches down", "shakes it home", "sinks, arms open", "climbs away")):
        s.d.qpos[:] = fr[i][1]; mujoco.mj_forward(s.m, s.d); a.imshow(shot(s, r, camera(tp + [0, 0, .05], -35, -12, .58))); a.set_title("Overhang 2: " + t, fontsize=11); a.axis("off")
    fig.suptitle("MuJoCo: simulated, uncalibrated contact", fontsize=12); fig.tight_layout(); fig.savefig(HERE/"sequence.png", dpi=90); plt.close(fig)


def board():
    """1:1 drilling and gluing template of the station's base board (SVG, mm)."""
    f = S.footprints(P, SP); b = np.array([q.bounds for _, q in f]); x0, y0 = b[:, :2].min(0) - 10; x1, y1 = b[:, 2:].max(0) + 10
    rows = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{x1-x0:.1f}mm" height="{y1-y0:.1f}mm" viewBox="0 0 {x1-x0:.1f} {y1-y0:.1f}">',
            f'<rect width="{x1-x0:.1f}" height="{y1-y0:.1f}" fill="none" stroke="black" stroke-width=".3"/>']
    for n, q in f:
        a, c, e, g = q.bounds
        rows += [f'<rect x="{a-x0:.2f}" y="{y1-g:.2f}" width="{e-a:.2f}" height="{g-c:.2f}" fill="none" stroke="black" stroke-width=".2"/>',
                 f'<text x="{(a+e)/2-x0:.1f}" y="{y1-(c+g)/2:.1f}" font-size="3.5" text-anchor="middle">{n}</text>']
    (HERE/"station"/"board-template.svg").write_text("\n".join(rows + ["</svg>"]))
    return round(x1 - x0), round(y1 - y0)


if __name__ == "__main__":
    import sys
    todo = sys.argv[1:] or ["parts", "section", "assembly", "sequence"]
    if "parts" in todo:
        D.export(P, HERE/"gripper"); S.export(P, SP, HERE/"station"); print("board", board())
    for n in ("section", "assembly", "sequence"):
        if n in todo: globals()[n]()
