"""Figure of the heart-cam latch module (x, z in the pin frame, a side view from +y) and of the track in its (w, s) frame. Run: .venv/bin/python clean_results/gripper-allround-2/g2_latch_figure.py"""
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import g2_latch_cad as C  # noqa: E402
import g2_heart as H  # noqa: E402


def draw(poly, ax, **kw):
    geoms = poly.geoms if hasattr(poly, "geoms") else [poly]
    for g in geoms:
        ax.fill(*g.exterior.xy, **kw)
        for h in g.interiors:
            ax.fill(*h.xy, color="white")


def main(out=Path(__file__).parent/"results"/"latch"/"g2_latch_layout.png"):
    fig, axs = plt.subplots(1, 3, figsize=(15, 6.5), gridspec_kw={"width_ratios": [1.15, 1, 0.8]})
    ax = axs[0]; ax.set_title("Side view (x, z, pin frame, mm): rocker at r = 0 (blue) and r = 3 (red)")
    draw(C.rocker_polygon(0.0), ax, color="tab:blue", alpha=.5); draw(C.rocker_polygon(C.phi_of_r(3.0)), ax, color="tab:red", alpha=.35)
    draw(C.strip_polygon(0.0), ax, color="tab:cyan", alpha=.9); draw(C.strip_polygon(C.phi_of_r(3.0)), ax, color="tab:orange", alpha=.9)
    zones, F = C.track_regions(); plate = C.to_xz(C.Polygon(F.convex_hull.buffer(2.6, join_style=1).exterior)); draw(plate, ax, color="0.8", alpha=.7)
    for z, d in [zones["left"], zones["top"], *zones["ramp"]]:
        draw(C.to_xz(z.geoms[0] if hasattr(z, "geoms") else z), ax, color="0.4", alpha=.5)
    for q in (C.polar(C.POST_W, C.POST_S[0]), C.polar(C.POST_W, C.POST_S[1])):
        ax.add_patch(plt.Circle(q, 1.0, color="k"))
    ax.plot(*C.PIV, "k+", ms=12); ax.axvline(C.XR, color="g", lw=1, ls=":"); ax.text(C.XR + .3, -38, "plunger x = 22", color="g", rotation=90, va="bottom"); ax.set_ylim(-40, 2)
    ax.set_aspect("equal"); ax.set_xlabel("x (mm)"); ax.set_ylabel("z (mm)"); ax.grid(alpha=.3)
    ax = axs[1]; ax.set_title("The track (w across, s along the arc, mm)")
    t = H.Track(); zones, F = C.track_regions(t)
    draw(F, ax, color="0.85")
    for z, d in [zones["left"], zones["top"], *zones["ramp"]]:
        for g in (z.geoms if hasattr(z, "geoms") else [z]):
            draw(g, ax, color=plt.cm.Blues(0.25 + d/2.2), alpha=.6)
    ax.set_aspect("equal"); ax.set_xlabel("w (mm)"); ax.set_ylabel("s (mm)"); ax.grid(alpha=.3)
    ax = axs[2]; ax.set_title("Yoke, y-z at x = 22 (slots round the lobe rods)")
    h = C.slot_height(); lt = C.lobe_travel(); y0, y1 = C.lobe_y_range(); zc = lt["z_open"] - 1.0 - C.R_CLOSE + h/2
    ym = -y0 + 2.2
    ax.add_patch(plt.Rectangle((-ym, zc - h/2 - 1), 2*ym, h + 2, color="tab:green", alpha=.4))
    for sg in (-1, 1):
        a, b = sorted((sg*(y0 - 1.2), sg*(y1 + 1.2))); ax.add_patch(plt.Rectangle((a, zc - h/2), b - a, h, color="white"))
        for th in np.linspace(0, 30, 7):
            y, z = C.D._r(-C.LOBE_Y, C.LOBE_Z, th); ax.add_patch(plt.Circle((sg*y, z), 1.0, fill=False, color="tab:red", alpha=.6))
    ax.add_patch(plt.Circle((0, zc), 1.0, color="k")); ax.set_xlim(-ym - 1, ym + 1); ax.set_ylim(zc - h/2 - 3.5, zc + h/2 + 3.5); ax.set_aspect("equal"); ax.set_xlabel("y (mm)"); ax.set_ylabel("z at r = 0 (mm)"); ax.grid(alpha=.3)
    out.parent.mkdir(parents=True, exist_ok=True); fig.tight_layout(); fig.savefig(out, dpi=110); return out


if __name__ == "__main__":
    print(main())
