"""The clean_results figure, drop videos and STL for a drop-zone champion (issue #247).

The figure puts the module's front view beside its overhang maps: a nominal row (11.2 mm, level)
and a worst-corner row (40 mm, 5 deg tilt, 5 deg yaw), with one column each for the stack and
overhangs 1-3, drawn from the grid's own cells. Five drops are picked inside the 16 mm disc, one on
the stack at nominal, one on each overhang at the corner, and a jam if the maps have one; each is
dropped again with recording on and written as ``<name>-drop-K.mp4``, and numbered on the maps.

All outcomes are simulated, uncalibrated contact.

    uv run python clean_results/scripts/champion_figure.py \\
        runs/rsi/radius-scratch-5/iter-14:gradeheel_web clean_results/24-gradeheel_web gradeheel_web
"""
import gzip
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.collections import PolyCollection  # noqa: E402
from matplotlib.patches import Circle, Patch, Rectangle  # noqa: E402

LABEL = "simulated, uncalibrated contact"
PLACEMENTS = ("full", "corbel_reach", "corbel_reach2", "corbel_reach3")
NAMES = {"full": "stack", "corbel_reach": "overhang 1", "corbel_reach2": "overhang 2", "corbel_reach3": "overhang 3"}
RELEASES = {"nominal": "nominal (11.2 mm, level)", "corner": "worst corner (40 mm, 5° tilt, 5° yaw)"}
DISC_MM = 16.0
RINGS_MM = (16, 28, 40)
COLOURS = {"seated": "#1a9e3a", "jammed": "#d94040", "wrong_valley": "#f0a500", "fell": "#6b6b6b", "other": "#b0b0b0"}
SLOTS = (("full", "nominal"), ("corbel_reach", "corner"), ("corbel_reach2", "corner"), ("corbel_reach3", "corner"))


def _in_disc(r):
    return r["x_mm"] ** 2 + r["y_mm"] ** 2 <= DISC_MM ** 2


def pick_drops(rows, seed=0):
    """Five drops inside the 16 mm disc (seeded): the stack at nominal, each overhang at the corner,
    then a jammed drop from any map, or, without one, overhang 1 at nominal. Numbered 1..5."""
    rng = np.random.default_rng(seed)
    pool = sorted((r for r in rows if _in_disc(r)),
                  key=lambda r: (r["release"], r["slice"], r["x_mm"], r["y_mm"], r["outcome"]))
    picks, used = [], set()

    def take(cands):
        cands = [r for r in cands if id(r) not in used]
        if not cands:
            return
        r = cands[int(rng.integers(len(cands)))]
        used.add(id(r))
        picks.append(r)

    for pl, release in SLOTS:
        take([r for r in pool if r["slice"] == pl and r["release"] == release])
    jams = [r for r in pool if r["outcome"] == "jammed"]
    take(jams or [r for r in pool if r["slice"] == "corbel_reach" and r["release"] == "nominal"])
    return [{"k": k, "slice": r["slice"], "release": r["release"], "edge_case": r["edge_case"],
             "x_mm": float(r["x_mm"]), "y_mm": float(r["y_mm"]), "outcome": r["outcome"], "sample": r["sample"]}
            for k, r in enumerate(picks, start=1)]


def _maps(grid):
    return {"nominal": grid["placements"], "corner": grid["corner"]["placements"]}


def panel_titles(grid):
    return {(rel, pl): f"{NAMES[pl]} · Z16 {m[pl]['rings']['16']['Z']:+.3f}"
            for rel, maps in _maps(grid).items() for pl in PLACEMENTS for m in [maps]}


def _front(ax, front):
    if front is None:
        ax.axis("off")
        return
    base = np.array([0.62, 0.71, 0.84])
    colours = np.clip(base[None, :] * (0.45 + 0.55 * front["shade"][:, None]), 0, 1)
    ax.add_collection(PolyCollection(front["polys"], facecolors=colours, edgecolors=colours, linewidths=0.2))
    (x0, x1), (y0, y1) = front["extent"]
    pad = 0.05 * max(x1 - x0, y1 - y0)
    ax.set_xlim(x0 - pad, x1 + pad)
    ax.set_ylim(y0 - pad, y1 + pad)
    ax.set_aspect("equal")
    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Z (mm)")
    ax.set_title(f"front (X-Z), {x1 - x0:.1f} x {y1 - y0:.1f} mm", fontsize=11)


def _map(ax, cells, title, picks):
    for c in sorted(cells, key=lambda c: -c["size_mm"]):
        h = c["size_mm"] / 2
        ax.add_patch(Rectangle((c["x_mm"] - h, c["y_mm"] - h), c["size_mm"], c["size_mm"],
                               facecolor=COLOURS.get(c["outcome"], COLOURS["other"]), edgecolor="white", linewidth=0.2))
    for r in RINGS_MM:
        ax.add_patch(Circle((0, 0), r, fill=False, color="black", linewidth=0.8 if r == DISC_MM else 0.5,
                            linestyle="-" if r == DISC_MM else ":"))
    ax.plot([0], [0], "+", color="black", markersize=8)
    for p in picks:
        ax.annotate(str(p["k"]), (p["x_mm"], p["y_mm"]), ha="center", va="center", fontsize=7, fontweight="bold",
                    bbox={"boxstyle": "circle,pad=0.15", "facecolor": "white", "edgecolor": "black", "linewidth": 0.8})
    ax.set_xlim(-44, 44)
    ax.set_ylim(-44, 44)
    ax.set_aspect("equal")
    ax.tick_params(labelsize=7)
    ax.set_title(title, fontsize=9)


def figure(grid, front, title, mass_g, picks, out):
    """The module's front view beside the 2 x 4 overhang maps; returns ``out``."""
    fig = plt.figure(figsize=(22, 9.5), facecolor="white")
    gs = fig.add_gridspec(2, 5, width_ratios=[1.6, 1, 1, 1, 1], left=0.04, right=0.99, top=0.84, bottom=0.08,
                          wspace=0.22, hspace=0.32)
    _front(fig.add_subplot(gs[:, 0]), front)
    fig.text(0.04, 0.95, "Module render", fontsize=20, fontweight="bold")
    fig.text(0.04, 0.905, f"{title} · {mass_g:.1f} g", fontsize=12, color="#444")
    titles = panel_titles(grid)
    for i, (rel, maps) in enumerate(_maps(grid).items()):
        for j, pl in enumerate(PLACEMENTS):
            ax = fig.add_subplot(gs[i, j + 1])
            _map(ax, maps[pl].get("cells", []), titles[(rel, pl)],
                 [p for p in picks if p["slice"] == pl and p["release"] == rel])
            if j == 0:
                ax.set_ylabel(f"{RELEASES[rel]}\ny error (mm, across)", fontsize=9)
            if i == 1:
                ax.set_xlabel("x error (mm, along the brick)", fontsize=8)
    fig.text(0.355, 0.95, "Overhang maps", fontsize=20, fontweight="bold")
    fig.text(0.355, 0.905, f"{LABEL} · Z {grid['z']:+.3f} (nominal {grid['z_nominal']:+.3f} / corner "
             f"{grid['z_corner']:+.3f}) · rings at 16, 28 and 40 mm; Z counts the 16 mm disc",
             fontsize=12, color="#444")
    fig.legend(handles=[Patch(color=v, label=k.replace("_", " ")) for k, v in COLOURS.items() if k != "other"],
               loc="lower center", ncol=4, frameon=False, bbox_to_anchor=(0.62, 0.0))
    fig.savefig(out, dpi=110)
    plt.close(fig)
    return Path(out)


def record(family, p, pick, out):
    """Drop a picked pose again with recording on; returns the rerun's outcome."""
    from brixzle.engine import radius as RA
    from brixzle.engine.sim import trials as T
    from brixzle.tools import videos as VD

    cfg = RA._ideal_cfg()
    rig = T.DropRig(family, p, cfg, course=pick["edge_case"], record=True, record_fps=VD.RECORD_FPS)
    row = rig.drop(pick["sample"], trace=False)
    s = pick["sample"]
    text = (f"drop {pick['k']}: {NAMES[pick['slice']]}, {pick['release']}; x {pick['x_mm']:+.1f} mm, "
            f"y {pick['y_mm']:+.1f} mm, {s['clear']:.1f} mm up, pitch {s['pitch']:+.1f}, yaw {s['yaw']:+.1f} deg "
            f"-> {row['outcome']} ({LABEL})")
    images = VD.render_frames(rig.model, row["frames"], text=text)
    images += [images[-1]] * int(VD.HOLD_S * VD.FPS)
    VD.write_video(images, out, fps=VD.FPS)
    return row["outcome"]


def main(spec, out_dir, name):
    from brixzle.tools import core as TC
    from brixzle.tools import render as RD
    from brixzle.tools import videos as VD

    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    grid_dir = Path(spec.split(":")[0]) / "measured" / "grid"
    grid = json.loads((grid_dir / "grid.json").read_text())
    rows = [{**r, "release": "nominal"} for r in json.load(gzip.open(grid_dir / "drops.json.gz"))]
    rows += [{**r, "release": "corner"} for r in json.load(gzip.open(grid_dir / "drops-corner.json.gz"))]
    fam = TC.load(spec)
    p = fam.defaults
    front = next(q for q in RD.ortho_panels(fam, p) if q["view"] == "front")
    from brixzle.tools import check_family as CK

    root, module = spec.split(":")
    rep = CK.check(root, module)
    mass_g = sum(float(v["mass_g"]) for v in rep["parts"].values())
    picks = pick_drops(rows)
    for pick in picks:
        pick["rerun"] = record(fam, p, pick, out_dir / f"{name}-drop-{pick['k']}.mp4")
    figure(grid, front, f"{name} {fam.version}", mass_g, picks, out_dir / f"{name}-figure.png")
    RD.module_png(fam, p, out_dir / f"{name}-module.png", title=name)
    VD.export_stl(fam, p, out_dir)
    print(json.dumps([{k: v for k, v in q.items() if k != "sample"} for q in picks], indent=1))


if __name__ == "__main__":
    main(*sys.argv[1:4])
