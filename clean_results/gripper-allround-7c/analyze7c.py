"""Replay the panel accounting independently and plot the measured bearings."""

from collections import Counter
import gzip
import json
import time

from guides7c import B, HERE, directory
from panel7c import plans


def checked(stage, folder):
    summary = json.loads((folder / stage / "summary.json").read_text())
    audit = json.loads((HERE / "audit.json").read_text())
    assert summary["project"] == audit["sha256"] and not summary["recenter"]
    with gzip.open(folder / stage / "rows.jsonl.gz", "rt") as f:
        rows = list(map(json.loads, f))
    assert [r["inputs"] for r in rows] == list(plans(stage))
    for r in rows:
        assert "track" not in r["name"]
        if r["outcome"] == "pass":
            assert not r["forbidden"] and not r.get("backout")
        if r["inputs"]["phase"] == "cycle" and r["outcome"] == "pass":
            assert r["pickup"]["ok"] and r["view"]["decision"] == "lift"
            assert len(r["view"]["approaches"]) == 2
        if stage == "confirm" or stage.startswith("final-"):
            assert r["motion"]["reserve_mm"] == 1 and r["name"].endswith("/guard")
    for k, g in summary["groups"].items():
        group = [r for r in rows if r["inputs"]["radius"] == int(k)]
        assert len(group) == g["n"]
        assert Counter(r["outcome"] for r in group) == g["outcomes"]
        assert sum(bool(r["forbidden"]) for r in group) == g["unintended"]
        assert sum(r["outcome"] != "pass" and r["clean"] for r in group) == g["clean_misses"]
    return rows


def scan(rows):
    outcomes = Counter(r["outcome"] for r in rows)
    outside = outcomes["outside mouth"]
    missed = [r for r in rows if r["outcome"] != "pass"]
    clean = sum(r["clean"] for r in missed)
    boundaries = [r for r in rows if r["inputs"].get("boundary")]
    return dict(
        n=len(rows),
        ok=outcomes["pass"],
        outside_mouth=outside,
        other_outcomes=len(rows) - outside,
        clean_misses=clean,
        unclean_misses=len(missed) - clean,
        unintended=sum(bool(r["forbidden"]) for r in rows),
        boundary_trials=len(boundaries),
        boundary_lifted=sum(bool(r.get("pickup") and r["pickup"]["ok"]) for r in boundaries),
        boundary_ok=sum(r["outcome"] == "pass" for r in boundaries),
        outcomes=dict(outcomes),
    )


def draw(data, path):
    import matplotlib

    matplotlib.use("Agg")
    from matplotlib import pyplot as plt
    from matplotlib.lines import Line2D

    ink = "#173643"
    paper = "#f8f9f6"
    colors = {
        "Pass": "#007f71",
        "Refused": "#99a8ad",
        "Miss, cleared": "#bf7b14",
        "Miss, disturbed": "#934a8c",
        "Prohibited contact": "#c83436",
    }

    def label(r):
        if r["outcome"] == "pass":
            return "Pass"
        if r["forbidden"]:
            return "Prohibited contact"
        if r["outcome"] == "outside mouth":
            return "Refused"
        return "Miss, cleared" if r["clean"] else "Miss, disturbed"

    fig, axes = plt.subplots(1, 3, figsize=(15, 6.1), facecolor=paper)
    fig.subplots_adjust(top=0.71, bottom=0.20, left=0.048, right=0.98, wspace=0.19)
    fig.text(0.045, 0.90, "Where the guides catch the brick", fontsize=23, weight="bold", color=ink)
    fig.text(
        0.046,
        0.837,
        "Level, 16 directions at each radius of 20, 30 and 40 mm. Each dot shows one first attempt. No live recentering.",
        fontsize=13,
        color=ink,
    )
    stages = [
        ("final-axes", "Pickup with veto"),
        ("pickup", "Pickup without approach veto"),
        ("release", "Loaded release without approach veto"),
    ]
    for ax, (stage, title) in zip(axes, stages):
        ax.set_facecolor(paper)
        ax.set(
            aspect="equal",
            xlim=(-46, 46),
            ylim=(-46, 46),
            xticks=[-40, -20, 0, 20, 40],
            yticks=[-40, -20, 0, 20, 40],
        )
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0, colors=ink)
        ax.axvline(0, color="#c0cccf", lw=1, zorder=0)
        ax.axhline(0, color="#c0cccf", lw=1, zorder=0)
        ax.set_title(title, fontsize=13, weight="bold", color=ink, pad=12)
        for radius in (20, 30, 40):
            ax.add_patch(plt.Circle((0, 0), radius, fill=False, ec="#bccacc", lw=1))
        key = "place" if stage == "release" else "pick"
        for r in data[stage]:
            p = r["inputs"]
            if p["radius"]:
                ax.scatter(
                    p[key + "_x_mm"],
                    p[key + "_y_mm"],
                    s=97,
                    c=colors[label(r)],
                    edgecolors=paper,
                    linewidths=1.1,
                    zorder=2,
                )
        ax.set_xlabel("Along the brick (mm)", color=ink)
    axes[0].set_ylabel("Across the brick (mm)", color=ink)
    fig.legend(
        [
            Line2D(
                [],
                [],
                marker="o",
                markerfacecolor=c,
                linestyle="none",
                markeredgewidth=0,
                markersize=10,
            )
            for c in colors.values()
        ],
        list(colors),
        loc="lower center",
        bbox_to_anchor=(0.5, 0.071),
        ncol=5,
        frameon=False,
        fontsize=12,
        labelcolor=ink,
    )
    fig.text(
        0.5,
        0.035,
        "G7C    /    simulated, uncalibrated contact    /    The loaded release test starts with the brick already on the fork.",
        ha="center",
        fontsize=11,
        color=ink,
    )
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main():
    out = directory("analysis")
    start = time.monotonic()
    stages = (
        "pickup",
        "release",
        "matched",
        "fresh",
        "near",
        "bench",
        "guard-fresh",
        "guard-matched",
        "guard-check",
        "guard-near",
        "confirm",
        "final-axes",
        "final-fresh",
        "final-near",
        "final-matched",
    )
    results = {stage: checked(stage, HERE / "results") for stage in stages}
    draw(results, out / "directions.png")
    B.save(
        out / "accounting.json",
        dict(
            label="simulated, uncalibrated contact",
            groups={stage: scan(rows) for stage, rows in results.items()},
            seconds=time.monotonic() - start,
        ),
    )


if __name__ == "__main__":
    main()
