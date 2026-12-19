"""Collect repeatable evidence from the archived trial rows, never from movies."""

from collections import Counter
import gzip
import json
from pathlib import Path
import time

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

HERE = Path(__file__).resolve().parent
RESULTS = HERE / "results"
GREEN = "#097867"
INK = "#153544"
RED = "#b63128"
OCHRE = "#df8b26"
GRAY = "#a9bdc4"
BLUE = "#106f98"


def read(stage):
    root = RESULTS / stage
    summary = json.loads((root / "summary.json").read_text())
    with gzip.open(root / "rows.jsonl.gz", "rt") as stream:
        rows = [json.loads(line) for line in stream]
    assert sum(g["n"] for g in summary["groups"].values()) == len(rows)
    return rows, summary


def clean(r):
    # In early runs an orderly retreat with the load still attached was
    # distinguished in the view log but included in the raw clean count.
    return r["clean"] and not r.get("view", {}).get("retained", False)


def stats(stage):
    rows, summary = read(stage)
    out = {}
    for key, g in summary["groups"].items():
        group = [r for r in rows if r["name"] + "/" + str(r["inputs"]["radius"]) == key]
        misses = [r for r in group if r["outcome"] != "pass"]
        assert len(group) == g["n"] and len(group) - len(misses) == g["ok"]
        bad = [r for r in misses if not clean(r)]
        after = {}
        for phase in ("check pickup", "check stack"):
            pts = [
                x["last_mm"][:2]
                for r in group
                for x in r.get("view", {}).get("approaches", [])
                if x["phase"] == phase
            ]
            if pts:
                after[phase] = dict(
                    n=len(pts), p95_mm=float(np.percentile(np.linalg.norm(pts, axis=1), 95))
                )
        out[key] = {
            **g,
            "clean_misses": len(misses) - len(bad),
            "uncleared_ids": [r["inputs"]["i"] for r in bad],
            "retained": sum(r.get("view", {}).get("retained", False) for r in misses),
            "returned": sum((r.get("backout") or {}).get("returned", False) for r in misses),
            "accepted_proofs": sum(r.get("view", {}).get("decision") == "lift" for r in group),
            "contacts_by_trial": dict(Counter(k for r in group for k in r["forbidden"])),
            "visibility": dict(
                sum((Counter(r.get("view", {}).get("visibility", {})) for r in group), Counter())
            ),
            "after_approach": after,
        }
    return dict(seconds=summary["seconds"], groups=out)


def maps(out):
    fig, axes = plt.subplots(2, 3, figsize=(13, 9))
    for j, (mode, heading) in enumerate(
        [("mechanical", "Pull check only"), ("gate", "Camera veto"), ("track", "Extra recentering")]
    ):
        for i, phase in enumerate(("pickup", "release")):
            rows, _ = read(phase)
            ax = axes[i, j]
            ax.set_aspect("equal")
            for radius in (10, 20, 30, 40):
                ax.add_patch(plt.Circle((0, 0), radius, color="#d9e1e3", fill=False, lw=0.8))
            sub = [r for r in rows if "/" + mode + "/" in r["name"]]
            axis = "pick" if i == 0 else "place"
            colors = [
                GREEN
                if r["outcome"] == "pass"
                else RED
                if r["forbidden"]
                else GRAY
                if clean(r)
                else OCHRE
                for r in sub
            ]
            ax.scatter(
                *[[r["inputs"][axis + "_" + k + "_mm"] for r in sub] for k in "xy"],
                c=colors,
                s=32,
                edgecolors="white",
                lw=0.6,
            )
            for spine in ax.spines.values():
                spine.set_visible(False)
            ax.set(
                xticks=range(-40, 41, 20), yticks=range(-40, 41, 20), xlim=(-44, 44), ylim=(-44, 44)
            )
            ax.tick_params(length=0, labelcolor=INK)
            if i == 0:
                ax.set_title(heading, fontsize=14, fontweight="bold", color=INK, pad=12)
            else:
                ax.set_xlabel("X error (mm)", color=INK)
            if j == 0:
                ax.set_ylabel(
                    ("Pickup" if i == 0 else "Loaded placement") + "   /   Y error (mm)", color=INK
                )
    fig.suptitle(
        "G7B     /     Level approach at 16 bearings",
        x=0.06,
        y=0.98,
        ha="left",
        fontweight="bold",
        fontsize=20,
        color=INK,
    )
    fig.text(
        0.06,
        0.934,
        "Development motion   •   Simulated, uncalibrated contact   •   Initial offsets shown for extra recentering",
        color=INK,
    )
    legend = [
        Line2D([], [], marker="o", ls="", color=c, label=t, ms=9)
        for c, t in [
            (GREEN, "Pass"),
            (GRAY, "Clean rejection"),
            (OCHRE, "Uncleared or retained"),
            (RED, "Unintended contact"),
        ]
    ]
    fig.legend(
        handles=legend, ncol=4, loc="lower center", frameon=False, bbox_to_anchor=(0.5, 0.018)
    )
    fig.subplots_adjust(left=0.075, right=0.985, top=0.86, bottom=0.12, hspace=0.25, wspace=0.12)
    fig.savefig(out / "capture.png", dpi=125)
    plt.close(fig)


def chart(out, results):
    fig, ax = plt.subplots(figsize=(10, 5.6))
    for i, (mode, label, color) in enumerate(
        [("gate", "Full residual error", BLUE), ("track", "Extra recentering", GREEN)]
    ):
        groups = [results["final"]["groups"][f"E/{mode}/paired/{r}"] for r in (20, 30, 40)]
        xs = np.arange(3) + (i - 0.5) * 0.32
        ys = np.array([100 * g["ok"] / g["n"] for g in groups])
        bounds = 100 * np.array([g["ci95"] for g in groups]).T
        ax.bar(xs, ys, width=0.30, color=color, label=label)
        ax.errorbar(
            xs,
            ys,
            yerr=np.maximum(0, np.vstack([ys - bounds[0], bounds[1] - ys])),
            fmt="none",
            ecolor=INK,
            capsize=4,
        )
        for x, y in zip(xs, ys):
            ax.text(
                x,
                y - 8 if y > 60 else y + 9,
                f"{y:.0f}%",
                ha="center",
                color="white" if y > 60 else color,
                fontweight="bold",
                size=12,
            )
    ax.axhline(95, ls="--", color=OCHRE, lw=1.2, label="95% target")
    ax.set(
        xticks=range(3),
        xticklabels=["20 mm", "30 mm", "40 mm"],
        ylim=(0, 105),
        ylabel="Completed cycles (%)",
        xlabel="Horizontal error radius at pickup and placement",
    )
    ax.spines[["top", "right", "left"]].set_visible(False)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, 1.14), ncol=3, frameon=False)
    fig.text(
        0.08, 0.945, "G7B    /    First-attempt completion", fontsize=19, color=INK, weight="bold"
    )
    fig.text(
        0.08,
        0.893,
        "Simulated, uncalibrated contact   •   100 trials per bar   •   95% Wilson intervals",
        color=INK,
    )
    fig.subplots_adjust(top=0.755, left=0.1, right=0.97, bottom=0.14)
    fig.savefig(out / "cycles.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    from design7b import directory, save

    out = directory("charts")
    start = time.monotonic()
    stages = [
        "baselines",
        "confirm",
        "verify",
        "final",
        "open",
        "bench",
        "faults",
        "recovery",
        "historical",
        "pickup",
        "release",
    ]
    results = {k: stats(k) for k in stages}
    maps(out)
    chart(out, results)
    save(
        out / "comparison.json",
        dict(
            label="simulated, uncalibrated contact",
            **results,
            chart_seconds=time.monotonic() - start,
        ),
    )
