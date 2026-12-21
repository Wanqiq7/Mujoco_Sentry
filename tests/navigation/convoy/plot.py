"""Plot the continuous mission and three independent retests from saved evidence."""

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np
from PIL import Image

from score import read_trace

COLORS = ["#008661", "#e54b43", "#354fa5", "#009dc2", "#f1961f"]
LIMITS = {
    "all": (0, 29.15, 0, 15),
    "sw": (0.35, 10.65, 2.75, 8.65),
    "ne": (18, 28.3, 6.65, 12.55),
    "nw": (1.25, 11.55, 6.5, 12.4),
}
LABELS = {
    "all": "Continuous mission",
    "sw": "Southwest",
    "ne": "Northeast",
    "nw": "Northwest",
}


def panel(ax, folder, name, grid):
    mission = json.loads((folder / "mission.json").read_text())
    report = json.loads((folder / "summary.json").read_text())
    if mission["scenario"] != name or report["scenario"] != name:
        raise ValueError(f"expected {name} run at {folder}")
    data = read_trace(folder)
    ax.imshow(
        grid,
        cmap="Greys_r",
        vmin=-540,
        vmax=295,
        extent=LIMITS["all"],
        interpolation="nearest",
    )
    for i, color in enumerate(COLORS):
        x, y = data[:, 1 + 2 * i : 3 + 2 * i].T
        ax.plot(
            x[::10],
            y[::10],
            color=color,
            lw=2.4 if i == 0 else 1.7,
            zorder=3 if i == 0 else 2,
        )
        ax.scatter(x[0], y[0], s=29, color=color, edgecolor="white", zorder=4)
    hit = data[data[:, 11] != 0]
    ax.scatter(hit[:, 1], hit[:, 2], s=13, color="#c30e76", zorder=5)
    for key, (x, y, _) in mission["goals"].items():
        color = "#143047" if key in mission["reached"] else "#798899"
        ax.annotate(
            key,
            (x, y),
            xytext=(0, 11),
            textcoords="offset points",
            ha="center",
            va="center",
            fontsize=8,
            color="white",
            weight="bold",
            zorder=6,
            bbox=dict(boxstyle="circle,pad=.28", fc=color, ec="white", lw=0.85),
        )
    ax.axis(LIMITS[name])
    ax.tick_params(colors="#65798b", labelsize=8, length=0, pad=4)
    for spine in ax.spines.values():
        spine.set_visible(False)
    n = len(mission["reached"])
    ms = report["primary_contact_ms"]
    ax.set_title(
        f"{LABELS[name]}    {n}/{len(mission['goals'])}    ·    {ms/1000:.3f} s contact",
        loc="left",
        fontsize=11,
        weight="bold",
        color="#143047",
        pad=10,
    )


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    for name in LIMITS:
        cli.add_argument(name, type=Path)
    cli.add_argument("--output", type=Path, default=Path("convoy.png"))
    args = cli.parse_args()
    world = (
        Path(__file__).resolve().parents[3] / "assets/worlds/rmuc-2026/rmuc_2026.pgm"
    )
    grid = np.asarray(Image.open(world))
    fig = plt.figure(figsize=(14, 10.4))
    layout = fig.add_gridspec(
        2,
        3,
        height_ratios=[2.25, 1],
        left=0.045,
        right=0.98,
        top=0.89,
        bottom=0.07,
        hspace=0.26,
        wspace=0.1,
    )
    for i, name in enumerate(LIMITS):
        ax = fig.add_subplot(layout[0, :] if i == 0 else layout[1, i - 1])
        panel(ax, getattr(args, name), name, grid)
    fig.text(
        0.046,
        0.956,
        "RMUC 2026    /    Four-car encounters",
        fontsize=19,
        weight="bold",
        color="#143047",
    )
    fig.legend(
        [Line2D([], [], lw=3, color=c) for c in COLORS + ["#c30e76"]],
        ["Primary", "Red", "Blue", "Cyan", "Orange", "Primary in contact"],
        loc="upper left",
        bbox_to_anchor=(0.04, 0.945),
        ncol=6,
        frameon=False,
        fontsize=10,
    )
    fig.text(
        0.046,
        0.027,
        "MuJoCo positions in metres   •   Dots mark starts   •   Dark numbers mark reached goals   •   Each panel is a separate run",
        fontsize=10,
        color="#52687b",
    )
    fig.savefig(args.output, dpi=150)


if __name__ == "__main__":
    main()
