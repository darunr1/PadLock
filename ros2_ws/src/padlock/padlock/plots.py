"""Static, headless plots generated exclusively from scored tick records."""

from itertools import groupby
import matplotlib

matplotlib.use("Agg")
from matplotlib import pyplot as plt
import numpy as np

INK = "#162F48"
TEAL = "#00867B"
AMBER = "#D96027"
BLUE = "#4669AA"
LIGHT = "#E4EAF0"


def plot(out, logs, summary, kind):
    def series(ticks, key):
        return np.array([float(r.get(key, "nan")) for r in ticks])

    plt.rcParams.update(
        {
            "font.family": "DejaVu Sans",
            "font.size": 10,
            "text.color": INK,
            "axes.labelcolor": INK,
            "axes.edgecolor": LIGHT,
            "axes.titleweight": "bold",
            "axes.titlepad": 14,
            "xtick.color": INK,
            "ytick.color": INK,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "axes.grid": True,
            "grid.color": LIGHT,
            "axes.axisbelow": True,
        }
    )
    fig = plt.figure(figsize=(12, 8), facecolor="white")
    grid = fig.add_gridspec(
        2,
        2,
        left=0.082,
        right=0.96,
        bottom=0.126,
        top=0.81,
        wspace=0.32,
        hspace=0.57,
        height_ratios=[1.55, 1],
    )
    fig.text(
        0.055,
        0.934,
        "PADLOCK    /    "
        + (
            "OFFLINE SIMULATION     •     IDEAL VELOCITY TRACKING"
            if kind == "offline"
            else "PX4 SITL     •     RECORDED ATTEMPTS"
        ),
        weight="bold",
        color=TEAL,
    )
    fig.text(
        0.055,
        0.875,
        "Precision landing on a stationary pad",
        fontsize=23,
        weight="bold",
    )
    ax = fig.add_subplot(grid[0, 0])
    ax.set_title("Horizontal error  /  1.5 s camera interruption", loc="left")
    for label, color in [("baseline", BLUE), ("feedback", TEAL)]:
        data = logs.get((label, "descent_long"), [])
        if not data:
            continue
        x = series(data, "time_s")
        y = series(data, "error_m")
        ax.plot(
            x,
            y,
            lw=2.3,
            color=color,
            label="Gain 1.2" if label == "feedback" else "Gain 0.6",
        )
        masked = x[series(data, "dropout") == 1]
        if len(masked):
            ax.axvspan(masked.min(), masked.max(), color=color, alpha=0.13, lw=0)
    ax.set(
        xlabel="Mission time (s)    ·    shading marks lost observations",
        ylabel="Distance (m)",
    )
    ax.set_ylim(bottom=0)
    if ax.lines:
        ax.legend(frameon=False)
    ax = fig.add_subplot(grid[0, 1])
    ax.set_title("Nominal trajectories  /  gain 1.2", loc="left")
    for (label, case), data in logs.items():
        if not case.startswith("nominal") or label != "feedback" or not data:
            continue
        e = series(data, "true_e_m")
        n = series(data, "true_n_m")
        ax.plot(e, n, color=TEAL, alpha=0.88, lw=1.7)
        ax.scatter(e[0], n[0], s=32, c=INK, zorder=4)
    ax.scatter(0, 0, marker="X", s=85, color=AMBER, zorder=5)
    ax.set(
        xlabel="East of pad (m)",
        ylabel="North of pad (m)",
        aspect="equal",
        adjustable="datalim",
    )
    ax = fig.add_subplot(grid[1, 0])
    ax.set_title("Mission states  /  gain 1.2", loc="left")
    palette = {
        "INIT": LIGHT,
        "TAKEOFF": "#94AEC0",
        "ACQUIRE": "#83889A",
        "ALIGN": BLUE,
        "DESCEND": TEAL,
        "RECOVER": AMBER,
        "LAND": INK,
    }
    for i, case in enumerate(["descent_timeout", "descent_long", "nominal_08"]):
        for phase, run in groupby(logs["feedback", case], key=lambda r: r["phase"]):
            run = list(run)
            start = float(run[0]["time_s"])
            width = float(run[-1]["time_s"]) - start
            if phase in palette:
                ax.barh(i, width + 0.05, left=start, height=0.52, color=palette[phase])
            else:
                ax.scatter(
                    start,
                    i,
                    marker="x" if phase == "ABORT" else "o",
                    color=AMBER if phase == "ABORT" else INK,
                    s=32,
                )
    ax.set_yticks([0, 1, 2], ["3 s loss", "1.5 s loss", "Case 08"])
    ax.set_xlabel("Mission time (s)")
    ax.grid(axis="y", visible=False)
    for i, k in enumerate(["TAKEOFF", "ALIGN", "DESCEND", "RECOVER", "LAND"]):
        ax.text(
            0.20 * i,
            -0.42,
            k.title(),
            color=palette[k] if i else "#57738A",
            transform=ax.transAxes,
            weight="bold",
        )
    ax = fig.add_subplot(grid[1, 1])
    ax.set_title("Acceptance by scenario group", loc="left")
    ax.axis("off")
    columns = [0, 0.25, 0.51, 0.76]
    for x, heading in zip(columns, ["Gain", "Group", "Pass", "Landed"]):
        ax.text(x, 0.86, heading, weight="bold")
    for i, row in enumerate(summary):
        y = 0.65 - i * 0.19
        ax.axhline(y + 0.14, color=LIGHT, lw=1)
        for j, (x, value) in enumerate(
            zip(
                columns,
                [
                    "1.2" if row["controller"] == "feedback" else "0.6",
                    row["group"].title(),
                    f"{row['passes']} / {row['attempts']}",
                    f"{row['landings']} / {row['attempts']}",
                ],
            )
        ):
            ax.text(
                x,
                y,
                value,
                color=TEAL if j == 2 else INK,
                weight="bold" if j == 2 else "normal",
            )
    ax.text(
        0,
        -0.26,
        "A timeout abort can pass the fault check.\nIt never counts as a successful landing.",
        fontsize=10,
    )
    fig.savefig(out / "performance.png", dpi=160)
    plt.close(fig)


def error_distribution(out, rows, kind):
    """Empirical CDF with one point per measurable confirmed touchdown."""
    fig, axes = plt.subplots(1, 2, figsize=(10, 4), sharey=True, layout="constrained")
    fig.suptitle(
        f"{kind.upper()}    /    Horizontal error at confirmed touchdown",
        fontweight="bold",
    )
    for ax, group in zip(axes, ("nominal", "fault")):
        for label, color in (("feedback", TEAL), ("baseline", BLUE)):
            cases = [
                r for r in rows if r["group"] == group and r["controller"] == label
            ]
            errors = sorted(
                r["touchdown_error_m"]
                for r in cases
                if r["touchdown_error_m"] is not None
            )
            if errors:
                ax.step(
                    [0, *errors],
                    np.arange(len(errors) + 1) / len(errors),
                    where="post",
                    marker="o",
                    color=color,
                    label=f"{label.title()} ({len(errors)}/{len(cases)})",
                )
        if kind == "sitl":
            ax.axvline(0.25, color=AMBER, linestyle="--", label="0.25 m limit")
        if ax.lines:
            ax.legend(loc="lower right", frameon=False)
        ax.set_title(group.title())
        ax.set_xlabel("Horizontal distance (m)")
        ax.set_xlim(left=0)
        ax.set_ylim(0, 1.05)
    axes[0].set_ylabel("Cumulative fraction")
    fig.savefig(out / "touchdown.png", dpi=150)
    plt.close(fig)
