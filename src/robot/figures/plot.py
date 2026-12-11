"""Plot figures from results/*.csv for the Day 25 Robot report."""
from __future__ import annotations

import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
RES = ROOT / "results"
OUT = Path(__file__).resolve().parent


def read_csv(name: str) -> list[dict]:
    with open(RES / f"{name}.csv", newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def plot_phase_heatmaps() -> None:
    rows = read_csv("phase")
    widths = sorted({float(r["width"]) for r in rows})
    lds = sorted({float(r["lookahead"]) for r in rows})

    def grid_for(src: str) -> np.ndarray:
        g = np.zeros((len(widths), len(lds)), dtype=float)
        for i, w in enumerate(widths):
            for j, ld in enumerate(lds):
                sub = [r for r in rows if r["split"] == "tuning" and r["path_source"] == src
                       and float(r["width"]) == w and float(r["lookahead"]) == ld]
                g[i, j] = sum(int(r["success"]) for r in sub)
        return g

    g_cl = grid_for("centerline")
    g_as = grid_for("astar")

    fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.4), sharey=True, constrained_layout=True)
    panels = [
        (axes[0], g_cl, "Đường tham chiếu: tâm hành lang (centerline)"),
        (axes[1], g_as, "Đường tham chiếu: A* trên lưới làm phồng"),
    ]
    for ax, g, title in panels:
        im = ax.imshow(g, cmap="RdYlGn", vmin=0, vmax=5, aspect="auto", origin="lower")
        ax.set_xticks(range(len(lds)), [f"{x:.1f}" for x in lds])
        ax.set_yticks(range(len(widths)), [f"{w:.1f}" for w in widths])
        ax.set_xlabel("Khoảng nhìn trước $l_d$ (m)")
        ax.set_title(title, fontsize=10.5)
        for i in range(len(widths)):
            for j in range(len(lds)):
                val = int(g[i, j])
                color = "black" if 1 <= val <= 4 else ("white" if val == 0 else "#0b2e13")
                ax.text(j, i, f"{val}/5", ha="center", va="center", color=color, fontsize=9, fontweight="bold")

    axes[0].set_ylabel("Bề rộng hành lang $W$ (m)")
    # Overlay empirical boundary l_d = W - 0.2 on centerline panel
    xs = np.array([(w - 0.2 - lds[0]) / 0.2 for w in widths])
    ys = np.arange(len(widths))
    axes[0].plot(xs, ys, "k--", lw=1.8, label=r"Biên xấp xỉ $l_d = W - 0.2$ m")
    axes[0].legend(loc="lower right", fontsize=8.5, framealpha=0.9)

    cbar = fig.colorbar(im, ax=axes, shrink=0.92, label="Số lượt tới đích (trên 5 seed tuning)")
    cbar.set_ticks([0, 1, 2, 3, 4, 5])
    fig.suptitle("TN B: Số lượt tới đích theo bề rộng hành lang $W$ và khoảng nhìn trước $l_d$ ($v_{ref}=0.6$ m/s)",
                 fontsize=11.5, fontweight="bold")
    fig.savefig(OUT / "phase_heatmap.png", dpi=160)
    plt.close(fig)


def plot_matrix_and_noise() -> None:
    m_rows = [r for r in read_csv("matrix") if r["split"] == "tuning"]
    n_rows = read_csv("noise")

    planners = ["astar", "astar_smooth", "rrtstar", "rrtstar_smooth"]
    labels = {"astar": "A*", "astar_smooth": "A* + làm mượt", "rrtstar": "RRT*", "rrtstar_smooth": "RRT* + làm mượt"}
    lds = [0.3, 0.6, 1.0]

    fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.2), constrained_layout=True)

    # Left: success rate & min clearance vs lookahead in TN A
    x = np.arange(len(lds))
    bar_w = 0.19
    for idx, p in enumerate(planners):
        succ = [sum(int(r["success"]) for r in m_rows if r["planner"] == p and float(r["lookahead"]) == ld) for ld in lds]
        axes[0].bar(x + (idx - 1.5) * bar_w, succ, width=bar_w, label=labels[p])
    axes[0].set_xticks(x, [f"{ld:.1f} m" for ld in lds])
    axes[0].set_ylim(0, 5.6)
    axes[0].set_xlabel("Khoảng nhìn trước $l_d$ (m)")
    axes[0].set_ylabel("Số lượt tới đích / 5 seed tuning")
    axes[0].set_title("TN A: Tỉ lệ tới đích theo planner và $l_d$ ($v_{ref}=0.6$ m/s)", fontsize=10)
    axes[0].grid(axis="y", alpha=0.3)
    axes[0].legend(loc="upper right", fontsize=8)

    # Right: Bonus noise sweep vs known-map A* at l_d = 0.6 m
    noises = sorted({float(r["noise_std"]) for r in n_rows})
    n_succ = [sum(int(r["success"]) for r in n_rows if float(r["noise_std"]) == sd) for sd in noises]
    n_coll = [sum(int(r["collision"]) for r in n_rows if float(r["noise_std"]) == sd) for sd in noises]
    known_succ = sum(int(r["success"]) for r in m_rows if r["planner"] == "astar" and float(r["lookahead"]) == 0.6)

    axes[1].plot(noises, n_succ, "o-", lw=2, color="#1f77b4", label="Tới đích (tự dựng LiDAR + replan)")
    axes[1].plot(noises, n_coll, "s--", lw=1.6, color="#d62728", label="Va chạm")
    axes[1].axhline(known_succ, color="#2ca02c", ls=":", lw=1.8, label=f"A* bản đồ có sẵn ở $l_d=0.6$ m ({known_succ}/5)")
    axes[1].set_ylim(-0.2, 5.5)
    axes[1].set_xlabel("Độ lệch chuẩn nhiễu LiDAR $\\sigma$ (m)")
    axes[1].set_ylabel("Số lượt / 5 seed tuning")
    axes[1].set_title("Bonus: Lập lại kế hoạch trên bản đồ LiDAR ($l_d=0.6$ m, $v_{ref}=0.6$ m/s)", fontsize=10)
    axes[1].grid(alpha=0.3)
    axes[1].legend(loc="best", fontsize=8)

    fig.savefig(OUT / "matrix_and_noise.png", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    plot_phase_heatmaps()
    plot_matrix_and_noise()
    print("Saved figures to", OUT)
