"""Diagnosis figure for the single BBR failure (A, yaw -5 deg, noise 0.02, seed 1001).

Panels:
  (a) failure d2/d5 and FOLLOW_RIGHT activation spans
  (b) d2 - d5 for success vs failure; sign flips are the follower decision
  (c) action timeline for both trials
  (d) x-z paths: successful left turn vs failed right turn

Data are the copied diagnosis runs in this directory; the archived eval rows
are reproduced exactly by the same trials.
"""
from __future__ import annotations

import csv
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "_tmp" / "pylibs-cpython-314"))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

SUCCESS = ROOT / "results/bbr/diagnosis/success_A_y0_n0_t0"
FAILURE = ROOT / "results/bbr/diagnosis/failure_A_y-5_n0.02_t1"
COLORS = {
    "START": "#777777",
    "FOLLOW_LEFT": "#0072B2",
    "FOLLOW_RIGHT": "#D55E00",
    "TURN_LEFT": "#004C7A",
    "TURN_RIGHT": "#8C3A00",
    "STOP": "#1A1A1A",
    "IDLE": "#BBBBBB",
}


def load_actions(path):
    return list(csv.DictReader(open(path, encoding="utf-8")))


def load_trace(path):
    return list(csv.DictReader(open(path, encoding="utf-8")))


def spans(rows, key, value):
    """Contiguous [t0, t1) spans where row[key] == value."""
    out = []
    start = None
    last = None
    for r in rows:
        t = float(r["t"])
        match = r[key] == value
        if match and start is None:
            start = t
        if not match and start is not None:
            out.append((start, last - start))
            start = None
        last = t
    if start is not None:
        out.append((start, last - start))
    return out


def action_spans(rows):
    out = []
    start = None
    prev = None
    last = None
    for r in rows:
        t = float(r["t"])
        action = r["action"]
        if action != prev:
            if prev is not None and start is not None:
                out.append((prev, start, last - start))
            prev = action
            start = t
        last = t
    if prev is not None:
        out.append((prev, start, last - start))
    return out


def draw_maze(ax):
    walls = [
        (-0.002842, -0.432401, 0.900, 0.030),
        (-0.002842, -0.242401, 0.900, 0.060),
        (-0.432842, -0.002401, 0.030, 0.900),
        (0.437158, -0.002401, 0.030, 0.900),
        (0.087, 0.181, 0.050, 0.500),
        (-0.070, 0.173, 0.050, 0.500),
        (-0.002842, 0.437599, 0.900, 0.030),
        (-0.244, -0.082401, 0.400, 0.050),
        (0.261, -0.082401, 0.400, 0.050),
    ]
    for cx, cz, sx, sz in walls:
        ax.add_patch(Rectangle((cx - sx / 2, cz - sz / 2), sx, sz,
                               facecolor="#c94f4f", edgecolor="none", alpha=0.85, zorder=1))
    ax.add_patch(Rectangle((-0.4528, -0.2124), 0.1528, 0.105,
                           facecolor="#f0e6c8", edgecolor="none", zorder=0))
    ax.add_patch(Rectangle((0.30, -0.2124), 0.1528, 0.105,
                           facecolor="#f0e6c8", edgecolor="none", zorder=0))


def main():
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

    succ = load_actions(SUCCESS / "actions.csv")
    fail = load_actions(FAILURE / "actions.csv")
    succ_trace = load_trace(SUCCESS / "run" / "trace.csv")
    fail_trace = load_trace(FAILURE / "run" / "trace.csv")

    fig, axes = plt.subplots(2, 2, figsize=(11.6, 8.0), dpi=200)

    # (a) failure d2/d5 with FOLLOW_RIGHT spans
    ax = axes[0][0]
    t = [float(r["t"]) for r in fail]
    d2 = [float(r["d2"]) for r in fail]
    d5 = [float(r["d5"]) for r in fail]
    for t0, dt in spans(fail, "follow_right", "1"):
        ax.axvspan(t0, t0 + dt, color="#F4C7A8", alpha=0.28, lw=0, zorder=0)
    ax.plot(t, d2, color="#D55E00", lw=1.4, label="d2（右）")
    ax.plot(t, d5, color="#0072B2", lw=1.4, label="d5（左）")
    ax.axhline(0.060, color="#555555", lw=0.9, ls=(0, (3, 2)), label="SIDE_OPEN = 0.06")
    tr = next(float(r["t"]) for r in fail if r["action"] == "TURN_RIGHT")
    ax.axvline(tr, color="#8C3A00", lw=1.2, ls=":")
    ax.annotate(f"TURN_RIGHT\nt={tr:.2f}s", (tr, 0.045), xytext=(tr - 5.3, 0.038),
                fontsize=7.5, color="#8C3A00")
    ax.set_xlim(0, 18)
    ax.set_ylim(0.02, 0.075)
    ax.set_xlabel("时间 (s)", fontsize=9)
    ax.set_ylabel("距离传感器读数 (m)", fontsize=9)
    ax.set_title("(a) 失败 trial：d2/d5 与 FOLLOW_RIGHT 激活（橙底）", fontsize=10, pad=7)
    ax.grid(color="#ececec", lw=0.6)
    ax.legend(fontsize=7, frameon=False, loc="upper left")
    for spine in ("top", "right"):
        ax.spines[spine].set_visible(False)

    # (b) d2-d5 for success and failure
    ax = axes[0][1]
    for rows, label, color in ((succ, "成功（A, yaw 0, noise 0）", "#0072B2"),
                               (fail, "失败（A, yaw -5, noise 0.02）", "#D55E00")):
        tt = [float(r["t"]) for r in rows]
        dd = [float(r["d2"]) - float(r["d5"]) for r in rows]
        ax.plot(tt, dd, color=color, lw=1.3, label=label)
    ax.axhline(0.0, color="#333333", lw=0.9)
    ax.axvspan(0.3, 2.1, color="#F4C7A8", alpha=0.35, lw=0, zorder=0)
    ax.annotate("比较反复翻转\n(0.4–2.0 s)", (0.35, 0.0038), fontsize=7.5, color="#8C3A00")
    ax.set_xlim(0, 18)
    ax.set_ylim(-0.008, 0.011)
    ax.set_xlabel("时间 (s)", fontsize=9)
    ax.set_ylabel("d2 − d5 (m)", fontsize=9)
    ax.set_title("(b) 左右距离差：负值 = 右侧更近", fontsize=10, pad=7)
    ax.grid(color="#ececec", lw=0.6)
    ax.legend(fontsize=7, frameon=False, loc="lower right")
    for spine in ("top", "right"):
        ax.spines[spine].set_visible(False)

    # (c) action timeline
    ax = axes[1][0]
    for row_y, rows, label in ((1.0, succ, "成功"), (0.0, fail, "失败")):
        for action, t0, dt in action_spans(rows):
            ax.broken_barh([(t0, dt)], (row_y - 0.26, 0.52),
                           facecolors=COLORS.get(action, "#999999"), edgecolor="none")
        ax.text(-0.3, row_y, label, ha="right", va="center", fontsize=9)
    ax.set_xlim(0, 33)
    ax.set_ylim(-0.55, 1.55)
    ax.set_yticks([])
    ax.set_xlabel("时间 (s)", fontsize=9)
    ax.set_title("(c) 动作时间线（同一颜色 = 同一 action）", fontsize=10, pad=7)
    for spine in ("top", "right"):
        ax.spines[spine].set_visible(False)

    # (d) x-z paths
    ax = axes[1][1]
    draw_maze(ax)
    for rows, label, color in ((succ_trace, "成功 → 左臂", "#0072B2"),
                               (fail_trace, "失败 → 右臂", "#D55E00")):
        xs = [float(r["x"]) for r in rows]
        zs = [float(r["z"]) for r in rows]
        ax.plot(xs, zs, color=color, lw=1.8, label=label, zorder=4)
    ax.plot(0.007, 0.35, "o", color="#1A1A1A", ms=4, zorder=5)
    ax.annotate("起点", (0.007, 0.35), xytext=(6, 6), textcoords="offset points", fontsize=7)
    ax.set_xlim(-0.47, 0.47)
    ax.set_ylim(-0.46, 0.46)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)", fontsize=9)
    ax.set_ylabel("z (m)", fontsize=9)
    ax.set_title("(d) 两种结局的轨迹", fontsize=10, pad=7)
    ax.legend(fontsize=6.5, frameon=True, framealpha=0.85, loc="lower left")
    ax.grid(color="#ececec", lw=0.5)
    for spine in ("top", "right"):
        ax.spines[spine].set_visible(False)

    handles = [Rectangle((0, 0), 1, 1, color=COLORS[k]) for k in
               ("START", "FOLLOW_LEFT", "FOLLOW_RIGHT", "TURN_LEFT", "TURN_RIGHT", "STOP")]
    fig.legend(handles, ["START", "FOLLOW_LEFT", "FOLLOW_RIGHT", "TURN_LEFT", "TURN_RIGHT", "STOP"],
               fontsize=7, frameon=False, ncol=6, loc="lower center", bbox_to_anchor=(0.5, 0.0))
    fig.suptitle("BBR 唯一失败 trial 的诊断：噪声在起步阶段翻转 follower，T 口沿用 FOLLOW_RIGHT",
                 fontsize=11.5, y=0.995)
    fig.tight_layout(rect=(0, 0.045, 1, 0.965))
    out = ROOT / "docs" / "figures" / "bbr_failure_diagnosis.png"
    fig.savefig(out, bbox_inches="tight")
    fig.savefig(out.with_suffix(".svg"), bbox_inches="tight")
    print("wrote", out)


if __name__ == "__main__":
    main()
