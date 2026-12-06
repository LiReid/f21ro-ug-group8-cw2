"""Regenerate the ER result figures from ``results/er`` (analysis only).

    python scripts/er/plots.py

Requires matplotlib.  Every data panel uses a no-noise run, so the figures are
unaffected by the sensor-noise model: ``evolution.png`` from the training
history, ``trajectories.png`` and ``memory.png`` from the deep-zone traces in
``results/er/eval_deep``, and ``metrics.png`` from the ``standard`` rows of
``results/er/summary.csv``.  ``network.png`` is the architecture diagram.

Optional local dependencies belong in ``_tmp/pylibs-<cache_tag>`` (for example
``_tmp/pylibs-cpython-314``), never in a shared cross-version package directory.
"""

import csv
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]

# Binary dependencies such as NumPy must match the running interpreter.  The
# old _tmp/pylibs copy contains CPython 3.11 extensions and fails on Python 3.14.
LOCAL_LIBS = ROOT / "_tmp" / f"pylibs-{sys.implementation.cache_tag}"
if LOCAL_LIBS.is_dir():
    sys.path.append(str(LOCAL_LIBS))

try:
    import matplotlib
except ImportError as exc:
    raise SystemExit(
        f"Cannot load matplotlib for Python {sys.version.split()[0]}: {exc}\n"
        f'Install with: "{sys.executable}" -m pip install matplotlib\n'
        f'Or keep dependencies local: "{sys.executable}" -m pip install '
        f'--target "{LOCAL_LIBS}" matplotlib'
    ) from None

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyArrowPatch, Rectangle  # noqa: E402

RES = ROOT / "results" / "er"
FIG = RES / "figures"
FIG.mkdir(parents=True, exist_ok=True)

COL_A = "#1f77b4"
COL_B = "#d95f02"


def read_trace(path):
    with open(path, encoding="utf-8", newline="") as handle:
        return list(csv.DictReader(handle))


def read_standard_metrics():
    """Standard-condition numbers for the metrics panel, from summary.csv."""
    metrics = {}
    with open(RES / "summary.csv", encoding="utf-8", newline="") as handle:
        for row in csv.DictReader(handle):
            if row["condition"] != "standard":
                continue
            metrics[row["maze"]] = {
                "success": float(row["success_rate"]),
                "time": float(row["completion_time_s"]),
                "path": float(row["path_length_m"]),
                "touch": float(row["collisions_per_trial"]),
            }
    return metrics


def fig_evolution():
    with open(RES / "train_mem_seed2" / "evolution.csv", encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    gen = [int(r["generation"]) for r in rows]
    best = [float(r["best"]) for r in rows]
    mean = [float(r["mean"]) for r in rows]
    std = [float(r["std"]) for r in rows]

    fig, ax = plt.subplots(figsize=(7.2, 3.4), dpi=200)
    ax.fill_between(gen, [m - s for m, s in zip(mean, std)],
                    [m + s for m, s in zip(mean, std)],
                    color="#9ecae1", alpha=0.45, label="population mean ± s.d.")
    ax.plot(gen, mean, color="#3182bd", lw=1.6, label="population mean")
    ax.plot(gen, best, color="#c0392b", lw=2.2, label="best fitness")
    ax.axhline(160, color="#7f8c8d", ls=":", lw=1)
    ax.text(1, 162, "both mazes solved (~160)", color="#555", fontsize=8)
    ax.set_xlabel("generation")
    ax.set_ylabel("fitness (mean of A and B)")
    ax.set_title("ER evolution: memory-augmented controller")
    ax.grid(alpha=0.25)
    ax.legend(frameon=False, fontsize=8, loc="lower right")
    fig.tight_layout()
    fig.savefig(FIG / "evolution.png")
    plt.close(fig)


def fig_trajectory():
    trace_a = read_trace(next((RES / "eval_deep").glob("trace_A_*.csv")))
    trace_b = read_trace(next((RES / "eval_deep").glob("trace_B_*.csv")))

    fig, ax = plt.subplots(figsize=(5.2, 5.6), dpi=200)
    walls = [
        (-0.4478, -0.4178, -0.4474, 0.4526),
        (0.4222, 0.4522, -0.4474, 0.4526),
        (-0.4478, 0.4522, -0.4474, -0.4174),
        (-0.4478, 0.4522, 0.4226, 0.4526),
        (-0.095, -0.045, -0.069, 0.431),
        (0.062, 0.112, -0.069, 0.431),
        (-0.444, -0.044, -0.1074, -0.0574),
        (0.061, 0.461, -0.1074, -0.0574),
    ]
    for x0, x1, z0, z1 in walls:
        ax.add_patch(Rectangle((x0, z0), x1 - x0, z1 - z0, color="#d62728",
                               alpha=0.65, lw=0))

    ax.add_patch(Rectangle((0.01 - 0.055, 0.193 - 0.04), 0.11, 0.08,
                           color="black", alpha=0.85, label="black mark (B only)"))
    for side, color in ((-0.36, COL_A), (0.36, COL_B)):
        ax.add_patch(plt.Circle((side, -0.155), 0.06, color=color, alpha=0.18, lw=0))
    ax.plot([float(r["x"]) for r in trace_a], [float(r["z"]) for r in trace_a],
            color=COL_A, lw=2.2, label="T-maze A: left")
    ax.plot([float(r["x"]) for r in trace_b], [float(r["z"]) for r in trace_b],
            color=COL_B, lw=2.2, label="T-maze B: right")
    ax.plot(float(trace_a[0]["x"]), float(trace_a[0]["z"]), "o", color="black", ms=5)
    ax.annotate("start", (float(trace_a[0]["x"]), float(trace_a[0]["z"])),
                textcoords="offset points", xytext=(8, 6), fontsize=8)
    ax.set_aspect("equal")
    ax.set_xlim(-0.48, 0.48)
    ax.set_ylim(-0.48, 0.48)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("z (m)")
    ax.set_title("Final evolved trajectories (30 s deep-zone test)")
    ax.legend(frameon=False, fontsize=7, loc="upper left")
    ax.grid(alpha=0.2)
    fig.tight_layout()
    fig.savefig(FIG / "trajectories.png")
    plt.close(fig)


def fig_memory():
    trace_a = read_trace(next((RES / "eval_deep").glob("trace_A_*.csv")))
    trace_b = read_trace(next((RES / "eval_deep").glob("trace_B_*.csv")))
    # Drop the first sensor frame: the e-puck ground sensors read 0 there and
    # the artificial blackness spike would obscure the real cue.
    trace_a = [row for row in trace_a if float(row["t"]) >= 0.1]
    trace_b = [row for row in trace_b if float(row["t"]) >= 0.1]

    def blackness(trace):
        values = []
        for row in trace:
            gs = [float(row["gs0"]), float(row["gs1"]), float(row["gs2"])]
            values.append(sum(max(0.0, min(1.0, (860.0 - g) / 530.0)) for g in gs) / 3.0)
        return values

    t_a = [float(r["t"]) for r in trace_a]
    t_b = [float(r["t"]) for r in trace_b]
    fig, axes = plt.subplots(2, 1, figsize=(7.2, 4.4), dpi=200, sharex=True)
    axes[0].plot(t_a, blackness(trace_a), color=COL_A, lw=1.2, label="T-maze A")
    axes[0].plot(t_b, blackness(trace_b), color=COL_B, lw=1.2, label="T-maze B")
    axes[0].set_ylabel("mean ground blackness")
    axes[0].set_ylim(-0.05, 1.05)
    axes[0].legend(frameon=False, fontsize=8, loc="upper right")
    axes[0].set_title("Cue memory: only T-maze B latches the memory unit")
    axes[0].grid(alpha=0.25)

    axes[1].plot(t_a, [float(r["m"]) for r in trace_a], color=COL_A, lw=2, label="T-maze A")
    axes[1].plot(t_b, [float(r["m"]) for r in trace_b], color=COL_B, lw=2, label="T-maze B")
    axes[1].axhline(0.0, color="#888", lw=0.8, ls=":")
    axes[1].set_ylabel("memory m")
    axes[1].set_xlabel("time (s)")
    axes[1].set_ylim(-1.1, 1.1)
    axes[1].grid(alpha=0.25)
    axes[1].legend(frameon=False, fontsize=8, loc="center right")
    fig.tight_layout()
    fig.savefig(FIG / "memory.png")
    plt.close(fig)


def fig_network():
    fig, ax = plt.subplots(figsize=(7.2, 4.0), dpi=200)
    ax.set_xlim(0, 10)
    ax.set_ylim(1.8, 6.1)
    ax.axis("off")

    def box(x, y, w, h, text, color):
        ax.add_patch(Rectangle((x, y), w, h, facecolor=color, edgecolor="#333", lw=1))
        ax.text(x + w / 2, y + h / 2, text, ha="center", va="center", fontsize=8)

    box(0.2, 4.1, 1.7, 0.8, "3 ground\n(blackness)", "#c6dbef")
    box(0.2, 2.7, 1.7, 0.8, "8 proximity\n(closeness)", "#c6dbef")
    box(2.6, 4.7, 1.7, 0.9, "memory\nm = tanh(a m\n+ b cue + c)", "#fdd0a2")
    box(5.3, 2.2, 1.7, 3.2, "8 × tanh\nhidden", "#c7e9c0")
    box(7.6, 4.3, 1.2, 0.7, "drive", "#fbb4ae")
    box(7.6, 3.1, 1.2, 0.7, "turn", "#fbb4ae")
    box(8.95, 3.35, 1.0, 1.25, "wheels\nL=d-t\nR=d+t", "#f0f0f0")

    def arrow(x0, y0, x1, y1, color="#444", rad=0.0):
        ax.add_patch(FancyArrowPatch((x0, y0), (x1, y1), arrowstyle="-|>",
                                     mutation_scale=10, color=color, lw=1,
                                     connectionstyle=f"arc3,rad={rad}"))

    arrow(1.9, 4.65, 2.6, 5.05, color="#a63603")
    ax.text(2.05, 4.95, "cue", fontsize=8, color="#a63603")
    arrow(1.9, 4.20, 5.3, 4.55, rad=0.15)
    arrow(1.9, 3.10, 5.3, 3.05)
    arrow(4.3, 5.10, 5.3, 4.70)
    arrow(7.0, 4.75, 7.6, 4.65)
    arrow(7.0, 3.40, 7.6, 3.45)
    arrow(8.8, 4.65, 8.95, 4.25)
    arrow(8.8, 3.45, 8.95, 3.85)
    ax.text(0.2, 5.75, "genome: 3 memory genes + 8x12 input weights + 8 biases "
            "+ 2x8 output weights + 2 biases = 125 genes",
            fontsize=7, color="#444")
    fig.tight_layout()
    fig.savefig(FIG / "network.png")
    plt.close(fig)


def fig_metrics():
    data = read_standard_metrics()
    panels = [
        ("success rate", [data["A"]["success"], data["B"]["success"]], 1.1),
        ("completion time (s)", [data["A"]["time"], data["B"]["time"]], 10.0),
        ("path length (m)", [data["A"]["path"], data["B"]["path"]], 1.0),
        ("touch steps per trial", [data["A"]["touch"], data["B"]["touch"]], 1.2),
    ]
    fig, axes = plt.subplots(2, 2, figsize=(7.2, 4.5), dpi=200)
    for ax, (title, values, top) in zip(axes.flat, panels):
        ax.bar([0, 1], values, color=[COL_A, COL_B], width=0.55)
        ax.set_xticks([0, 1])
        ax.set_xticklabels(["T-maze A", "T-maze B"], fontsize=8)
        ax.set_title(title, fontsize=9)
        ax.set_ylim(0, top)
        ax.grid(axis="y", alpha=0.25)
        for i, value in enumerate(values):
            if title == "success rate":
                label = f"{value:.0%}"
            elif value in (0, 1):
                label = f"{value:g}"
            else:
                label = f"{value:.2f}"
            ax.text(i, value + top * 0.03, label, ha="center", fontsize=8)
    fig.suptitle("Evolved controller: standard evaluation (10 trials per maze)", fontsize=10)
    fig.tight_layout()
    fig.savefig(FIG / "metrics.png")
    plt.close(fig)


if __name__ == "__main__":
    fig_evolution()
    fig_trajectory()
    fig_memory()
    fig_network()
    fig_metrics()
    print("figures written to", FIG)
