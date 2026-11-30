"""Run one ER evolutionary training session inside Webots.

Example (from the repository root):

    python scripts/er/train.py --generations 40 --population 24 --seed 1

The script writes a temporary world under ``_tmp/er_runs`` with the training
arguments in the supervisor's ``controllerArgs``, starts Webots in fast/batch
mode, and leaves the evolution log and best genome in ``results/er``.
"""

from __future__ import annotations

import argparse
import json
import random
import shutil
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from scripts.er._webots import (  # noqa: E402
    fail_with_log,
    prepare_world,
    read_summary,
    run_webots,
    tail,
)

DEFAULT_MODEL = PROJECT_ROOT / "models" / "er" / "best_genome.json"


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--population", type=int, default=24)
    parser.add_argument("--generations", type=int, default=40)
    parser.add_argument("--elite", type=int, default=2)
    parser.add_argument("--maze-repeats", type=int, default=1)
    parser.add_argument("--train-yaw", type=float, default=0.0)
    parser.add_argument("--train-noise", type=float, default=0.0)
    parser.add_argument("--local-search", action="store_true")
    parser.add_argument("--trial-seconds", type=float, default=20.0)
    parser.add_argument("--success-x", type=float, default=0.30)
    parser.add_argument("--target", type=float, default=175.0)
    parser.add_argument("--patience", type=int, default=8)
    parser.add_argument("--mutation-rate", type=float, default=0.10)
    parser.add_argument("--mutation-sigma", type=float, default=0.12)
    parser.add_argument("--seed-genome", type=Path, action="append", default=[])
    parser.add_argument("--max-seconds", type=float, default=0.0)
    parser.add_argument("--out", type=Path, default=None)
    parser.add_argument("--port", type=int, default=None)
    parser.add_argument("--webots", default=None)
    parser.add_argument("--timeout", type=float, default=None)
    parser.add_argument("--no-install", action="store_true",
                        help="do not copy the best genome to models/er")
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    run_dir = args.out or (PROJECT_ROOT / "results" / "er" / f"train_seed{args.seed}")
    run_dir = Path(run_dir)
    if not run_dir.is_absolute():
        run_dir = PROJECT_ROOT / run_dir
    run_dir.mkdir(parents=True, exist_ok=True)
    model_path = run_dir / "best_genome.json"

    supervisor_args = [
        "--mode", "train",
        "--seed", str(args.seed),
        "--population", str(args.population),
        "--generations", str(args.generations),
        "--elite", str(args.elite),
        "--maze-repeats", str(args.maze_repeats),
        "--train-yaw", str(args.train_yaw),
        "--train-noise", str(args.train_noise),
        "--trial-seconds", str(args.trial_seconds),
        "--success-x", str(args.success_x),
        "--target", str(args.target),
        "--patience", str(args.patience),
        "--mutation-rate", str(args.mutation_rate),
        "--mutation-sigma", str(args.mutation_sigma),
        "--output", run_dir.as_posix(),
        "--model-out", model_path.as_posix(),
    ]
    if args.max_seconds:
        supervisor_args.extend(["--max-seconds", str(args.max_seconds)])
    if args.local_search:
        supervisor_args.append("--local-search")
    for path in args.seed_genome:
        supervisor_args.extend(["--seed-genome", Path(path).resolve().as_posix()])

    world = prepare_world(supervisor_args, name=f"train_seed{args.seed}")
    port = args.port if args.port is not None else random.randint(12400, 12600)
    log_path = run_dir / "webots.log"
    return_code = run_webots(world, log_path, port, args.webots, args.timeout)
    summary = read_summary(run_dir)
    if summary is None:
        return fail_with_log(log_path, f"Webots exited with {return_code} and no summary")

    print(f"[er] generations={summary['generations_run']} "
          f"evaluations={summary['evaluations']} "
          f"best={summary['best_fitness']:.3f} "
          f"wall={summary['wall_seconds']}s")
    for row in summary.get("best_metrics", []):
        print(f"[er]   {row['maze']}: success={row['success']} "
              f"wrong={row['wrong_turn']} t={row['success_time']} "
              f"fit={row['fitness']} x={row['final_x']} z={row['final_z']}")
    if not args.no_install:
        DEFAULT_MODEL.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(model_path, DEFAULT_MODEL)
        print(f"[er] installed {model_path} -> {DEFAULT_MODEL}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
