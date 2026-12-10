from __future__ import annotations

import argparse
import json
import random
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from scripts.er._webots import (
    fail_with_log,
    prepare_world,
    read_summary,
    run_webots,
)

# Evaluate a saved ER genome in Webots and write trial tables.

# commands:
# python scripts/er/evaluate.py --genome models/er/best_genome.json
# python scripts/er/evaluate.py --trials 5 --yaw-list=-10,-5,0,5,10 --noise-list=0,0.02 --trial-seconds 60 --trace

# The supervisor runs every trial inside Webots and writes ``results/er/eval/eval_trials.csv`` plus ``summary.json``.


DEFAULT_MODEL = PROJECT_ROOT / "models" / "er" / "best_genome.json"


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--genome", type=Path, default=DEFAULT_MODEL)
    parser.add_argument("--trials", type=int, default=1)
    parser.add_argument("--mazes", default="A,B")
    parser.add_argument("--trial-seconds", type=float, default=60.0)
    parser.add_argument("--success-x", type=float, default=0.30)
    parser.add_argument("--no-stop-on-success", action="store_true")
    parser.add_argument("--yaw-list", default="0",
                        help="comma separated starting-yaw offsets in degrees")
    parser.add_argument("--noise-list", default="0",
                        help="comma separated sensor-noise standard deviations")
    parser.add_argument("--trace", action="store_true", help="save per-step traces")
    parser.add_argument("--out", type=Path, default=None)
    parser.add_argument("--port", type=int, default=None)
    parser.add_argument("--webots", default=None)
    parser.add_argument("--timeout", type=float, default=None)
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    run_dir = args.out or (PROJECT_ROOT / "results" / "er" / "eval")
    run_dir = Path(run_dir)
    if not run_dir.is_absolute():
        run_dir = PROJECT_ROOT / run_dir
    run_dir.mkdir(parents=True, exist_ok=True)

    supervisor_args = [
        "--mode", "eval",
        "--genome", Path(args.genome).resolve().as_posix(),
        "--trials", str(args.trials),
        "--mazes", str(args.mazes),
        "--trial-seconds", str(args.trial_seconds),
        "--success-x", str(args.success_x),
        "--yaw-list", str(args.yaw_list).replace(" ", ","),
        "--noise-list", str(args.noise_list).replace(" ", ","),
        "--output", run_dir.as_posix(),
    ]
    if args.trace:
        supervisor_args.append("--trace")
    if args.no_stop_on_success:
        supervisor_args.append("--no-stop-on-success")

    world = prepare_world(supervisor_args, name="eval")
    port = args.port if args.port is not None else random.randint(12400, 12600)
    log_path = run_dir / "webots.log"
    return_code = run_webots(world, log_path, port, args.webots, args.timeout)
    summary = read_summary(run_dir)
    if summary is None:
        return fail_with_log(log_path, f"Webots exited with {return_code} and no summary")

    print("[er] overall:")
    for key in sorted(summary["overall"]):
        data = summary["overall"][key]
        print(f"[er]   {key}: n={data['n']} success={data['success_rate']:.1%} "
              f"wrong={data['wrong_rate']:.1%}")
    print(f"[er] trials: {run_dir / 'eval_trials.csv'}")
    print(json.dumps(summary["overall"], indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())

# reviewed by Renjie Li in 26/12/10 18:14
