"""Run A/B Webots trials with the group's shared yaw/noise/seed protocol.

    python scripts/nr/evaluate.py --trials 10 --trial-seconds 60
"""
from __future__ import annotations

import argparse
import json
import math
import os
import random
import re
import shutil
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT_ROOT))
from scripts.er._webots import run_webots, tail


# AI generated

def prepare_world(output, trials, seconds, threshold, motor_gain, name,
                  yaw_list="0", noise_list="0"):
    project = PROJECT_ROOT / "_tmp" / "nr_runs" / name
    worlds = project / "worlds"
    worlds.mkdir(parents=True, exist_ok=True)
    source = PROJECT_ROOT / "worlds" / "e-puck_Robotics_TMaze_Webots2023.wbt"
    text = source.read_text(encoding="utf-8")
    args = ["--output", str(output), "--trials", str(trials), "--trial-seconds", str(seconds),
            "--yaw-list=" + yaw_list, "--noise-list=" + noise_list]
    quoted = " ".join(json.dumps(token.replace("\\", "/")) for token in args)
    text, count = re.subn(r'  controller "supervisorGA - ER"',
                          lambda _: '  controller "nr_supervisor"\n  controllerArgs [ ' + quoted + ' ]', text)
    if count != 1:
        raise ValueError("Expected one template supervisor")
    robot_args = ["--supervised", "--threshold", str(threshold), "--motor-gain", str(motor_gain)]
    quoted = " ".join(json.dumps(token) for token in robot_args)
    text, count = re.subn(r'  controller "epuck_python - ER"',
                          lambda _: '  controller "nr"\n  controllerArgs [ ' + quoted + ' ]', text)
    if count != 1:
        raise ValueError("Expected one template robot controller")
    world = worlds / "world.wbt"
    world.write_text(text, encoding="utf-8")
    shutil.copy2(source.parent / "ground.png", worlds / "ground.png")
    for controller, module in (("nr", "nr_controller"), ("nr_supervisor", "supervisor")):
        directory = project / "controllers" / controller
        directory.mkdir(parents=True, exist_ok=True)
        (directory / f"{controller}.py").write_text(
            f"import sys\nsys.path.insert(0, {str(PROJECT_ROOT)!r})\n"
            f"from scripts.nr.{module} import main\nmain()\n", encoding="utf-8")
        # Local generated runtime only; do not commit an absolute interpreter.
        (directory / "runtime.ini").write_text(
            '[environment variables for Windows]\n'
            'PYTHONPATH = "$(WEBOTS_HOME)\\lib\\controller\\python"\n'
            '\n[environment variables for Linux]\n'
            'PYTHONPATH = "$(WEBOTS_HOME)/lib/controller/python"\n'
            '\n[environment variables for macOS]\n'
            'PYTHONPATH = "$(WEBOTS_HOME)/Contents/lib/controller/python"\n'
            f'\n[python]\nCOMMAND = {sys.executable}\n', encoding="utf-8")
    return world


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=int, default=10)
    parser.add_argument("--trial-seconds", type=float, default=60.0)
    parser.add_argument("--threshold", type=float, default=1.0)
    parser.add_argument("--motor-gain", type=float, default=1.0)
    parser.add_argument("--yaw-list", default="0")
    parser.add_argument("--noise-list", default="0")
    parser.add_argument("--out", type=Path, default=PROJECT_ROOT / "results" / "nr" / "eval_standard")
    parser.add_argument("--webots")
    parser.add_argument("--port", type=int)
    parser.add_argument("--timeout", type=float, default=300.0)
    args = parser.parse_args()
    if args.trials < 1 or any(not math.isfinite(v) or v <= 0 for v in
                              (args.trial_seconds, args.threshold, args.motor_gain, args.timeout)):
        parser.error("trials, seconds, threshold, motor-gain and timeout must be positive")
    try:
        yaws = [float(value) for value in args.yaw_list.split(",")]
        noises = [float(value) for value in args.noise_list.split(",")]
        if any(not math.isfinite(value) for value in yaws + noises) or any(value < 0 for value in noises):
            raise ValueError
    except ValueError:
        parser.error("yaw/noise lists must contain finite numbers; noise must be nonnegative")
    output = args.out.resolve()
    output.mkdir(parents=True, exist_ok=True)
    if (output / "summary.json").exists() or (output / "eval_trials.csv").exists():
        parser.error("Output already contains results; choose a fresh --out directory")
    port = args.port or random.SystemRandom().randrange(20000, 60000)
    world = prepare_world(output, args.trials, args.trial_seconds,
                          args.threshold, args.motor_gain, f"eval_{port}", args.yaw_list, args.noise_list)
    (output / "configuration.json").write_text(json.dumps({
        "trials": args.trials, "trial_seconds": args.trial_seconds,
        "threshold": args.threshold, "motor_gain": args.motor_gain,
        "world": str(world), "yaw_list": yaws, "noise_list": noises,
        "noise_seed": "1000 + trial", "statistics_window": "first_success_or_trial_limit"}, indent=2), encoding="utf-8")
    log = output / "webots.log"
    runtime_tmp = PROJECT_ROOT / "_tmp" / "nr_runs" / "runtime"
    runtime_tmp.mkdir(parents=True, exist_ok=True)
    os.environ["TEMP"] = str(runtime_tmp)
    os.environ["TMP"] = str(runtime_tmp)
    if os.name == "nt":
        os.environ["LOCALAPPDATA"] = str(runtime_tmp)
    code = run_webots(world, log, port, args.webots, args.timeout)
    if code or not (output / "summary.json").exists():
        print(tail(log, 35), file=sys.stderr)
        raise SystemExit(code or 1)
    print((output / "summary.json").read_text(encoding="utf-8"))


if __name__ == "__main__":
    main()

# reviewed by Renjie Li in 26/12/10 20:00
