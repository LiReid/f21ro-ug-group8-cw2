"""Re-run one BBR trial in Webots with per-step action/sensor logging.

This keeps the frozen controller logic untouched: the generated robot shim
subclasses WebotRobot (for contact telemetry) and wraps ActionManager.tick to
write a CSV log.  Use it to diagnose the single BBR failure reported in
docs/Task4_report.md.

Example:
  python results/bbr/diagnosis/rerun_logged.py --maze A --yaw -5 --noise 0.02 --seed 1001 \
      --trial 1 --out results/bbr/diagnosis/failure_A_y-5_n0.02_t1
"""
from __future__ import annotations

import argparse
import datetime
import json
import os
import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

from scripts.bbr.evaluate import prepare_world, run_webots  # noqa: E402

WEBOTS = ROOT.parent / "IDE" / "Webots" / "msys64" / "mingw64" / "bin" / "webots.exe"
# The repository is on D:, so use the explicit known install path.
WEBOTS = Path("D:/IDE/Webots/msys64/mingw64/bin/webots.exe")

SHIM = '''"""Generated BBR trial shim with action logging (not part of the controller)."""
import csv
import json
import os
import sys

sys.path.insert(0, {root!r})

import scripts.bbr.bbr_controller as bbr_controller
from scripts.webot import WebotRobot

TOUCH_RAW = 2500.0
CLOSE_RAW = 1000.0


class InstrumentedRobot(WebotRobot):
    """WebotRobot plus the same contact telemetry as scripts/bbr/evaluate.py."""

    def __init__(self):
        super().__init__()
        self._stats_emitter = self._robot.getDevice("emitter")
        self._touch = 0
        self._close = 0
        self._steps = 0
        self._noise = None
        self._seed = None

    def _set_noise(self, std, seed):
        super()._set_noise(std, seed)
        self._noise = std
        self._seed = seed

    def sense(self):
        data = super().sense()
        if data is None:
            return None
        self._steps += 1
        peak = max(data["ps%d" % i] for i in range(8))
        if peak >= TOUCH_RAW:
            self._touch += 1
        if peak >= CLOSE_RAW:
            self._close += 1
        payload = {{"type": "bbr_stats", "t": data["t"], "steps": self._steps,
                   "touch": self._touch, "close": self._close,
                   "noise": self._noise, "seed": self._seed}}
        self._stats_emitter.send(json.dumps(payload).encode("utf-8"))
        return data


class LoggedActionManager(bbr_controller.ActionManager):
    """ActionManager.tick wrapper that records the selected action and sensors."""

    COLUMNS = [
        "t", "action", "changed", "follow_left", "follow_right",
        "seek_seeking", "seek_reached", "turn_phase", "near_side",
        "d0", "d1", "d2", "d5", "d6", "d7", "gs0", "gs1", "gs2",
        "left", "right",
    ]

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._log_path = os.environ.get("BBR_ACTION_LOG", "bbr_actions.csv")
        parent = os.path.dirname(os.path.abspath(self._log_path))
        if parent:
            os.makedirs(parent, exist_ok=True)
        self._log_file = open(self._log_path, "w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._log_file)
        self._writer.writerow(self.COLUMNS)
        self._previous_action = None

    def tick(self, data):
        left, right = super().tick(data)
        action = self.current.name if self.current is not None else ""
        followers = {{a.name: a for a in self.actions
                     if isinstance(a, bbr_controller.FollowAction)}}
        seek = next((a for a in self.actions
                     if isinstance(a, bbr_controller.SeekRightAction)), None)
        turn = next((a for a in self.actions
                     if isinstance(a, bbr_controller.TurnAction)), None)
        near = bbr_controller.FollowAction.near_side(data)
        try:
            seek_seeking = int(bool(seek and seek.seeking))
            seek_reached = int(bool(seek and seek.reached))
            turn_phase = getattr(turn, "phase", "") if turn else ""
            self._writer.writerow([
                data.get("t", ""), action, int(action != self._previous_action),
                int(bool(followers.get("FOLLOW_LEFT") and followers["FOLLOW_LEFT"].active)),
                int(bool(followers.get("FOLLOW_RIGHT") and followers["FOLLOW_RIGHT"].active)),
                seek_seeking, seek_reached, turn_phase, near or "None",
                data.get("d0", ""), data.get("d1", ""), data.get("d2", ""),
                data.get("d5", ""), data.get("d6", ""), data.get("d7", ""),
                data.get("gs0", ""), data.get("gs1", ""), data.get("gs2", ""),
                left, right,
            ])
        except Exception as exc:  # never let logging break the controller
            print("BBR log error:", exc, flush=True)
        self._previous_action = action
        return left, right

    def close(self):
        try:
            self._log_file.flush()
            self._log_file.close()
        except Exception:
            pass


bbr_controller.WebotRobot = InstrumentedRobot
bbr_controller.ActionManager = LoggedActionManager


if __name__ == "__main__":
    try:
        sys.exit(bbr_controller.main())
    finally:
        # The ActionManager is local to main(); the process exit closes the file.
        pass
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--maze", choices=("A", "B"), required=True)
    parser.add_argument("--yaw", type=float, default=0.0)
    parser.add_argument("--noise", type=float, default=0.0)
    parser.add_argument("--seed", type=int, default=1000)
    parser.add_argument("--trial", type=int, default=0)
    parser.add_argument("--seconds", type=float, default=60.0)
    parser.add_argument("--success-x", type=float, default=0.30)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--timeout", type=float, default=600.0)
    args = parser.parse_args()

    out = args.out if args.out.is_absolute() else ROOT / args.out
    out.mkdir(parents=True, exist_ok=True)
    name = f"{args.maze}_y{args.yaw:+.1f}_n{args.noise:.3f}_t{args.trial}"
    run_id = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    supervisor_args = [
        "--maze", args.maze, "--yaw", str(args.yaw), "--noise", str(args.noise),
        "--seed", str(args.seed), "--seconds", str(args.seconds),
        "--success-x", str(args.success_x), "--trial-id", str(args.trial),
        "--trace", "--out", (out / "run").as_posix(),
    ]
    world = prepare_world(supervisor_args, name, run_id)
    project = world.parent.parent
    shim_path = project / "controllers" / "bbr" / "bbr.py"
    shim_path.write_text(SHIM.format(root=str(ROOT)), encoding="utf-8")
    print("wrote shim", shim_path)

    runtime = project / "runtime"
    (runtime / "localappdata").mkdir(parents=True, exist_ok=True)
    (runtime / "temp").mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env["LOCALAPPDATA"] = str(runtime / "localappdata")
    env["TEMP"] = str(runtime / "temp")
    env["TMP"] = str(runtime / "temp")
    env["WEBOTS_HOME"] = str(Path("D:/IDE/Webots"))
    env["BBR_ACTION_LOG"] = str(out / "actions.csv")

    port = random.randint(12400, 12600)
    log = out / "webots.log"
    return_code = run_webots(world, log, port, str(WEBOTS), args.timeout, env)
    print("webots exit", return_code, "log", log)

    trial_file = out / "run" / "trial.json"
    if trial_file.is_file():
        row = json.loads(trial_file.read_text(encoding="utf-8"))
        print(json.dumps(row, indent=2))
    else:
        print("NO trial.json; see", log)


if __name__ == "__main__":
    main()
