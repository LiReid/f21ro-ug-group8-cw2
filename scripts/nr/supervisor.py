"""NR trials with shared physical-domain noise and matched neural/pose traces.

Only evaluates: it never supplies a turn direction or a pose to the SNN.
Uses the same yaw transform, physical noise and seeds as the ER protocol.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import random
from itertools import product
from pathlib import Path

from scripts.er.supervisor import start_rotation_with_yaw
from scripts.nr.metrics import trial_metrics, summarise

TIME_STEP = 32
START = [0.007, 0.0, 0.35]


# AI generated


def write_csv(path, rows):
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    from controller import Supervisor

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=int, default=10)
    parser.add_argument("--trial-seconds", type=float, default=60.0)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--yaw-list", default="0")
    parser.add_argument("--noise-list", default="0")
    args = parser.parse_args()
    if args.trials < 1 or not math.isfinite(args.trial_seconds) or args.trial_seconds <= 0:
        parser.error("trials and trial-seconds must be positive")
    try:
        yaws = [float(value) for value in args.yaw_list.split(",")]
        noises = [float(value) for value in args.noise_list.split(",")]
        if any(not math.isfinite(value) for value in yaws + noises) or any(value < 0 for value in noises):
            raise ValueError
    except ValueError:
        parser.error("invalid yaw/noise lists")
    args.output.mkdir(parents=True, exist_ok=True)
    supervisor = Supervisor()
    node = supervisor.getFromDef("Controller")
    mark = supervisor.getFromDef("Mark")
    emitter = supervisor.getDevice("emitter")
    receiver = supervisor.getDevice("receiver")
    receiver.enable(TIME_STEP)
    records = []
    trial_id = 0

    def send(command, **fields):
        emitter.send(json.dumps({"command": command, **fields}).encode("utf-8"))

    def step():
        if supervisor.step(TIME_STEP) == -1:
            raise RuntimeError("Webots ended before evaluation completed")

    def drain():
        messages = []
        while receiver.getQueueLength():
            messages.append(json.loads(receiver.getString()))
            receiver.nextPacket()
        return messages

    try:
        for yaw, noise, (maze, side) in product(yaws, noises, (("A", -1), ("B", 1))):
            for trial in range(args.trials):
                trial_id += 1
                send("stop")
                for _ in range(4):
                    step()
                node.getField("translation").setSFVec3f(START)
                node.getField("rotation").setSFRotation(list(start_rotation_with_yaw(yaw)))
                node.resetPhysics()
                mark.getField("translation").setSFVec3f(
                    [0.01, -0.0249 if maze == "B" else -0.1, 0.193])
                mark.resetPhysics()
                drain()
                send("reset", trial_id=trial_id)
                for _ in range(64):
                    step()
                    if any(message.get("ack") == trial_id for message in drain()):
                        break
                else:
                    raise RuntimeError("NR controller did not acknowledge reset")
                # Motors remain stopped while sensors settle after teleport.
                for _ in range(10):
                    step()
                drain()
                seed = 1000 + trial
                # Shared layer consumes this JSON config before sampling the
                # same frame whose inbox starts the neural controller.
                emitter.send(json.dumps({"type": "config", "noise": noise, "seed": seed}).encode("utf-8"))
                send("start", trial_id=trial_id)
                expected_rng = random.Random(seed)
                if noise > 0:
                    for _ in range(11):
                        expected_rng.gauss(0.0, 1.0)
                expected_digest = hashlib.sha256(repr(expected_rng.getstate()).encode("ascii")).hexdigest()
                config_audit = None
                poses = {}
                samples = []
                start_time = None
                for _ in range(math.ceil(args.trial_seconds * 1000 / TIME_STEP) + 8):
                    step()
                    now = supervisor.getTime()
                    x, _, z = node.getPosition()
                    orientation = node.getOrientation()
                    # Local +X is forward; 0 degrees points down the stem (-Z).
                    heading = math.degrees(math.atan2(orientation[0], -orientation[6]))
                    poses[round(now, 6)] = {"x": x, "z": z, "heading_deg": heading}
                    for message in drain():
                        if message.get("started") == trial_id:
                            valid = message["applied_noise_std"] == noise and message[
                                "rng_state_sha256"] == expected_digest
                            if not valid:
                                raise RuntimeError("NR trial noise/seed audit failed")
                            config_audit = {"maze": maze, "trial": trial, "yaw_deg": yaw,
                                            "noise_std": noise, "seed": seed, "first_input_rng_matches_seed": valid,
                                            "applied_noise_std": message["applied_noise_std"],
                                            "sample_time": message["sample_time"],
                                            "rng_state_sha256": message["rng_state_sha256"]}
                        if message.get("trial_id") != trial_id or "row" not in message:
                            continue
                        row = message["row"]
                        if start_time is None:
                            start_time = row["t"]
                        elapsed = row["t"] - start_time
                        if elapsed > args.trial_seconds + 1e-8:
                            continue
                        pose = poses.get(round(row["t"], 6))
                        if pose is None:
                            raise RuntimeError("Missing pose for sensor timestamp")
                        samples.append({**row, "elapsed": elapsed, **pose})
                    if start_time is not None and now - start_time > args.trial_seconds + 0.064:
                        break
                send("stop")
                step()
                if not samples:
                    raise RuntimeError("No neural telemetry received")
                if config_audit is None:
                    raise RuntimeError("No robot-side configuration audit received")
                with (args.output / "config_received.jsonl").open("a", encoding="utf-8") as handle:
                    handle.write(json.dumps(config_audit) + "\n")
                filename = f"trace_{maze}_yaw{yaw:+.1f}_noise{noise:.3f}_t{trial}.csv"
                record = trial_metrics(samples, maze, trial, yaw, noise, seed, filename)
                records.append(record)
                write_csv(args.output / filename, samples)
                write_csv(args.output / "eval_trials.csv", records)
                print(f"[nr] {record}", flush=True)
        summary = summarise(records, args.trial_seconds, args.trials)
        (args.output / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
        supervisor.simulationQuit(0)
    except BaseException:
        import traceback
        (args.output / "error.txt").write_text(traceback.format_exc(), encoding="utf-8")
        supervisor.simulationQuit(1)
        raise


if __name__ == "__main__":
    main()

# reviewed by Renjie Li in 26/12/10 20:07
