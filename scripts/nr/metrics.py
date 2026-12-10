from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
from pathlib import Path


# Recompute NR metrics through first success, preserving the full recordings.

def trial_metrics(samples, maze, trial, yaw=0.0, noise=0.0, seed=1000, trace=""):
    if not samples:
        raise ValueError("A trial needs recorded samples")
    side = -1 if maze == "A" else 1
    index = next((i for i, row in enumerate(samples)
                  if side * row["x"] >= 0.30 and -0.40 <= row["z"] <= -0.05), None)
    window = samples if index is None else samples[:index + 1]

    def path(rows):
        return sum(math.hypot(b["x"] - a["x"], b["z"] - a["z"])
                   for a, b in zip(rows, rows[1:]))

    def contacts(rows, threshold):
        return sum(max(row[f"ps{i}"] for i in range(8)) >= threshold for row in rows)

    turned = next((row for row in window if row["turned_spike"]), None)
    return {"maze": maze, "trial": trial, "yaw_deg": yaw, "noise_std": noise, "seed": seed,
            "success": int(index is not None),
            "success_time": window[-1]["elapsed"] if index is not None else None,
            "wrong_turn": int(any(side * row["x"] <= -0.18 and row["z"] <= -0.05 for row in window)),
            "timed_out": int(index is None), "path_length": path(window),
            "touch_steps": contacts(window, 2500), "close_steps": contacts(window, 1000),
            "window_duration": window[-1]["elapsed"], "window_samples": len(window),
            "turn_heading_deg": turned["heading_deg"] if turned else None,
            "final_x": window[-1]["x"], "final_z": window[-1]["z"],
            "full_trial_path_length": path(samples), "full_trial_touch_steps": contacts(samples, 2500),
            "full_trial_close_steps": contacts(samples, 1000),
            "full_trial_duration": samples[-1]["elapsed"], "trace": trace}


def summarise(records, seconds=60.0, trials=10):
    def group(rows):
        times = [row["success_time"] for row in rows if row["success"]]
        headings = [row["turn_heading_deg"] for row in rows if row["turn_heading_deg"] is not None]
        return {"n": len(rows), "success_rate": len(times) / len(rows),
                "wrong_turn_rate": statistics.mean(row["wrong_turn"] for row in rows),
                "mean_completion_time": statistics.mean(times) if times else None,
                "completion_time_sd": statistics.stdev(times) if len(times) > 1 else None,
                "mean_path_length": statistics.mean(row["path_length"] for row in rows),
                "path_length_sd": statistics.stdev(row["path_length"] for row in rows) if len(rows) > 1 else None,
                "mean_touch_steps": statistics.mean(row["touch_steps"] for row in rows),
                "total_touch_steps": sum(row["touch_steps"] for row in rows),
                "total_close_steps": sum(row["close_steps"] for row in rows),
                "turn_heading_range_deg": [min(headings), max(headings)] if headings else None}

    conditions = sorted({(row["yaw_deg"], row["noise_std"]) for row in records})
    return {"trial_seconds": seconds, "trials_per_cell_per_maze": trials,
            "statistics_window": "first_success_or_trial_limit", "time_origin": "first_neural_sensor_sample",
            "noise_seed": "1000 + trial", "mazes": {
            maze: group([row for row in records if row["maze"] == maze]) for maze in ("A", "B")},
            "conditions": {f"yaw{yaw:+.1f}_noise{noise:.3f}_{maze}":
                               group([row for row in records if row["maze"] == maze and row["yaw_deg"] == yaw
                                      and row["noise_std"] == noise])
                           for yaw, noise in conditions for maze in ("A", "B")}}


def write_csv(path, rows):
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    records = []
    with (args.directory / "eval_trials.csv").open(encoding="utf-8", newline="") as handle:
        existing = list(csv.DictReader(handle))
    for old in existing:
        trace = args.directory / Path(old["trace"]).name
        with trace.open(encoding="utf-8", newline="") as handle:
            samples = [{key: float(value) for key, value in row.items()} for row in csv.DictReader(handle)]
        trial = int(old["trial"])
        records.append(trial_metrics(samples, old["maze"], trial,
                                     float(old.get("yaw_deg", 0)), float(old.get("noise_std", 0)),
                                     int(old.get("seed", 1000 + trial)), trace.name))
    write_csv(args.directory / "first_success_trials.csv", records)
    cells = len({(row["yaw_deg"], row["noise_std"]) for row in records})
    summary = summarise(records, trials=len(records) // (2 * cells))
    (args.directory / "first_success_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary["mazes"], indent=2))


if __name__ == "__main__":
    main()

# reviewed by Renjie Li in 26/12/10 20:10
