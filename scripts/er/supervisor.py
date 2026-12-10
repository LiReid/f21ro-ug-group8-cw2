"""Webots supervisor for the ER part: GA training and fair evaluation.

The supervisor resets the e-puck to the prescribed Lab 4 pose before every
trial, moves the black mark between the T-maze A and B positions, sends the
candidate genome to the robot, records the pose trace and turns it into the
fitness described in :mod:`scripts.er.fitness`.

Run modes
---------
``--mode train``   evolve a population and save ``models/er/best_genome.json``
``--mode eval``    evaluate a saved genome on A/B, optionally under yaw or
                   sensor-noise perturbations
``--mode demo``    run the saved genome once on each maze (video/GUI)

The heavy lifting (robot motion, sensor reads and fitness) happens inside
Webots.  ``scripts/er/train.py`` and ``scripts/er/evaluate.py`` only launch
Webots with the right ``controllerArgs``.

Adapted from the F21RO Lab 4 ``supervisorGA - ER`` starter: the same
supervisor/e-puck emitter-receiver handshake, pose reset values and
``Best.npy``-style model saving are used, but the fitness is now based on the
T-maze reward zones and the GA operators live in ``scripts.er.ga``.
"""

# AI generated

from __future__ import annotations

import argparse
import csv
import json
import math
import random
import sys
import time
from pathlib import Path

from .fitness import (
    START_ROTATION,
    START_X,
    START_Z,
    TrialMetrics,
    is_success,
    is_wrong_turn,
    potential,
    score,
)
from .ga import Individual, initial_population, mutate, next_population, rank
from .network import genome_from_dict, genome_to_dict

TIME_STEP = 32
PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_MODEL = PROJECT_ROOT / "models" / "er" / "best_genome.json"
DEFAULT_RESULTS = PROJECT_ROOT / "results" / "er" / "train"

MARK_X = 0.01
MARK_Z = 0.193
MARK_HIDDEN_Y = -0.1  # T-maze A: the mark is below the floor
MARK_VISIBLE_Y = -0.0249  # T-maze B: top of the mark flush with the floor

MAZE_SIDE = {"A": -1, "B": +1}
MESSAGE_LIMIT = 60


# --------------------------------------------------------------------- maths
def _rotation_matrix(axis, angle):
    x, y, z = axis
    norm = math.sqrt(x * x + y * y + z * z)
    if norm == 0:
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    x, y, z = x / norm, y / norm, z / norm
    c, s = math.cos(angle), math.sin(angle)
    k = 1.0 - c
    return [
        [k * x * x + c, k * x * y - s * z, k * x * z + s * y],
        [k * x * y + s * z, k * y * y + c, k * y * z - s * x],
        [k * x * z - s * y, k * y * z + s * x, k * z * z + c],
    ]


def _matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _matrix_to_axis_angle(matrix):
    trace = matrix[0][0] + matrix[1][1] + matrix[2][2]
    angle = math.acos(max(-1.0, min(1.0, (trace - 1.0) / 2.0)))
    if angle < 1e-8:
        return (0.0, 0.0, 1.0, 0.0)
    scale = 1.0 / (2.0 * math.sin(angle))
    axis = [
        (matrix[2][1] - matrix[1][2]) * scale,
        (matrix[0][2] - matrix[2][0]) * scale,
        (matrix[1][0] - matrix[0][1]) * scale,
    ]
    return (axis[0], axis[1], axis[2], angle)


def start_rotation_with_yaw(yaw_deg):
    """Prescribed start rotation, optionally rotated about the world up axis."""
    if abs(yaw_deg) < 1e-9:
        return START_ROTATION
    ax, ay, az, angle = START_ROTATION
    r0 = _rotation_matrix((ax, ay, az), angle)
    yaw = math.radians(yaw_deg)
    ry = _rotation_matrix((0.0, 1.0, 0.0), yaw)
    return _matrix_to_axis_angle(_matmul(ry, r0))


def _clamp(value, low, high):
    return low if value < low else high if value > high else value


# ----------------------------------------------------------------- supervisor
class ERSession:
    def __init__(self, args):
        from controller import Supervisor

        self.args = args
        self.supervisor = Supervisor()
        self.time_step = TIME_STEP

        self.robot_node = self.supervisor.getFromDef("Controller")
        if self.robot_node is None:
            raise SystemExit("No DEF Controller node in the world")
        self.robot_translation = self.robot_node.getField("translation")
        self.robot_rotation = self.robot_node.getField("rotation")

        self.mark_node = self.supervisor.getFromDef("Mark")
        if self.mark_node is None:
            raise SystemExit("No DEF Mark node in the world")
        self.mark_translation = self.mark_node.getField("translation")

        self.emitter = self.supervisor.getDevice("emitter")
        self.receiver = self.supervisor.getDevice("receiver")
        self.receiver.enable(self.time_step)

        self.ack_id = None
        self.started_id = None
        self.stats = self._reset_stats()
        self.trial_counter = 0
        self.debug = bool(getattr(args, "debug", False))
        self.debug_path = PROJECT_ROOT / "_tmp" / "er_runs" / "supervisor.log"
        self.debug_path.parent.mkdir(parents=True, exist_ok=True)

    def _note(self, message):
        with self.debug_path.open("a", encoding="utf-8") as handle:
            handle.write(message + "\n")
        print(f"[er] {message}", flush=True)

    # ------------------------------------------------------------- messaging
    def _send(self, text):
        self.emitter.send(text.encode("utf-8"))

    def _step(self):
        return self.supervisor.step(self.time_step) != -1

    def _drain(self):
        while self.receiver.getQueueLength() > 0:
            message = self.receiver.getString()
            self.receiver.nextPacket()
            parts = message.split()
            if not parts:
                continue
            if parts[0] == "ack" and len(parts) >= 2:
                self.ack_id = int(parts[1])
            elif parts[0] == "started" and len(parts) >= 2:
                self.started_id = int(parts[1])
            elif parts[0] == "stats" and len(parts) >= 5:
                data = {
                    "steps": int(parts[1]),
                    "touch": int(parts[2]),
                    "close": int(parts[3]),
                    "low_drive": int(parts[4]),
                    "ground": [],
                    "state": [],
                    "left": 0.0,
                    "right": 0.0,
                }
                if len(parts) >= 15:
                    data["ground"] = [float(value) for value in parts[5:8]]
                    data["state"] = [float(value) for value in parts[8:-2]]
                    data["left"] = float(parts[13])
                    data["right"] = float(parts[14])
                self.stats = data

    def _reset_stats(self):
        return {
            "steps": 0, "touch": 0, "close": 0, "low_drive": 0,
            "ground": [0.0, 0.0, 0.0], "state": [0.0] * 9,
            "left": 0.0, "right": 0.0,
        }

    # ------------------------------------------------------------------ pose
    def _reset_robot(self, yaw_deg=0.0):
        self.robot_translation.setSFVec3f([START_X, 0.0, START_Z])
        self.robot_rotation.setSFRotation(list(start_rotation_with_yaw(yaw_deg)))
        self.robot_node.resetPhysics()

    def _reset_mark(self, maze):
        visible = maze == "B"
        self.mark_translation.setSFVec3f(
            [MARK_X, MARK_VISIBLE_Y if visible else MARK_HIDDEN_Y, MARK_Z]
        )
        self.mark_node.resetPhysics()

    # ----------------------------------------------------------------- trials
    def _handshake(self, genome):
        self.trial_counter += 1
        trial_id = self.trial_counter
        self.ack_id = None
        self.started_id = None
        message = "genes {} {}".format(
            trial_id, " ".join("{:.5f}".format(gene) for gene in genome)
        )
        for _ in range(MESSAGE_LIMIT):
            self._send(message)
            if not self._step():
                raise RuntimeError("simulation ended during handshake")
            self._drain()
            if self.ack_id == trial_id:
                return trial_id
        raise RuntimeError("robot did not acknowledge the genome")

    def _begin_trial(self, genome, maze, yaw_deg, noise_std, noise_seed):
        self._note(f"begin trial maze={maze} yaw={yaw_deg} noise={noise_std}")
        self._send("config {:.5f} {}".format(noise_std, noise_seed))
        trial_id = self._handshake(genome)
        self._note(f"ack trial_id={trial_id}")
        self._reset_robot(yaw_deg)
        self._reset_mark(maze)
        self.stats = self._reset_stats()
        # Two settle steps: the robot holds its motors at zero until "start".
        self._step()
        self._step()
        self._send("start {}".format(trial_id))
        self._note(f"start sent trial_id={trial_id} time={self.supervisor.getTime():.2f}")
        return trial_id

    def run_trial(self, genome, maze, trial_seconds, yaw_deg=0.0,
                  noise_std=0.0, noise_seed=0, record_trace=False):
        side = MAZE_SIDE[maze]
        trial_id = self._begin_trial(genome, maze, yaw_deg, noise_std, noise_seed)
        metrics = TrialMetrics(maze=maze, side=side)
        metrics.trace = [] if record_trace else None

        start_time = self.supervisor.getTime()
        previous = None
        last_move_time = start_time
        last_position = None
        timed_out = False
        start_waited = 0

        while True:
            if not self._step():
                timed_out = True
                break
            self._drain()
            if self.started_id != trial_id:
                # The robot has not seen "start" yet; record nothing.
                start_waited += 1
                if start_waited > MESSAGE_LIMIT:
                    raise RuntimeError("robot did not start the trial")
                continue
            now = self.supervisor.getTime()
            elapsed = now - start_time
            x, _, z = self.robot_node.getPosition()
            if previous is not None:
                metrics.path_length += math.hypot(x - previous[0], z - previous[1])
            previous = (x, z)

            phi = potential(x, z, side)
            metrics.phi = phi
            metrics.steps += 1
            metrics.final_x, metrics.final_z = x, z

            if is_success(x, z, side, self.args.success_x) and not metrics.success:
                metrics.success = True
                metrics.success_time = elapsed
            if is_wrong_turn(x, z, side):
                metrics.wrong_turn = True

            if metrics.trace is not None:
                stats = self.stats
                metrics.trace.append((
                    round(elapsed, 4), round(x, 5), round(z, 5), round(phi, 4),
                    int(metrics.success), int(metrics.wrong_turn),
                    *[round(value, 1) for value in stats.get("ground", [0.0] * 3)],
                    *[round(value, 4) for value in stats.get("state", [0.0] * 9)],
                    round(stats.get("left", 0.0), 3),
                    round(stats.get("right", 0.0), 3),
                ))

            if metrics.success and self.args.stop_on_success:
                break
            if metrics.wrong_turn and elapsed > 0.6:
                break
            if elapsed >= trial_seconds:
                timed_out = True
                break

            if last_position is None:
                last_position = (x, z)
                last_move_time = now
            elif math.hypot(x - last_position[0], z - last_position[1]) > 0.002:
                last_position = (x, z)
                last_move_time = now
            elif now - last_move_time > 2.5 and elapsed > 1.5:
                metrics.stuck = True
                break

        metrics.timed_out = timed_out
        metrics.phi = potential(metrics.final_x, metrics.final_z, side)
        metrics.touch_steps = self.stats["touch"]
        metrics.close_steps = self.stats["close"]
        metrics.low_drive_steps = self.stats["low_drive"]

        self._send("stop")
        self._step()
        self._drain()
        metrics.fitness = score(metrics, trial_seconds)
        self._note(f"end trial maze={maze} success={metrics.success} wrong={metrics.wrong_turn} "
                   f"t={metrics.success_time:.2f} x={metrics.final_x:.3f} z={metrics.final_z:.3f} "
                   f"fit={metrics.fitness:.2f}")
        return metrics

    # ------------------------------------------------------------------- GA
    def evaluate_genome(self, genome, repeats=1, trial_seconds=20.0,
                        yaw_range=0.0, noise_range=0.0, rng=None):
        rng = rng or random.Random(0)
        metrics = []
        for maze in ("A", "B"):
            for _ in range(repeats):
                yaw = rng.uniform(-yaw_range, yaw_range) if yaw_range else 0.0
                noise = rng.uniform(0.0, noise_range) if noise_range else 0.0
                noise_seed = rng.randrange(1, 2 ** 31)
                metrics.append(self.run_trial(
                    genome, maze, trial_seconds, yaw_deg=yaw,
                    noise_std=noise, noise_seed=noise_seed))
        fitness = sum(item.fitness for item in metrics) / len(metrics)
        return fitness, metrics

    def train(self):
        args = self.args
        rng = random.Random(args.seed)
        seeds = []
        for path in args.seed_genome:
            with open(path, encoding="utf-8") as handle:
                seeds.append(genome_from_dict(json.load(handle)))
        population = initial_population(args.population, rng, seeds)
        if args.local_search and seeds:
            population = [Individual(seeds[0])]
            while len(population) < args.population:
                population.append(Individual(mutate(
                    seeds[0], rng, rate=args.mutation_rate * 2.0,
                    sigma=args.mutation_sigma)))
        for individual in population:
            individual.fitness = float("-inf")

        output = Path(args.output)
        output.mkdir(parents=True, exist_ok=True)
        model_path = Path(args.model_out)
        model_path.parent.mkdir(parents=True, exist_ok=True)

        history_path = output / "evolution.csv"
        history_file = history_path.open("w", encoding="utf-8", newline="")
        history_writer = csv.DictWriter(
            history_file,
            fieldnames=["generation", "best", "mean", "median", "std", "worst",
                        "best_A", "best_B", "evaluations", "mutation_sigma"],
        )
        history_writer.writeheader()

        best_ever = None
        stale = 0
        sigma = args.mutation_sigma
        started_wall = time.time()
        evaluations = 0
        generation = 0

        print(f"[er] training: population={args.population} generations={args.generations} "
              f"trial_seconds={args.trial_seconds} seed={args.seed} "
              f"yaw_jitter={args.train_yaw} noise={args.train_noise} "
              f"maze_repeats={args.maze_repeats}", flush=True)

        for generation in range(args.generations):
            for individual in population:
                fitness, metrics = self.evaluate_genome(
                    individual.genome, args.maze_repeats, args.trial_seconds,
                    yaw_range=args.train_yaw, noise_range=args.train_noise, rng=rng)
                individual.fitness = fitness
                individual.metrics = metrics
                individual.generation = generation
                evaluations += 1

            ranked = rank(population)
            best = ranked[0]
            values = [individual.fitness for individual in population]
            mean = sum(values) / len(values)
            variance = sum((value - mean) ** 2 for value in values) / len(values)
            best_a = next((m.fitness for m in best.metrics if m.maze == "A"), float("nan"))
            best_b = next((m.fitness for m in best.metrics if m.maze == "B"), float("nan"))

            if best_ever is None or best.fitness > best_ever.fitness + 1e-9:
                best_ever = best.copy()
                stale = 0
                sigma = max(0.05, sigma * 0.9)
            else:
                stale += 1
                sigma = min(0.45, sigma * 1.25)

            history_writer.writerow({
                "generation": generation,
                "best": round(best.fitness, 4),
                "mean": round(mean, 4),
                "median": round(sorted(values)[len(values) // 2], 4),
                "std": round(math.sqrt(variance), 4),
                "worst": round(min(values), 4),
                "best_A": round(best_a, 4),
                "best_B": round(best_b, 4),
                "evaluations": evaluations,
                "mutation_sigma": round(sigma, 4),
            })
            history_file.flush()

            with model_path.open("w", encoding="utf-8") as handle:
                json.dump(genome_to_dict(best_ever.genome), handle, indent=2)

            print(f"[er] gen {generation:03d} best={best.fitness:8.3f} "
                  f"mean={mean:8.3f} std={math.sqrt(variance):7.3f} "
                  f"best_A={best_a:7.2f} best_B={best_b:7.2f} sigma={sigma:.2f}",
                  flush=True)

            if best.fitness >= args.target:
                print(f"[er] target fitness {args.target} reached", flush=True)
                break
            if stale >= args.patience:
                print(f"[er] stopping: no improvement for {stale} generations", flush=True)
                break
            if args.max_seconds and time.time() - started_wall >= args.max_seconds:
                print("[er] stopping: wall-clock budget reached", flush=True)
                break

            population = [Individual(genome) for genome in next_population(
                ranked, args.population, args.elite, rng,
                args.mutation_rate, sigma)]

        history_file.close()
        summary = {
            "mode": "train",
            "seed": args.seed,
            "population": args.population,
            "generations_requested": args.generations,
            "generations_run": generation + 1,
            "evaluations": evaluations,
            "trial_seconds": args.trial_seconds,
            "train_yaw": args.train_yaw,
            "train_noise": args.train_noise,
            "maze_repeats": args.maze_repeats,
            "wall_seconds": round(time.time() - started_wall, 2),
            "best_fitness": round(best_ever.fitness, 4),
            "best_genome": best_ever.genome,
            "best_metrics": [m.as_row() for m in best_ever.metrics],
            "history": str(history_path),
            "model": str(model_path),
        }
        (output / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
        print(f"[er] best fitness {best_ever.fitness:.3f}; "
              f"wall {summary['wall_seconds']:.1f}s; model={model_path}", flush=True)

    # ---------------------------------------------------------------- evaluate
    def evaluate(self):
        args = self.args
        genome_path = Path(args.genome)
        with genome_path.open(encoding="utf-8") as handle:
            genome = genome_from_dict(json.load(handle))

        output = Path(args.output)
        output.mkdir(parents=True, exist_ok=True)
        rows = []
        conditions = []
        for yaw in args.yaw_list:
            for noise in args.noise_list:
                conditions.append((yaw, noise))

        print(f"[er] evaluating {genome_path} on {len(conditions)} conditions "
              f"x 2 mazes x {args.trials} trials", flush=True)

        for yaw, noise in conditions:
            for maze in args.mazes:
                for trial in range(args.trials):
                    metrics = self.run_trial(
                        genome, maze, args.trial_seconds, yaw_deg=yaw,
                        noise_std=noise, noise_seed=1000 + trial,
                        record_trace=args.trace)
                    row = metrics.as_row()
                    row.update({"yaw_deg": yaw, "noise_std": noise,
                                "trial": trial})
                    rows.append(row)
                    status = "OK" if metrics.success else ("WRONG" if metrics.wrong_turn else "FAIL")
                    print(f"[er] yaw={yaw:+5.1f} noise={noise:.3f} {maze} "
                          f"trial={trial} {status:5s} t={metrics.success_time:5.2f} "
                          f"fit={metrics.fitness:7.2f} x={metrics.final_x:+.3f} "
                          f"z={metrics.final_z:+.3f}", flush=True)
                    if args.trace and metrics.trace:
                        trace_path = output / f"trace_{maze}_yaw{yaw:+.1f}_noise{noise:.3f}_t{trial}.csv"
                        with trace_path.open("w", encoding="utf-8", newline="") as handle:
                            writer = csv.writer(handle)
                            writer.writerow(["t", "x", "z", "phi", "success", "wrong",
                                             "gs0", "gs1", "gs2",
                                             "m", "h0", "h1", "h2", "h3", "h4", "h5", "h6", "h7",
                                             "left", "right"])
                            writer.writerows(metrics.trace)

        csv_path = output / "eval_trials.csv"
        with csv_path.open("w", encoding="utf-8", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)

        summary = self._summarise(rows)
        summary.update({
            "mode": "eval",
            "genome": str(genome_path),
            "trial_seconds": args.trial_seconds,
            "yaw_list": args.yaw_list,
            "noise_list": args.noise_list,
            "trials": args.trials,
            "rows": str(csv_path),
        })
        (output / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
        self._print_summary(summary)

    @staticmethod
    def _summarise(rows):
        def mean(values):
            return sum(values) / len(values) if values else 0.0

        summary = {"conditions": {}, "overall": {}}
        groups = {}
        for row in rows:
            key = f"yaw{row['yaw_deg']:+.1f}_noise{row['noise_std']:.3f}_{row['maze']}"
            groups.setdefault(key, []).append(row)
        for key, items in groups.items():
            successes = [item for item in items if item["success"]]
            summary["conditions"][key] = {
                "n": len(items),
                "success_rate": round(len(successes) / len(items), 3),
                "wrong_rate": round(sum(item["wrong_turn"] for item in items) / len(items), 3),
                "collisions": round(mean([item["touch_steps"] for item in items]), 1),
                "completion_time": round(mean([item["success_time"] for item in successes]), 3)
                if successes else None,
                "path_length": round(mean([item["path_length"] for item in items]), 3),
                "fitness": round(mean([item["fitness"] for item in items]), 2),
            }

        for maze in sorted({row["maze"] for row in rows}):
            items = [row for row in rows if row["maze"] == maze]
            successes = [item for item in items if item["success"]]
            summary["overall"][maze] = {
                "n": len(items),
                "success_rate": round(len(successes) / len(items), 3),
                "wrong_rate": round(sum(item["wrong_turn"] for item in items) / len(items), 3),
                "collisions": round(mean([item["touch_steps"] for item in items]), 1),
                "completion_time": round(mean([item["success_time"] for item in successes]), 3)
                if successes else None,
                "path_length": round(mean([item["path_length"] for item in items]), 3),
                "fitness": round(mean([item["fitness"] for item in items]), 2),
            }
        summary["overall"]["all"] = {
            "n": len(rows),
            "success_rate": round(sum(row["success"] for row in rows) / len(rows), 3),
            "wrong_rate": round(sum(row["wrong_turn"] for row in rows) / len(rows), 3),
        }
        return summary

    @staticmethod
    def _print_summary(summary):
        print("[er] summary:", flush=True)
        for maze in sorted(key for key in summary["overall"] if key != "all"):
            data = summary["overall"][maze]
            print(f"[er]  maze {maze}: success={data['success_rate']:.1%} "
                  f"wrong={data['wrong_rate']:.1%} collisions={data['collisions']:.1f} "
                  f"time={data['completion_time']} path={data['path_length']:.3f}",
                  flush=True)

    # ------------------------------------------------------------------ demo
    def demo(self):
        args = self.args
        genome_path = Path(args.genome)
        with genome_path.open(encoding="utf-8") as handle:
            genome = genome_from_dict(json.load(handle))
        for maze in args.mazes:
            self._note(f"demo trial {maze}")
            metrics = self.run_trial(genome, maze, args.trial_seconds,
                                     record_trace=True)
            row = metrics.as_row()
            print("[er] demo {}: success={} wrong={} t={:.2f} fitness={:.2f} "
                  "x={:+.3f} z={:+.3f}".format(
                maze, row["success"], row["wrong_turn"], row["success_time"],
                row["fitness"], row["final_x"], row["final_z"]), flush=True)
            if args.trace:
                trace_path = Path(args.output) / f"demo_{maze}.csv"
                trace_path.parent.mkdir(parents=True, exist_ok=True)
                with trace_path.open("w", encoding="utf-8", newline="") as handle:
                    writer = csv.writer(handle)
                    writer.writerow(["t", "x", "z", "phi", "success", "wrong",
                                     "gs0", "gs1", "gs2",
                                     "m", "h0", "h1", "h2", "h3", "h4", "h5", "h6", "h7",
                                     "left", "right"])
                    writer.writerows(metrics.trace)


# ------------------------------------------------------------------- arguments
def parse_args(argv):
    parser = argparse.ArgumentParser(description="ER supervisor for the e-puck T-maze")
    parser.add_argument("--mode", choices=("train", "eval", "demo"), default="demo")
    parser.add_argument("--genome", type=Path, default=DEFAULT_MODEL)
    parser.add_argument("--model-out", type=Path, default=DEFAULT_MODEL)
    parser.add_argument("--output", type=Path, default=DEFAULT_RESULTS)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--population", type=int, default=24)
    parser.add_argument("--generations", type=int, default=40)
    parser.add_argument("--elite", type=int, default=2)
    parser.add_argument("--maze-repeats", type=int, default=1)
    parser.add_argument("--train-yaw", type=float, default=0.0,
                        help="uniform starting-yaw jitter (degrees) during training")
    parser.add_argument("--train-noise", type=float, default=0.0,
                        help="uniform sensor-noise maximum during training")
    parser.add_argument("--local-search", action="store_true",
                        help="seed the population with mutations of --seed-genome")
    parser.add_argument("--trial-seconds", type=float, default=20.0)
    parser.add_argument("--success-x", type=float, default=0.30,
                        help="|x| at which the reward zone counts as reached")
    parser.add_argument("--stop-on-success", dest="stop_on_success", action="store_true",
                        default=True)
    parser.add_argument("--no-stop-on-success", dest="stop_on_success", action="store_false")
    parser.add_argument("--target", type=float, default=175.0)
    parser.add_argument("--patience", type=int, default=8)
    parser.add_argument("--mutation-rate", type=float, default=0.10)
    parser.add_argument("--mutation-sigma", type=float, default=0.12)
    parser.add_argument("--seed-genome", type=Path, action="append", default=[])
    parser.add_argument("--max-seconds", type=float, default=0.0)
    parser.add_argument("--trials", type=int, default=1)
    parser.add_argument("--mazes", type=str, default="A,B",
                        help="comma separated maze configurations to run")
    parser.add_argument("--yaw-list", type=str, default="0",
                        help="comma/space separated yaw perturbations in degrees")
    parser.add_argument("--noise-list", type=str, default="0",
                        help="comma/space separated sensor-noise standard deviations")
    parser.add_argument("--trace", action="store_true")
    parser.add_argument("--debug", action="store_true",
                        help="log every trial to _tmp/er_runs/supervisor.log")
    args = parser.parse_args(argv)
    args.trial_seconds = max(1.0, args.trial_seconds)
    args.yaw_list = _number_list(args.yaw_list)
    args.noise_list = _number_list(args.noise_list)
    args.mazes = [maze.strip().upper() for maze in args.mazes.split(",") if maze.strip()]
    if any(maze not in ("A", "B") for maze in args.mazes):
        parser.error("--mazes must contain only A and/or B")
    return args


def _number_list(text):
    return [float(value) for value in text.replace(",", " ").split()]


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    args = parse_args(argv)
    print(f"[er] supervisor mode={args.mode} args={argv}", flush=True)
    session = None
    try:
        session = ERSession(args)
        if args.mode == "train":
            session.train()
        elif args.mode == "eval":
            session.evaluate()
        else:
            session.demo()
    except BaseException:
        import traceback
        traceback.print_exc()
        print(traceback.format_exc(), file=sys.stderr, flush=True)
        error_path = PROJECT_ROOT / "_tmp" / "er_runs" / "supervisor_error.txt"
        error_path.parent.mkdir(parents=True, exist_ok=True)
        error_path.write_text(traceback.format_exc(), encoding="utf-8")
        raise
    finally:
        if session is not None:
            # Give the controller pipes a moment to flush the last line before
            # Webots tears the simulation down.
            time.sleep(0.5)
            session.supervisor.simulationQuit(0)


if __name__ == "__main__":
    main()

# reviewed by Renjie Li in 26/12/10 18:39
