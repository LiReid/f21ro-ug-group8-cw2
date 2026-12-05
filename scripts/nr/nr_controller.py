"""Closed-loop spiking controller for the e-puck T-maze."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from contextlib import ExitStack
from math import isfinite
from pathlib import Path

from scripts.webot import MAX_SPEED, PS_MAX_RANGE, TIME_STEP, WebotRobot

SENSOR_FIELDS = ("t", *(f"d{i}" for i in range(8)), "gs0", "gs1", "gs2")
TURN_SPEED = MAX_SPEED / 3
MOTOR_SUBSTEPS = 24
TRIAL_SECONDS = 60


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class LIFNeuron:
    """Discrete LIF with hard reset, or subtractive reset for motor coding."""

    def __init__(self, threshold: float = 1.0, leak: float = 0.8,
                 soft_reset: bool = False) -> None:
        self.threshold = threshold
        self.leak = leak
        self.voltage = 0.0
        self.before_reset = 0.0
        self.spike = 0
        self.soft_reset = soft_reset

    def step(self, current: float) -> int:
        if self.soft_reset:
            # One spike per substep represents a saturated firing rate;
            # excess current must not accumulate an unbounded motor backlog.
            current = min(current, self.threshold)
        self.before_reset = max(0.0, self.leak * self.voltage + current)
        self.spike = int(self.before_reset >= self.threshold)
        self.voltage = (self.before_reset - self.threshold if self.soft_reset else 0.0) \
            if self.spike else self.before_reset
        return self.spike


class TmazeSNN:
    """One instance holds the neural state for one trial."""

    def __init__(self, threshold: float = 1.0, motor_gain: float = 1.0) -> None:
        if not isfinite(threshold) or threshold <= 0:
            raise ValueError("threshold must be finite and positive")
        if not isfinite(motor_gain) or motor_gain <= 0:
            raise ValueError("motor_gain must be finite and positive")
        self.threshold = threshold
        self.neurons = {
            name: LIFNeuron(threshold)
            for name in ("m1", "m2", "turn_left", "turn_right", "turned", "stop")
        }
        self.neurons["cue"] = LIFNeuron(threshold, leak=0.92)
        self.neurons["junction"] = LIFNeuron(threshold, leak=0.0)
        self.neurons["aligned"] = LIFNeuron(threshold, leak=0.0)
        for name in ("motor_left", "motor_right"):
            self.neurons[name] = LIFNeuron(threshold, leak=1.0, soft_reset=True)
        self.motor_gain = motor_gain

    def step(self, data: dict[str, float]) -> tuple[float, float]:
        neurons = self.neurons
        previous = {name: neuron.spike for name, neuron in neurons.items()}
        # Physical readings become bounded currents, with no Boolean cue,
        # junction or heading decision outside the neural dynamics.
        blackness = sum(clamp((900.0 - data[f"gs{i}"]) / 530.0, 0.0, 1.0)
                        for i in range(3)) / 3.0
        openness = [clamp(data[f"d{i}"] / PS_MAX_RANGE, 0.0, 1.0) for i in range(8)]
        front_close = 1.0 - (openness[0] + openness[7]) / 2.0
        left_close, right_close = 1.0 - openness[5], 1.0 - openness[2]
        scale = self.threshold
        cue = neurons["cue"].step(0.22 * blackness)
        memory_input = cue + previous["m1"] + previous["m2"]
        neurons["m1"].step(scale * 1.1 * memory_input)
        neurons["m2"].step(scale * 1.1 * memory_input)
        memory = max(previous["m1"], previous["m2"])
        junction = neurons["junction"].step(
            1.6 * (openness[5] + openness[2]) + 1.4 * front_close - 3.0
        )
        # Alignment combines an open front with summed side-wall currents.
        # There is no fixed turn duration, wheel-odometry or pose feedback.
        aligned = neurons["aligned"].step(
            4.0 * (1.0 - front_close + left_close + right_close - 1.36)
        )
        turn_pulse = previous["turn_left"] + previous["turn_right"]
        turned = neurons["turned"].step(scale * (
                1.1 * aligned + 1.1 * turn_pulse - 1.1 + 2.2 * previous["turned"]
        ))
        left_turn = neurons["turn_left"].step(scale * (
                1.2 * junction - 2.0 * memory + 1.2 * previous["turn_left"]
                - 4.0 * turned - 4.0 * previous["turn_right"]
        ))
        right_turn = neurons["turn_right"].step(scale * (
                1.2 * junction + 1.2 * memory - 1.2 + 1.2 * previous["turn_right"]
                - 4.0 * turned - 4.0 * previous["turn_left"]
        ))
        stop = neurons["stop"].step(
            2.5 * (front_close + left_close + right_close - 1.60)
            + scale * (2.0 * previous["stop"] + 4.0 * (turned - 1))
        )

        # Signed sensor-to-motor synapses perform wall following. Their
        # currents, rather than a geometric steering command, drive LIFs.
        steering_current = (0.28 * (openness[2] - openness[5])
                            + 0.56 * (openness[1] - openness[6]))
        tonic_current = 0.85 - 0.35 * front_close
        inhibition = scale * 5.0 * (stop + left_turn + right_turn)
        left_spikes = right_spikes = 0
        for _ in range(MOTOR_SUBSTEPS):
            left_spikes += neurons["motor_left"].step(
                tonic_current + steering_current - inhibition)
            right_spikes += neurons["motor_right"].step(
                tonic_current - steering_current - inhibition)
        differential = TURN_SPEED * (right_turn - left_turn)
        left = self.motor_gain * (MAX_SPEED * left_spikes / MOTOR_SUBSTEPS + differential)
        right = self.motor_gain * (MAX_SPEED * right_spikes / MOTOR_SUBSTEPS - differential)
        self.trace = {"motor_left_spikes": left_spikes, "motor_right_spikes": right_spikes,
                      "blackness_current": blackness, "steering_current": steering_current}
        return clamp(left, -MAX_SPEED, MAX_SPEED), clamp(right, -MAX_SPEED, MAX_SPEED)

    def trace_row(self, data: dict[str, float], wheels: tuple[float, float]) -> dict:
        row = {name: data[name] for name in SENSOR_FIELDS}
        row.update({f"ps{i}": data[f"ps{i}"] for i in range(8) if f"ps{i}" in data})
        for name, neuron in self.neurons.items():
            row[f"{name}_voltage"] = neuron.before_reset
            row[f"{name}_spike"] = neuron.spike
        return {**row, **self.trace, "left_command": wheels[0], "right_command": wheels[1]}


def run_demo(threshold: float, motor_gain: float) -> None:
    clear = {name: PS_MAX_RANGE for name in SENSOR_FIELDS}
    clear.update(t=0.0, gs0=900.0, gs1=900.0, gs2=900.0, d2=0.025, d5=0.025)
    junction = {**clear, "d0": 0.029, "d7": 0.029, "d2": 0.07, "d5": 0.07}

    for marker in (False, True):
        network = TmazeSNN(threshold, motor_gain)
        for _ in range(16):
            network.step({**clear, **{f"gs{i}": 400.0 if marker else 900.0 for i in range(3)}})
        for _ in range(64):
            network.step(clear)
        memory = tuple(network.neurons[name].spike for name in ("m1", "m2"))
        left, right = network.step(junction)
        print(f"Marker={marker}, memory after 64 clear steps={memory}, "
              f"junction wheels=({left:.2f}, {right:.2f}) rad/s")


def positive_float(value: str) -> float:
    number = float(value)
    if not isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("Expected a finite positive number")
    return number


def parse_trial_message(raw: str) -> dict | None:
    """Ignore unrelated/malformed traffic on the shared supervisor channel."""
    try:
        message = json.loads(raw)
    except (json.JSONDecodeError, TypeError):
        return None
    if not isinstance(message, dict):
        return None
    command = message.get("command")
    if command not in ("reset", "start", "stop"):
        return None
    if command in ("reset", "start"):
        # bool is an int subclass, but is not a valid trial identifier.
        if type(message.get("trial_id")) is not int or message["trial_id"] < 0:
            return None
    return message


def run_supervised(threshold: float, motor_gain: float) -> None:
    """Expose trial reset/start/stop and timestamped neural telemetry.

    No maze labels, robot pose or desired direction enter the network.
    """
    robot = WebotRobot()
    emitter = robot._robot.getDevice("emitter")
    network = TmazeSNN(threshold, motor_gain)
    running = False
    trial_id = None
    while (data := robot.sense()) is not None:
        for raw in robot.drain_messages():
            message = parse_trial_message(raw)
            if message is None:
                continue
            command = message["command"]
            if command == "reset":
                running = False
                trial_id = message["trial_id"]
                network = TmazeSNN(threshold, motor_gain)
                robot.actuate(0.0, 0.0)
                emitter.send(json.dumps({"ack": trial_id}).encode("utf-8"))
            elif command == "start" and message["trial_id"] == trial_id:
                running = True
                emitter.send(json.dumps({"started": trial_id, "sample_time": data["t"],
                                         "applied_noise_std": robot._noise_std,
                                         "rng_state_sha256": hashlib.sha256(
                                             repr(robot._noise_rng.getstate()).encode("ascii")).hexdigest()}).encode(
                    "utf-8"))
            elif command == "stop":
                running = False
        if running:
            wheels = network.step(data)
            robot.actuate(*wheels)
            emitter.send(json.dumps({"trial_id": trial_id,
                                     "row": network.trace_row(data, wheels)}).encode("utf-8"))
        else:
            robot.actuate(0.0, 0.0)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--demo", action="store_true", help="Use synthetic sensor readings")
    mode.add_argument("--supervised", action="store_true", help="Wait for trial messages")
    mode.add_argument("--replay", type=Path, help="Use sensor samples from a closed-loop CSV")
    parser.add_argument("--trace", type=Path, help="Save sensors, neural activity and commands")
    parser.add_argument("--threshold", type=positive_float, default=1.0, help="LIF threshold")
    parser.add_argument("--motor-gain", type=positive_float, default=1.0,
                        help="Scale the decoded wheel velocities")
    args = parser.parse_args()
    if args.demo:
        run_demo(args.threshold, args.motor_gain)
        return
    if args.supervised:
        run_supervised(args.threshold, args.motor_gain)
        return

    if args.replay and args.trace and args.replay.resolve() == args.trace.resolve():
        parser.error("--replay and --trace must be different files")

    network = TmazeSNN(args.threshold, args.motor_gain)
    with ExitStack() as files:
        robot = None
        if args.replay:
            source = files.enter_context(args.replay.open(encoding="utf-8", newline=""))
            readings = csv.DictReader(source)
            if not set(SENSOR_FIELDS).issubset(readings.fieldnames or ()):
                parser.error("Replay CSV is missing required sensor columns")
            samples = ({name: float(row[name]) for name in SENSOR_FIELDS} for row in readings)
        else:
            robot = WebotRobot()
            samples = iter(robot.sense, None)

        destination = None
        writer = None
        if args.trace:
            destination = files.enter_context(args.trace.open("w", encoding="utf-8", newline=""))

        for data in samples:
            if robot is not None:
                if data["t"] >= TRIAL_SECONDS:
                    robot.actuate(0.0, 0.0)
                    continue
                if data["t"] <= TIME_STEP / 1000:
                    # Allow one control step for Webots to initialise the sensors.
                    continue
            wheels = network.step(data)
            if robot is not None:
                robot.actuate(*wheels)
            if destination is not None:
                row = network.trace_row(data, wheels)
                if writer is None:
                    writer = csv.DictWriter(destination, fieldnames=list(row))
                    writer.writeheader()
                writer.writerow(row)
                destination.flush()


if __name__ == "__main__":
    main()
