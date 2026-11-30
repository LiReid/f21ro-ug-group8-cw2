"""Closed-loop spiking controller for the e-puck T-maze."""

from __future__ import annotations

import argparse
import csv
from contextlib import ExitStack
from math import isfinite, sqrt
from pathlib import Path

from scripts.webot import MAX_SPEED, PS_MAX_RANGE, TIME_STEP, WebotRobot


SENSOR_FIELDS = ("t", *(f"d{i}" for i in range(8)), "gs0", "gs1", "gs2")
SIDE_OPEN = 0.060  # m
TURN_DISTANCE = 0.030  # m
STOP_DISTANCE = 0.040  # m
CRUISE_SPEED = 1.6  # rad/s
TURN_SPEED = MAX_SPEED / 3
TURN_STEPS = 36  # 1.152 s at the nominal turn speed
MOTOR_SUBSTEPS = 24
TRIAL_SECONDS = 60
GROUND_THRESHOLD = 600.0


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class LIFNeuron:
    """Integrate input, emit a spike at threshold and reset to zero."""

    def __init__(self, threshold: float = 1.0, leak: float = 0.8) -> None:
        self.threshold = threshold
        self.leak = leak
        self.voltage = 0.0
        self.before_reset = 0.0
        self.spike = 0

    def step(self, current: float) -> int:
        self.before_reset = max(0.0, self.leak * self.voltage + current)
        self.spike = int(self.before_reset >= self.threshold)
        self.voltage = 0.0 if self.spike else self.before_reset
        return self.spike


class TmazeSNN:
    """One instance holds the neural state for one trial."""

    def __init__(self, threshold: float = 1.0, motor_gain: float = 1.0) -> None:
        self.neurons = {
            name: LIFNeuron(threshold)
            for name in ("m1", "m2", "turn_left", "turn_right", "turned", "stop",
                         "drive", "steer_left", "steer_right")
        }
        self.neurons["turn_integrator"] = LIFNeuron(TURN_STEPS, leak=1.0)
        self.motor_gain = motor_gain

    def step(self, data: dict[str, float]) -> tuple[float, float]:
        neurons = self.neurons
        previous = {name: neuron.spike for name, neuron in neurons.items()}
        ground = (data["gs0"], data["gs1"], data["gs2"])
        cue = min(ground) < GROUND_THRESHOLD and sum(ground) > 0.0
        neurons["m1"].step(1.1 * (cue + previous["m2"]))
        neurons["m2"].step(1.1 * (cue + previous["m1"]))

        left_side, right_side = data["d5"], data["d2"]
        front_near, front_far = sorted((data["d0"], data["d7"]))
        both_sides = max(left_side, right_side) < SIDE_OPEN
        junction = min(left_side, right_side) >= SIDE_OPEN and front_near <= TURN_DISTANCE

        # Mutual excitation retains the cue. Its activity biases the two
        # junction neurons in opposite directions; each sustains its own turn.
        memory = (previous["m1"] + previous["m2"]) / 2
        turn_pulse = previous["turn_left"] + previous["turn_right"]
        junction_input = junction * (1 - turn_pulse)
        integrated = neurons["turn_integrator"].step(turn_pulse)
        turned = neurons["turned"].step(2.0 * (integrated + previous["turned"]))
        left_turn = neurons["turn_left"].step(
            1.6 * (previous["turn_left"] + junction_input * (1 - memory)) - 5.0 * turned
        )
        right_turn = neurons["turn_right"].step(
            1.6 * (previous["turn_right"] + junction_input * memory) - 5.0 * turned
        )

        end_wall = turned and both_sides and front_far < STOP_DISTANCE
        stop = neurons["stop"].step(2.0 * (end_wall + previous["stop"]))

        # The difference of the side ranges gives lateral error. Compare
        # each diagonal range with its parallel-wall prediction for heading.
        steering = 0.0
        if both_sides:
            lateral_error = right_side - left_side
            heading_error = 0.0
            if front_near > 0.05:
                sensor_radius = 0.033
                expected_left = sqrt(2) * (left_side + sensor_radius) - sensor_radius
                expected_right = sqrt(2) * (right_side + sensor_radius) - sensor_radius
                heading_error = (
                    (data["d1"] - min(expected_right, PS_MAX_RANGE))
                    - (data["d6"] - min(expected_left, PS_MAX_RANGE))
                )
            steering = clamp(10.0 * lateral_error + 18.0 * heading_error, -1.0, 1.0)

        # Update the motor population faster than the sensors. Count its
        # spikes over a single Webots step for a smoother velocity readout.
        drive_spikes = left_spikes = right_spikes = 0
        drive = (1 - stop) * (1 - left_turn - right_turn)
        for _ in range(MOTOR_SUBSTEPS):
            drive_spikes += neurons["drive"].step(1.1 * drive)
            left_spikes += neurons["steer_left"].step(drive * max(0.0, -steering))
            right_spikes += neurons["steer_right"].step(drive * max(0.0, steering))

        forward = CRUISE_SPEED * drive_spikes / MOTOR_SUBSTEPS
        correction = (right_spikes - left_spikes) / MOTOR_SUBSTEPS
        differential = correction + TURN_SPEED * (right_turn - left_turn)
        left = self.motor_gain * (forward + differential)
        right = self.motor_gain * (forward - differential)
        self.trace = {"drive_spikes": drive_spikes, "steer_left_spikes": left_spikes,
                      "steer_right_spikes": right_spikes}
        return clamp(left, -MAX_SPEED, MAX_SPEED), clamp(right, -MAX_SPEED, MAX_SPEED)

    def trace_row(self, data: dict[str, float], wheels: tuple[float, float]) -> dict:
        row = {name: data[name] for name in SENSOR_FIELDS}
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
        network.step({**clear, "gs1": 400.0 if marker else 900.0})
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


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--demo", action="store_true", help="Use synthetic sensor readings")
    mode.add_argument("--replay", type=Path, help="Use sensor samples from a closed-loop CSV")
    parser.add_argument("--trace", type=Path, help="Save sensors, neural activity and commands")
    parser.add_argument("--threshold", type=positive_float, default=1.0, help="LIF threshold")
    parser.add_argument("--motor-gain", type=positive_float, default=1.0,
                        help="Scale the decoded wheel velocities")
    args = parser.parse_args()
    if args.demo:
        run_demo(args.threshold, args.motor_gain)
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
