"""Four-neuron T-maze example. Run with --demo to exercise it without Webots."""

from __future__ import annotations

import argparse

from scripts.webot import MAX_SPEED, WebotRobot


BLACK_THRESHOLD = 600.0  # raw ground sensor reading
FRONT_WALL_DISTANCE = 0.04  # m
BASE_SPEED = 1.0  # rad/s
MOTOR_GAIN = 6.0  # rad/s per unit of filtered spike activity
RATE_DECAY = 0.8


class LIFNeuron:
    """A discrete leaky integrate-and-fire neuron with a zero reset potential."""

    def __init__(self) -> None:
        self.voltage = 0.0
        self.spike = 0

    def step(self, input_increment: float) -> int:
        self.voltage = 0.8 * self.voltage + input_increment
        self.spike = int(self.voltage >= 1.0)
        if self.spike:
            self.voltage = 0.0
        return self.spike


class TmazeSNN:
    """Start each trial with a fresh network and zero neural activity."""

    def __init__(self) -> None:
        self.m1 = LIFNeuron()
        self.m2 = LIFNeuron()
        self.motor_left = LIFNeuron()
        self.motor_right = LIFNeuron()
        self.rate_left = 0.0
        self.rate_right = 0.0

    def step(self, data: dict[str, float]) -> tuple[float, float]:
        black = min(data["gs0"], data["gs1"], data["gs2"]) < BLACK_THRESHOLD
        front_wall = max(data["d0"], data["d7"]) < FRONT_WALL_DISTANCE

        # Read both spikes before updating so feedback takes one step.
        m1_previous = self.m1.spike
        m2_previous = self.m2.spike
        memory_activity = (m1_previous + m2_previous) / 2
        self.m1.step(1.1 * black + 1.1 * m2_previous)
        self.m2.step(1.1 * black + 1.1 * m1_previous)

        # A front wall drives both motor neurons. Memory shifts the balance.
        left_input = 0.75 * front_wall + 0.65 * memory_activity
        right_input = 1.25 * front_wall - 0.65 * memory_activity
        left_spike = self.motor_left.step(0.2 * left_input)
        right_spike = self.motor_right.step(0.2 * right_input)

        self.rate_left = RATE_DECAY * self.rate_left + (1 - RATE_DECAY) * left_spike
        self.rate_right = RATE_DECAY * self.rate_right + (1 - RATE_DECAY) * right_spike
        differential = MOTOR_GAIN * (self.rate_left - self.rate_right)
        left = max(-MAX_SPEED, min(MAX_SPEED, BASE_SPEED + differential))
        right = max(-MAX_SPEED, min(MAX_SPEED, BASE_SPEED - differential))
        return left, right


def run_demo() -> None:
    """Run both cue conditions with synthetic ground and distance readings."""
    clear = {"gs0": 900, "gs1": 900, "gs2": 900, "d0": 0.07, "d7": 0.07}
    marker = {**clear, "gs1": 400}
    junction = {**clear, "d0": 0.03, "d7": 0.03}

    for label, first_reading in (("No marker", clear), ("Black marker", marker)):
        network = TmazeSNN()
        network.step(first_reading)
        for _ in range(64):
            corridor_wheels = network.step(clear)
        memory_spikes = (network.m1.spike, network.m2.spike)

        junction_wheels = [network.step(junction) for _ in range(32)]
        mean_left = sum(left for left, _ in junction_wheels) / len(junction_wheels)
        mean_right = sum(right for _, right in junction_wheels) / len(junction_wheels)
        print(f"{label}: memory spikes after 64 clear steps = {memory_spikes}")
        print(f"  Corridor wheels: {corridor_wheels}")
        print(f"  Mean junction wheels: ({mean_left:.2f}, {mean_right:.2f}) rad/s")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demo", action="store_true", help="Use synthetic sensor readings")
    if parser.parse_args().demo:
        run_demo()
        return

    robot = WebotRobot()
    network = TmazeSNN()
    for data in iter(robot.sense, None):
        robot.actuate(*network.step(data))


if __name__ == "__main__":
    main()
