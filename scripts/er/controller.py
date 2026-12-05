"""Webots controller for the evolved e-puck (ER part of CW2).

The robot has two modes:

* **supervised** - the supervisor sends ``genes`` and ``start`` messages and
  the robot streams back contact statistics.  This is how the GA evaluates
  every candidate inside Webots.
* **standalone** - ``--genome PATH --auto`` loads a saved genome and drives
  immediately, which is convenient for recording the demo video.

The controller never uses a GPS and never stores the marker or turn direction:
the only state is the evolved memory unit (plus the current hidden layer).

Communication protocol (strings over the e-puck emitter/receiver)
-----------------------------------------------------------------
supervisor -> robot
    ``config <noise_std> <seed>``  sensor-noise perturbation for this trial
                                   (plain text, or the JSON form accepted by
                                   the shared evaluator, see
                                   ``scripts/webot/README.md``)
    ``genes <id> <gene> <gene> ...``
    ``start <id>``
    ``stop``
robot -> supervisor
    ``ack <id>``
    ``started <id>``
    ``stats <steps> <touch> <close> <low_drive>``

Adapted from the F21RO Lab 4 ``epuck_python - ER`` starter (same device names,
32 ms time step, emitter/receiver channels) but with a recurrent network and
an explicit trial handshake.
"""

from __future__ import annotations

import json
import math
import random
import sys
from pathlib import Path

from .network import HIDDEN_UNITS, MAX_SPEED, MemoryController, genome_from_dict
from .sensors import TOUCH_RAW, CLOSE_RAW, sensor_vector_noisy
from scripts.webot.messages import parse_config  # shared config-message parser

TIME_STEP = 32
STATS_EVERY = 2
DEFAULT_MODEL = Path(__file__).resolve().parents[2] / "models" / "er" / "best_genome.json"


def clamp(value, low, high):
    return low if value < low else high if value > high else value


class ERController:
    def __init__(self):
        from controller import Robot

        self.robot = Robot()
        self.left_motor = self.robot.getDevice("left wheel motor")
        self.right_motor = self.robot.getDevice("right wheel motor")
        self.left_motor.setPosition(float("inf"))
        self.right_motor.setPosition(float("inf"))
        self.left_motor.setVelocity(0.0)
        self.right_motor.setVelocity(0.0)

        self.proximity = [self.robot.getDevice(f"ps{i}") for i in range(8)]
        for sensor in self.proximity:
            sensor.enable(TIME_STEP)
        self.ground = [self.robot.getDevice(f"gs{i}") for i in range(3)]
        for sensor in self.ground:
            sensor.enable(TIME_STEP)

        self.emitter = self.robot.getDevice("emitter")
        self.receiver = self.robot.getDevice("receiver")
        self.receiver.enable(TIME_STEP)

        self.network = None
        self.running = False
        self.trial_id = None
        self.noise_std = 0.0
        self.noise_rng = random.Random(0)

        self.steps = 0
        self.touch_steps = 0
        self.close_steps = 0
        self.low_drive_steps = 0
        self.last_command = (0.0, 0.0)

        self.auto_start = False
        self.start_delay = 0.30

    # ------------------------------------------------------------------ setup
    def load_genome(self, genome, trial_id=0):
        self.network = MemoryController(genome)
        self.network.reset()
        self.trial_id = trial_id
        self.running = False
        self._reset_stats()

    def _reset_stats(self):
        self.steps = 0
        self.touch_steps = 0
        self.close_steps = 0
        self.low_drive_steps = 0

    def _actuate(self, left, right):
        left = clamp(left, -MAX_SPEED, MAX_SPEED)
        right = clamp(right, -MAX_SPEED, MAX_SPEED)
        self.left_motor.setVelocity(left)
        self.right_motor.setVelocity(right)
        self.last_command = (left, right)

    # -------------------------------------------------------------- messaging
    def _send(self, text):
        self.emitter.send(text.encode("utf-8"))

    def _handle_message(self, message):
        # The shared evaluator may send the perturbation as JSON, the ER
        # supervisor as plain text; accept both with the shared parser.
        config = parse_config(message)
        if config is not None:
            self.noise_std = max(0.0, config[0])
            self.noise_rng = random.Random(config[1])
            return
        parts = message.split()
        if not parts:
            return
        kind = parts[0]
        if kind == "config" and len(parts) >= 3:
            self.noise_std = max(0.0, float(parts[1]))
            self.noise_rng = random.Random(int(parts[2]))
        elif kind == "genes" and len(parts) >= 2:
            trial_id = int(parts[1])
            genes = [float(value) for value in parts[2:]]
            self.load_genome(genes, trial_id)
            self._send(f"ack {trial_id}")
        elif kind == "start":
            self.running = True
            self._reset_stats()
            if self.network is not None:
                self.network.reset()
            self._send(f"started {self.trial_id}")
        elif kind == "stop":
            self.running = False
            self._actuate(0.0, 0.0)
            self._send_stats()

    def _poll_receiver(self):
        while self.receiver.getQueueLength() > 0:
            message = self.receiver.getString()
            self.receiver.nextPacket()
            self._handle_message(message)

    # --------------------------------------------------------------- sensing
    def _read_inputs(self):
        ground_raw = [sensor.getValue() for sensor in self.ground]
        proximity_raw = [sensor.getValue() for sensor in self.proximity]
        values = sensor_vector_noisy(ground_raw, proximity_raw,
                                     self.noise_std, self.noise_rng)
        return values, proximity_raw

    def _update_stats(self, proximity_raw, left, right):
        self.steps += 1
        peak = max(proximity_raw)
        if peak >= TOUCH_RAW:
            self.touch_steps += 1
        if peak >= CLOSE_RAW:
            self.close_steps += 1
        if abs(left) < 0.5 and abs(right) < 0.5:
            self.low_drive_steps += 1

    def _send_stats(self):
        ground = [sensor.getValue() for sensor in self.ground]
        state = self.network.state if self.network is not None else [0.0] * (1 + HIDDEN_UNITS)
        left, right = self.last_command
        payload = [
            str(self.steps), str(self.touch_steps), str(self.close_steps),
            str(self.low_drive_steps),
            *(f"{value:.1f}" for value in ground),
            *(f"{value:.4f}" for value in state),
            f"{left:.3f}", f"{right:.3f}",
        ]
        self._send("stats " + " ".join(payload))

    # ------------------------------------------------------------------- loop
    def run(self):
        while self.robot.step(TIME_STEP) != -1:
            self._poll_receiver()

            if self.auto_start and not self.running and self.network is not None:
                if self.robot.getTime() >= self.start_delay:
                    self.running = True
                    self._reset_stats()
                    self.network.reset()

            values, proximity_raw = self._read_inputs()

            if self.running and self.network is not None:
                left, right = self.network.step(values)
                self._actuate(left, right)
                self._update_stats(proximity_raw, left, right)
                if self.steps % STATS_EVERY == 0:
                    self._send_stats()
            else:
                self._actuate(0.0, 0.0)



def _arg_value(argv, flag):
    if flag in argv:
        index = argv.index(flag)
        if index + 1 < len(argv):
            return argv[index + 1]
    prefix = flag + "="
    for arg in argv:
        if arg.startswith(prefix):
            return arg[len(prefix):]
    return None


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    controller = ERController()

    auto = "--auto" in argv
    genome_path = _arg_value(argv, "--genome")
    if auto and genome_path is None:
        genome_path = str(DEFAULT_MODEL)
    if genome_path is not None:
        with open(genome_path, encoding="utf-8") as handle:
            data = json.load(handle)
        controller.load_genome(genome_from_dict(data), trial_id=-1)
        controller.auto_start = auto
        delay = _arg_value(argv, "--start-delay")
        if delay is not None:
            controller.start_delay = max(0.0, float(delay))
        print(f"[er] loaded genome={genome_path} auto_start={auto}", flush=True)
    else:
        print("[er] waiting for the ER supervisor", flush=True)

    controller.run()


if __name__ == "__main__":
    main()
