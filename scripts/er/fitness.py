"""Fitness function and T-maze geometry.

The supervisor owns the trial because it can read the e-puck pose without
adding a GPS node to the robot.  A trial is turned into a small record of
pose/contact statistics; this module converts that record into the scalar
fitness used by the GA and into the metrics reported in the evaluation tables.

Fitness has four parts (all documented in the README):

1. a potential that rewards progress down the stem and into the *correct*
   arm, and penalises entering the wrong arm;
2. a large bonus for reaching the reward zone, plus a completion-time bonus;
3. a penalty for entering the wrong arm;
4. contact / low-drive penalties that discourage pushing along walls or
   spinning on the spot.

Everything is relative to the prescribed start pose and the fixed maze, so the
fitness is comparable between T-maze A and T-maze B.
"""

from __future__ import annotations

from dataclasses import dataclass, field

# Prescribed start pose from the Lab 4 supervisor (do not change).
START_X = 0.007
START_Z = 0.350
START_ROTATION = (-0.5, 0.5, 0.5, 2.09)

# Maze geometry used only for scoring; the world itself is not modified.
JUNCTION_Z = -0.080
CROSSBAR_Z_MIN = -0.400
GOAL_ABS_X = 0.360
WRONG_ARM_X = 0.180

# Reward-zone box (both arms): |x| >= 0.30 and the crossbar depth.
SUCCESS_ABS_X = 0.300


@dataclass
class TrialMetrics:
    maze: str = "A"  # "A" (turn left) or "B" (turn right)
    side: int = -1  # required x sign: -1 left, +1 right
    success: bool = False
    success_time: float = 0.0
    wrong_turn: bool = False
    phi: float = 0.0
    steps: int = 0
    path_length: float = 0.0
    touch_steps: int = 0
    close_steps: int = 0
    low_drive_steps: int = 0
    final_x: float = START_X
    final_z: float = START_Z
    fitness: float = 0.0
    timed_out: bool = False
    stuck: bool = False
    trace: list = field(default_factory=list)

    def as_row(self):
        return {
            "maze": self.maze,
            "side": self.side,
            "success": int(self.success),
            "success_time": round(self.success_time, 3),
            "wrong_turn": int(self.wrong_turn),
            "phi": round(self.phi, 4),
            "steps": self.steps,
            "path_length": round(self.path_length, 4),
            "touch_steps": self.touch_steps,
            "close_steps": self.close_steps,
            "low_drive_steps": self.low_drive_steps,
            "final_x": round(self.final_x, 4),
            "final_z": round(self.final_z, 4),
            "fitness": round(self.fitness, 3),
            "timed_out": int(self.timed_out),
            "stuck": int(self.stuck),
        }


def clamp(value, low, high):
    return low if value < low else high if value > high else value


def potential(x, z, side):
    """Navigation potential in roughly [-0.1, 1.0]."""
    if z >= JUNCTION_Z:
        progress = clamp((START_Z - z) / (START_Z - JUNCTION_Z), 0.0, 1.0)
        return 0.45 * progress
    arm = clamp((abs(x) - 0.020) / (GOAL_ABS_X - 0.020), 0.0, 1.0)
    if side * x > 0.0:
        return 0.45 + 0.55 * arm
    return 0.45 - 0.55 * arm


def is_success(x, z, side, threshold=SUCCESS_ABS_X):
    return (
        side * x > 0.0
        and abs(x) >= threshold
        and CROSSBAR_Z_MIN <= z <= -0.050
    )


def is_wrong_turn(x, z, side):
    return side * x < 0.0 and abs(x) >= WRONG_ARM_X and z <= -0.050


def score(metrics, trial_seconds):
    """Scalar fitness: higher is better, roughly [-100, +190]."""
    value = 60.0 * metrics.phi
    if metrics.success:
        speed = 1.0 - clamp(metrics.success_time / max(trial_seconds, 1e-6), 0.0, 1.0)
        value += 100.0 + 30.0 * speed
    if metrics.wrong_turn:
        value -= 50.0
    value -= 0.35 * metrics.touch_steps
    value -= 0.01 * metrics.close_steps
    value -= 0.05 * metrics.low_drive_steps
    value -= 2.0  # small constant time cost, so dawdling never wins
    return value
