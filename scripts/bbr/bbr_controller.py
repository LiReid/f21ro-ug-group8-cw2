"""Behaviour-based controller for the T-maze (task-flow / subsumption style).

The robot has to solve two variants of the same maze:

* T-maze A: no black mark  -> turn left at the T-junction.
* T-maze B: black mark     -> turn right at the T-junction.

Instead of storing "I saw the mark, therefore turn right" in a flag, the
mark only triggers a *seek-right-wall* behaviour.  That behaviour physically
moves the robot right until the right wall is clearly nearer than the left
one.  FOLLOW_LEFT and FOLLOW_RIGHT are separate behaviours: while both walls
are visible, the one on the nearer side is active, so after the seek
FOLLOW_RIGHT is active.  At the T-junction both side readings saturate and the
active follower simply persists; it enables the turn behaviour of its own side.
The cue is held in the robot's lateral position while in the corridor, and in
the persisting activation of a follower from losing the walls to the turn.

Task flow (see README.md):

    start -> wall-follow nearer wall ---> black mark? ---> seek right wall
             |                                                |
             |                                                v
             +---------------- T-junction ---------> wall-follow nearer wall
                                  |
                                  v
                            turn left/right
                                  |
                                  v
                             wall-follow
                                  |
                                  v
                                stop
"""

import sys
from typing import Callable, Optional, Tuple

from scripts.webot import MAX_SPEED, WebotRobot

# <tuning>
# Distance thresholds are in metres (the Webots proximity sensors return
# distance after raw2distance()).  The corridor in the supplied world is
# only ~0.107 m wide, so a wall-following offset of 0.1 m is impossible.
BLACK_THRESHOLD = 600.0  # gs value: white ~850, black mark ~300
BLACK_MIN_SUM = 300.0  # reject the all-zero reading of an uninitialised sensor
STARTUP_TIME = 0.2  # s, let Webots initialise all sensors before deciding
FOLLOW_TARGET = 0.021  # m, desired side-sensor distance while following
SEEK_TARGET = 0.016  # m, desired right-sensor distance while seeking
SIDE_OPEN = 0.060  # m, side distance above this = no wall / opening
FRONT_BLOCK = 0.065  # m, front distance below this = obstacle ahead
ADVANCE_FRONT = 0.030  # m, stop the junction advance when this close
STOP_FRONT = 0.040  # m, close front + both sides = end of an arm
STOP_HARD_FRONT = 0.020  # m, emergency stop even if the front is not flat
STOP_FRONT_BALANCE = 0.012  # m, the two front readings must match (flat wall)
STOP_SIDE = 0.060  # m, close side during the stop check
MAX_ADVANCE_TIME = 2.0  # s, safety limit for the junction advance

BASE_SPEED = MAX_SPEED / 4.5  # rad/s, normal cruising speed
SEEK_SPEED = MAX_SPEED / 5.0  # rad/s, slower while crossing to the right wall
TURN_SPEED = MAX_SPEED / 3.0  # rad/s, wheel speed while rotating in place

START_SPIN_SPEED = 1.2  # rad/s, wheel speed while rotating left at the start
START_LEAN_LEFT = 1.1  # rad/s, left wheel while leaning towards the left wall
START_LEAN_RIGHT = 1.4  # rad/s, right wheel while leaning towards the left wall
START_FRONT_CLEAR = 0.066  # m, both front sensors above this = facing up the stem
START_MARGIN = 0.006  # m, left wall must be clearly nearer before START ends

FOLLOW_KP = 20.0  # rad/s per metre of lateral error
FOLLOW_KD = 50.0  # rad/s per (metre/second) of error rate
SEEK_KP = 10.0
SEEK_KD = 20.0
SEEK_HANDOFF_MARGIN = 0.004  # m, right wall must be clearly nearer at hand-over
TURN_TIME = 1.15  # s, 90 deg at TURN_SPEED (calibrated in Webots)
# </tuning>

LEFT = "left"
RIGHT = "right"

# Sensor layout of the e-puck (see scripts/webot/robot.py):
#   d5 = left side (90 deg), d2 = right side (90 deg)
#   d0/d7 = front right / front left (-17 / +17 deg)
SIDE_SENSOR = {LEFT: "d5", RIGHT: "d2"}
FRONT_SENSORS = ("d0", "d7")


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def front_distance(data: dict) -> float:
    """Closest reading of the two front-facing sensors."""
    return min(data[name] for name in FRONT_SENSORS)


def side_distance(data: dict, side: str) -> float:
    return data[SIDE_SENSOR[side]]


def near_side(data: dict) -> Optional[str]:
    """The side with the smaller distance, or None if there is no comparison.

    This is the *sign* of the sensor expression ``d5 - d2``: negative means
    the left wall is nearer, positive means the right wall is nearer.  If one
    side is open there is no meaningful comparison, so ``None`` is returned.
    """
    d_left = data["d5"]
    d_right = data["d2"]
    if d_left >= SIDE_OPEN or d_right >= SIDE_OPEN:
        return None
    return LEFT if d_left < d_right else RIGHT


def black_detected(data: dict) -> bool:
    """True while the black floor mark is under the ground sensors.

    The sum check rejects the first control steps, where Webots may still
    report all three ground sensors as zero before they are initialised.
    """
    readings = (data["gs0"], data["gs1"], data["gs2"])
    return bool(min(readings) < BLACK_THRESHOLD and sum(readings) > BLACK_MIN_SUM)


# base class
class Action:
    def __init__(self, name: str, priority: int):
        self.name = name
        self.priority = priority

    def update(self, data: dict) -> None:
        # Called every step for every action, even while it is suppressed.
        pass

    def activation(self, data: dict) -> float:
        return 0.0

    def enter(self, data: dict) -> None:
        # Called once when this action takes control.
        pass

    def step(self, data: dict) -> Tuple[float, float]:
        return 0.0, 0.0

    def exit(self) -> None:
        # Called once when a higher-priority action takes over.
        pass


class ActionManager:
    def __init__(self, actions: list, sense: Callable[[], Optional[dict]],
                 actuate: Callable[[float, float], None]):
        self.actions = sorted(actions, key=lambda action: action.priority, reverse=True)
        self.sense = sense
        self.actuate = actuate
        self.current: Optional[Action] = None

    def select(self, data: dict) -> Action:
        for action in self.actions:
            if action.activation(data) > 0.5:
                return action
        return self.actions[-1]  # IDLE

    def tick(self, data: dict) -> Tuple[float, float]:
        for action in self.actions:
            action.update(data)
        action = self.select(data)
        if action is not self.current:
            if self.current is not None:
                self.current.exit()
            action.enter(data)
            print(f"[bbr] action -> {action.name}", flush=True)
            self.current = action
        return action.step(data)

    def run(self) -> None:
        started = False
        for data in iter(self.sense, None):  # sense() returns None at shutdown
            if not started:
                if data["t"] < STARTUP_TIME:
                    self.actuate(0.0, 0.0)
                    continue
                started = True
            left, right = self.tick(data)
            self.actuate(left, right)


class StartAction(Action):
    """Remove the dependence on the initial pose.

    Rotate left until the robot faces up the stem, then lean left until the
    left wall is clearly nearer.  ``phase`` only records start-up progress; it
    carries no marker or turn information.
    """

    ROTATE = "rotate"
    LEAN = "lean"
    DONE = "done"

    def __init__(self):
        super().__init__("START", 200)
        self.phase = self.ROTATE

    def activation(self, data: dict) -> float:
        if self.phase == self.ROTATE:
            front_clear = front_distance(data) > START_FRONT_CLEAR
            both_walls = data["d2"] < SIDE_OPEN and data["d5"] < SIDE_OPEN
            if front_clear and both_walls and data["d6"] <= data["d1"]:
                self.phase = self.LEAN
        if self.phase == self.LEAN and data["d5"] + START_MARGIN < data["d2"]:
            self.phase = self.DONE
        return 0.0 if self.phase == self.DONE else 1.0

    def step(self, data: dict) -> Tuple[float, float]:
        if self.phase == self.ROTATE:
            return -START_SPIN_SPEED, START_SPIN_SPEED
        return START_LEAN_LEFT, START_LEAN_RIGHT


class FollowAction(Action):
    """PD wall following along one fixed side.

    The follower on the nearer side is active.  Without a usable comparison
    (opening / T-junction) the activation persists and the robot drives
    straight on.
    """

    def __init__(self, side: str, active: bool):
        super().__init__(f"FOLLOW_{side.upper()}", 20)
        self.side = side
        self.active = active
        self.previous_error = 0.0
        self.previous_time: Optional[float] = None
        self.filtered_derivative = 0.0

    def update(self, data: dict) -> None:
        nearer = near_side(data)
        if nearer is not None:
            self.active = nearer == self.side

    def activation(self, data: dict) -> float:
        return 1.0 if self.active else 0.0

    def _reset(self, error: float, now: float) -> None:
        self.previous_error = error
        self.previous_time = now
        self.filtered_derivative = 0.0

    def enter(self, data: dict) -> None:
        self._reset(side_distance(data, self.side) - FOLLOW_TARGET, data["t"])

    def step(self, data: dict) -> Tuple[float, float]:
        if near_side(data) is None:
            self._reset(0.0, data["t"])
            return BASE_SPEED, BASE_SPEED

        error = side_distance(data, self.side) - FOLLOW_TARGET
        now = data["t"]
        dt = max(1e-3, now - (self.previous_time or now))
        raw_derivative = clamp((error - self.previous_error) / dt, -0.5, 0.5)
        # low-pass the numerical derivative: the distance sensors are quantised
        self.filtered_derivative = 0.8 * self.filtered_derivative + 0.2 * raw_derivative
        self.previous_error = error
        self.previous_time = now

        correction = clamp(FOLLOW_KP * error + FOLLOW_KD * self.filtered_derivative,
                           -0.9 * BASE_SPEED, 0.9 * BASE_SPEED)
        if self.side == LEFT:
            left = BASE_SPEED - correction
            right = BASE_SPEED + correction
        else:
            left = BASE_SPEED + correction
            right = BASE_SPEED - correction
        return clamp(left, 0.0, MAX_SPEED), clamp(right, 0.0, MAX_SPEED)


class SeekRightAction(Action):
    """Black mark -> make the right-hand wall the nearer wall.

    This is a persistent behaviour: it stays active after the mark has been
    passed until the right wall is actually closer than the left one.  It does
    not set a "turn right" flag; the ordinary wall-following behaviour simply
    sees a nearer right wall afterwards.
    """

    def __init__(self):
        super().__init__("SEEK_RIGHT_WALL", 60)
        self.seeking = False
        self.reached = False
        self.previous_error = 0.0
        self.previous_time: Optional[float] = None
        self.filtered_derivative = 0.0

    def activation(self, data: dict) -> float:
        if self.seeking:
            if data["d2"] < SEEK_TARGET + 0.004:
                self.reached = True
            if (self.reached
                    and not black_detected(data)
                    and data["d2"] + SEEK_HANDOFF_MARGIN < data["d5"]):
                self.seeking = False
                print("[bbr] seek complete -> right wall is nearer", flush=True)
                return 0.0
            return 1.0
        if black_detected(data):
            self.seeking = True
            self.reached = False
            return 1.0
        return 0.0

    def enter(self, data: dict) -> None:
        self.previous_error = data["d2"] - SEEK_TARGET
        self.previous_time = data["t"]
        self.filtered_derivative = 0.0

    def step(self, data: dict) -> Tuple[float, float]:
        error = data["d2"] - SEEK_TARGET
        now = data["t"]
        dt = max(1e-3, now - (self.previous_time or now))
        raw_derivative = clamp((error - self.previous_error) / dt, -0.5, 0.5)
        self.filtered_derivative = 0.8 * self.filtered_derivative + 0.2 * raw_derivative
        self.previous_error = error
        self.previous_time = now

        correction = clamp(SEEK_KP * error + SEEK_KD * self.filtered_derivative,
                           -0.6 * SEEK_SPEED, 0.6 * SEEK_SPEED)
        # Turning right means the left wheel is faster than the right one.
        left = SEEK_SPEED + correction
        right = SEEK_SPEED - correction
        return clamp(left, 0.0, MAX_SPEED), clamp(right, 0.0, MAX_SPEED)


class TurnAction(Action):
    """Junction procedure: advance into the crossbar, then rotate 90 deg.

    There is one instance per direction.  It is enabled by the follower of the
    same side and inhibited while the opposite turn is running.
    """

    ADVANCE = "advance"
    ROTATE = "rotate"
    DONE = "done"

    def __init__(self, follower: FollowAction, priority: int):
        super().__init__(f"TURN_{follower.side.upper()}", priority)
        self.follower = follower
        self.rival: Optional["TurnAction"] = None  # opposite turn, set in build_actions()
        self.phase = self.DONE
        self.started_at = 0.0

    @property
    def running(self) -> bool:
        return self.phase != self.DONE

    def _junction_ahead(self, data: dict) -> bool:
        return (front_distance(data) < FRONT_BLOCK
                and side_distance(data, LEFT) >= SIDE_OPEN
                and side_distance(data, RIGHT) >= SIDE_OPEN)

    def activation(self, data: dict) -> float:
        if self.running:
            return 1.0
        inhibited = self.rival is not None and self.rival.running
        if self.follower.active and not inhibited and self._junction_ahead(data):
            self.phase = self.ADVANCE
            self.started_at = data["t"]
            return 1.0
        return 0.0

    def step(self, data: dict) -> Tuple[float, float]:
        elapsed = data["t"] - self.started_at

        if self.phase == self.ADVANCE:
            # Move far enough into the crossbar to rotate without clipping
            # the stem's end walls.
            if front_distance(data) <= ADVANCE_FRONT or elapsed >= MAX_ADVANCE_TIME:
                self.phase = self.ROTATE
                self.started_at = data["t"]
            return BASE_SPEED, BASE_SPEED

        if self.phase == self.ROTATE:
            if elapsed >= TURN_TIME:
                self.phase = self.DONE
                return 0.0, 0.0
            if self.follower.side == LEFT:
                return -TURN_SPEED, TURN_SPEED
            return TURN_SPEED, -TURN_SPEED

        return 0.0, 0.0


class StopAction(Action):
    """End of an arm: front and both sides are blocked.  Latches."""

    def __init__(self):
        super().__init__("STOP", 50)
        self.stopped = False

    def activation(self, data: dict) -> float:
        if self.stopped:
            return 1.0
        # A flat wall straight ahead gives two similar front readings.  During
        # a diagonal approach to a side wall the two readings differ a lot, so
        # this avoids stopping while the robot is still steering to a wall.
        front_left = data["d7"]
        front_right = data["d0"]
        flat_and_close = (front_left < STOP_FRONT
                          and front_right < STOP_FRONT
                          and abs(front_left - front_right) < STOP_FRONT_BALANCE)
        very_close = front_left < STOP_HARD_FRONT and front_right < STOP_HARD_FRONT
        if ((flat_and_close or very_close)
                and side_distance(data, LEFT) < STOP_SIDE
                and side_distance(data, RIGHT) < STOP_SIDE):
            self.stopped = True
            print(f"[bbr] stop: front=({front_left:.3f},{front_right:.3f}) "
                  f"sides=({data['d5']:.3f},{data['d2']:.3f})", flush=True)
            return 1.0
        return 0.0

    def step(self, data: dict) -> Tuple[float, float]:
        return 0.0, 0.0


class IdleAction(Action):
    def __init__(self):
        super().__init__("IDLE", -1)

    def activation(self, data: dict) -> float:
        return 1.0

    def step(self, data: dict) -> Tuple[float, float]:
        return 0.0, 0.0


def build_actions() -> list:
    # Before the first valid comparison the default side is left.
    follow_left = FollowAction(LEFT, active=True)
    follow_right = FollowAction(RIGHT, active=False)
    turn_left = TurnAction(follow_left, 120)
    turn_right = TurnAction(follow_right, 121)
    turn_left.rival = turn_right
    turn_right.rival = turn_left
    return [
        StartAction(),
        turn_right,
        turn_left,
        SeekRightAction(),
        StopAction(),
        follow_left,
        follow_right,
        IdleAction(),
    ]


def main():
    robot = WebotRobot()
    ActionManager(build_actions(), sense=robot.sense, actuate=robot.actuate).run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
