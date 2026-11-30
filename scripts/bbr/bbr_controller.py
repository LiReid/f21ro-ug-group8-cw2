"""Behaviour-based controller for the T-maze (task-flow / subsumption style).

The robot has to solve two variants of the same maze:

* T-maze A: no black mark  -> turn left at the T-junction.
* T-maze B: black mark     -> turn right at the T-junction.

Instead of storing "I saw the mark, therefore turn right" in a flag, the
mark only triggers a *seek-right-wall* behaviour.  That behaviour physically
moves the robot right until the right wall is clearly nearer than the left
one.  The ordinary wall-following behaviour compares the two side distances
every control step and follows the nearer wall, so after the seek it naturally
follows the right wall.  At the T-junction both side readings saturate and the
wall-following behaviour keeps its last tracked side; the junction behaviour
turns towards that side.  The marker information is therefore held in the
robot's position relative to the walls, not in a marker/turn/side variable.

Task flow (see README.md):

    start / wall-follow nearer wall ---> black mark? ---> seek right wall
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
SIDE_HYSTERESIS = 0.006  # m, do not swap sides for a tiny distance change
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


def black_detected(data: dict) -> bool:
    """True while the black floor mark is under the ground sensors.

    The sum check rejects the first control steps, where Webots may still
    report all three ground sensors as zero before they are initialised.
    """
    readings = (data["gs0"], data["gs1"], data["gs2"])
    return min(readings) < BLACK_THRESHOLD and sum(readings) > BLACK_MIN_SUM


class Action:
    """A behaviour in the subsumption hierarchy.

    ``activation`` is evaluated every control step.  The controller runs the
    highest-priority action whose activation is high.  Actions may keep their
    own activation latched (a persistent behaviour), which is allowed by the
    coursework rules; what is *not* allowed is storing the marker or the
    required turn in a separate memory variable.
    """

    def __init__(self, name: str, priority: int):
        self.name = name
        self.priority = priority

    def activation(self, data: dict) -> float:
        return 0.0

    def enter(self, data: dict) -> None:
        """Called once when this action takes control."""

    def step(self, data: dict) -> Tuple[float, float]:
        return 0.0, 0.0

    def exit(self) -> None:
        """Called once when a higher-priority action takes over."""


class SubsumptionController:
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
        return self.actions[-1]  # IDLE is the always-active fallback

    def tick(self, data: dict) -> Tuple[float, float]:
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


class WallFollowAction(Action):
    """PD control of the distance to the *nearer* wall.

    The side is not set by the black-mark behaviour.  It is recomputed from
    the two side sensors: whichever wall is closer is followed.  When one or
    both sides are open (e.g. in the middle of the T-junction) the side is
    kept, because there is no wall distance to compare; this persistence is
    the behaviour activation that the junction turn later uses.
    """

    def __init__(self):
        super().__init__("WALL_FOLLOW", 20)
        self.side: Optional[str] = None
        self.previous_error = 0.0
        self.previous_time: Optional[float] = None
        self.filtered_derivative = 0.0

    def activation(self, data: dict) -> float:
        return 1.0  # the default behaviour whenever nothing else subsumes it

    def _update_side(self, data: dict) -> None:
        d_left = side_distance(data, LEFT)
        d_right = side_distance(data, RIGHT)

        if d_left >= SIDE_OPEN or d_right >= SIDE_OPEN:
            if self.side is not None:
                return  # opening: keep the side used before the opening
            if d_left >= SIDE_OPEN and d_right < SIDE_OPEN:
                self.side = RIGHT
            else:
                self.side = LEFT
            return

        if self.side is None:
            self.side = LEFT if d_left <= d_right else RIGHT
        elif self.side == LEFT and d_right < d_left - SIDE_HYSTERESIS:
            self.side = RIGHT
        elif self.side == RIGHT and d_left < d_right - SIDE_HYSTERESIS:
            self.side = LEFT
        else:
            return

        # The followed side changed: restart the derivative from rest.
        print(f"[bbr] wall side -> {self.side} (d5={d_left:.3f}, d2={d_right:.3f})",
              flush=True)
        self.previous_error = side_distance(data, self.side) - FOLLOW_TARGET
        self.previous_time = data["t"]
        self.filtered_derivative = 0.0

    def enter(self, data: dict) -> None:
        self._update_side(data)
        if self.side is None:
            self.side = LEFT  # only happens if every sensor is open at start
        # Start the derivative from the current error, otherwise a large
        # initial error produces a derivative "kick" on hand-over.
        self.previous_error = side_distance(data, self.side) - FOLLOW_TARGET
        self.previous_time = data["t"]
        self.filtered_derivative = 0.0

    def step(self, data: dict) -> Tuple[float, float]:
        self._update_side(data)
        side = self.side or LEFT
        distance = side_distance(data, side)
        if distance >= SIDE_OPEN:
            # The followed side is open: keep the heading and drive straight
            # until the junction behaviour takes over (the "no side reading"
            # part of the task flow).  Reset the derivative state so it cannot
            # kick when a wall reappears.
            self.previous_error = 0.0
            self.previous_time = data["t"]
            self.filtered_derivative = 0.0
            return BASE_SPEED, BASE_SPEED

        error = distance - FOLLOW_TARGET
        now = data["t"]
        dt = max(1e-3, now - (self.previous_time or now))
        raw_derivative = clamp((error - self.previous_error) / dt, -0.5, 0.5)
        # Low-pass filter the numerical derivative: the distance sensors are
        # quantised, so the unfiltered difference is noisy.
        self.filtered_derivative = 0.8 * self.filtered_derivative + 0.2 * raw_derivative
        self.previous_error = error
        self.previous_time = now

        correction = clamp(FOLLOW_KP * error + FOLLOW_KD * self.filtered_derivative,
                           -0.9 * BASE_SPEED, 0.9 * BASE_SPEED)
        if side == LEFT:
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


class TurnAtJunctionAction(Action):
    """Junction procedure: advance into the crossbar, then rotate 90 deg."""

    ADVANCE = "advance"
    ROTATE = "rotate"
    DONE = "done"

    def __init__(self, wall_follow: "WallFollowAction"):
        super().__init__("TURN_AT_JUNCTION", 120)
        self.wall_follow = wall_follow
        self.phase = self.DONE
        self.started_at = 0.0
        self.side = LEFT

    def _junction_ahead(self, data: dict) -> bool:
        return (front_distance(data) < FRONT_BLOCK
                and side_distance(data, LEFT) >= SIDE_OPEN
                and side_distance(data, RIGHT) >= SIDE_OPEN)

    def activation(self, data: dict) -> float:
        if self.phase != self.DONE:
            return 1.0
        if self._junction_ahead(data):
            self.phase = self.ADVANCE
            self.started_at = data["t"]
            # Turn towards the wall that the wall-following behaviour is
            # currently tracking.  That side was selected from sensor
            # distances (the black behaviour only made the right wall nearer).
            self.side = self.wall_follow.side or LEFT
            return 1.0
        return 0.0

    def enter(self, data: dict) -> None:
        print(f"[bbr] turning {self.side} at junction", flush=True)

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
            if self.side == LEFT:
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
    wall_follow = WallFollowAction()
    return [
        StopAction(),
        TurnAtJunctionAction(wall_follow),
        SeekRightAction(),
        wall_follow,
        IdleAction(),
    ]


def main():
    robot = WebotRobot()
    SubsumptionController(build_actions(), sense=robot.sense, actuate=robot.actuate).run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
