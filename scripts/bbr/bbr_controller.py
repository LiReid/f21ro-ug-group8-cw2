import sys
from typing import Callable, Optional, Tuple

from scripts.webot import MAX_SPEED, WebotRobot

ACTIVATION_THRESHOLD = 0.1

STOP_DISTANCE = 0.04  # m, closer than this in front -> obstacle
FRONT_SENSORS = ("d0", "d7")  # ps0 / ps7: the two front-facing sensors
BASE_SPEED = MAX_SPEED / 3  # rad/s


class Action:
    def __init__(self, action_func: Callable, activation_func: Callable, name: str = "", priority: int = 0):
        self.action_func = action_func  # return speed command
        self.activation_func = activation_func  # return activation
        self.name = name or action_func.__name__
        self.activation = 0.0
        self.priority = priority

    def update(self, data) -> float:
        self.activation = self.activation_func(data)
        return self.activation

    def execute(self, data):
        return self.action_func(data)


class Controller:
    def __init__(self, actions: list, sense: Callable[[], Optional[dict]],
                 actuate: Callable[[float, float], None], ):
        self.actions = sorted(actions, key=lambda a: a.priority, reverse=True)  # 高优先级在前
        self.sense = sense
        self.actuate = actuate
        self.current = None

    def arbitrate(self, data: dict) -> Tuple[float, float]:
        for action in self.actions:
            if action.update(data) > ACTIVATION_THRESHOLD:
                if action is not self.current:
                    self.current = action
                    print(f"[bbr] action -> {action.name}")
                return action.execute(data)
        return 0.0, 0.0

    def run(self):
        for data in iter(self.sense, None):  # 反复调用 sense，直到返回 None
            self.actuate(*self.arbitrate(data))


# <actions>
# action 0: idle(default action)
# describe: stay put. fallback behavior, also stops the robot when moving forward is inhibited.

def IDLE_execute(data):
    return 0.0, 0.0


def IDLE_activation(data):
    return 1.0


# action 1: move forward
# describe: move forward while the way ahead is clear.

def MF_execute(data):
    return BASE_SPEED, BASE_SPEED


def MF_activation(data: dict):
    nearest: float = min(data[key] for key in FRONT_SENSORS)
    if nearest >= STOP_DISTANCE:
        return 1.0
    return 0.0


# action 2: stop
# describe: stop when obstacle in front/left and right

def STOP_execute(data):
    return 0.0, 0.0


def STOP_activation(data):
    if data["d0"] < 0.007 and data["d7"] < 0.007:
        if data["d6"] < 0.007 and data["d1"] < 0.007:
            if data["d5"] < 0.007 and data["d2"] < 0.007:
                return 1.0
    return 0.0


# action 3: turn
# describe: turn left/right (depends on which side is closer) when obstacle in robot's way

def TURN_execute(data):
    diff: float = data["d5"] + data["d4"] - data["d2"] - data["d3"]  # if > 0, means right side is closer
    diff *= 2  # TODO: replace 2 to a real speed factor
    return BASE_SPEED + diff, BASE_SPEED - diff


def TURN_activation(data):
    diff: float = data["d5"] + data["d4"] - data["d2"] - data["d3"]
    if abs(diff) < 0.03 and (data["d0"] + data["d7"]) < 0.1:  # TODO: replace 0.03 and 0.1 to a real therehold value
        return 1.0
    return 0.0


# action 4: detect black
# describe: turn right when


# action 5: go alone walls
# describe:

def GAW_execute(data):
    pass


def GAW_activation(data):
    pass


# action 6:
# describe:


# action 7:
# describe:

# </actions>


def build_actions() -> list:
    actions = []
    # TODO: add more actions
    IDLE_action = Action(IDLE_execute, IDLE_activation, "IDLE", -1)
    actions.append(IDLE_action)

    MF_action = Action(MF_execute, MF_activation, "MOVE_FORWARD", 1)
    actions.append(MF_action)
    return actions


def main():
    robot = WebotRobot()
    Controller(build_actions(), sense=robot.sense, actuate=robot.actuate).run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
