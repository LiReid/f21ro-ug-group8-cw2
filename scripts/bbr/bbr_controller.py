import sys
from typing import Callable, Optional, Tuple

from scripts.webot import MAX_SPEED
from scripts.webot import WebotRobot

ACTIVATION_THRESHOLD = 0.1


class Action:
    def __init__(self, action_func: Callable, activation_func: Callable, priority: int = 0):
        self.action_func = action_func  # return speed command
        self.activation_func = activation_func  # return activation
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

    def arbitrate(self, data: dict) -> Tuple[float, float]:
        for action in self.actions:
            if action.update(data) > ACTIVATION_THRESHOLD:
                return action.execute(data)
        return 0.0, 0.0

    def run(self):
        for data in iter(self.sense, None):  # 反复调用 sense，直到返回 None
            self.actuate(*self.arbitrate(data))


# <actions>
# action 0: idle
# describe: stay put. for test only.

def IDLE_execute():
    return 0, 0


def IDLE_activation():
    print("Now im is idle.")
    return 0


# action 1: move forward
# describe: move forward if there is no obstacle.

def MF_execute():
    return MAX_SPEED / 4, MAX_SPEED / 4


def MF_activation(data):
    d3 = data["d3"] >= 0.3
    d4 = data["d4"] >= 0.3
    d5 = data["d5"] >= 0.3
    return d3 & d4 & d5


# action 2:


# </actions>


def build_actions() -> list:
    actions = []
    # TODO: add actions
    IDLE_action = Action(IDLE_execute, IDLE_activation)
    actions.append(IDLE_action)
    return actions


def main():
    robot = WebotRobot()
    Controller(build_actions(), sense=robot.sense, actuate=robot.actuate).run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
