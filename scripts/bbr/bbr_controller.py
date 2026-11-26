import sys
from typing import Callable, Optional, Tuple

from scripts.webot import WebotRobot

ACTIVATION_THRESHOLD = 0.1


class Action:
    def __init__(self, action_func: Callable, activation_func: Callable, priority: int = 0):
        self.action_func = action_func
        self.activation_func = activation_func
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
# action 1: AFK

def AFK_execute():
    pass

def AFK_activation():
    pass

# action 2:






# </actions>


def build_actions() -> list:
    # TODO: add actions
    return []


def main():
    robot = WebotRobot()
    Controller(build_actions(), sense=robot.sense, actuate=robot.actuate).run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
