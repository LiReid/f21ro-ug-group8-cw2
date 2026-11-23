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
    """只依赖两个函数：sense() 返回感知数据或 None，actuate(left, right) 写轮速。"""

    def __init__(
        self,
        actions: list,
        sense: Callable[[], Optional[dict]],
        actuate: Callable[[float, float], None],
    ):
        self.actions = sorted(actions, key=lambda a: a.priority, reverse=True)  # 高优先级在前
        self.sense = sense
        self.actuate = actuate

    def arbitrate(self, data: dict) -> Tuple[float, float]:
        """按优先级降序遍历，第一个过门限的行为输出轮速；没有行为活跃则停车。"""
        for action in self.actions:
            if action.update(data) > ACTIVATION_THRESHOLD:
                return action.execute(data)
        return 0.0, 0.0

    def run(self):
        for data in iter(self.sense, None):  # 反复调用 sense，直到返回 None
            self.actuate(*self.arbitrate(data))


def build_actions() -> list:
    # TODO: add actions
    return []


def main():
    robot = WebotRobot()
    Controller(build_actions(), sense=robot.sense, actuate=robot.actuate).run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
