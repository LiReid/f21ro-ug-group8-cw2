"""BBR 控制器：只负责行为定义和仲裁，硬件细节在 scripts/webots_io。

运行方式：在 Webots 里把 E-puck 的 controller 设成 bbr（见 controllers/bbr/bbr.py）。
"""

import sys
from typing import Callable

from scripts.webots_io import RobotIO, TIME_STEP

ACTIVATION_THRESHOLD = 0.1  # 门限：低于它的行为不参选


class Action:
    """一个行为 = 激活函数 + 输出函数 + 固定优先级。

    activation_func(data) -> 0..1；不相关时必须返回 0
    action_func(data)     -> (left, right) rad/s
    """

    def __init__(self, action_func: Callable, activation_func: Callable, priority: int = 0):
        self.action_func = action_func
        self.activation_func = activation_func
        self.activation = 0.0
        self.priority = priority

    def update(self, data) -> float:
        # 存下来，否则仲裁读到的永远是 0
        self.activation = self.activation_func(data)
        return self.activation

    def execute(self, data):
        return self.action_func(data)


class Controller:
    def __init__(self, actions: list, io: RobotIO, dt: int = TIME_STEP):
        self.actions = actions
        self.io = io
        self.dt = dt
        self.stop = False
        self.sensor_data = {}

    def update_sensor_data(self) -> dict:
        self.sensor_data = self.io.read()
        return self.sensor_data

    def sort_by_priority(self, decrease: bool):
        if len(self.actions) > 1:
            self.actions = sorted(self.actions, key=lambda a: a.priority, reverse=decrease)

    def run(self):
        if self.dt <= 0:
            return
        self.sort_by_priority(True)  # 高优先级在前
        try:
            while self.io.step():
                self.update_sensor_data()
                # 按优先级降序遍历，第一个过门限的执行 -> 字典序仲裁
                for action in self.actions:
                    action.update(self.sensor_data)
                    if action.activation > ACTIVATION_THRESHOLD:
                        left, right = action.execute(self.sensor_data)
                        self.io.drive(left, right)
                        break
                else:
                    self.io.stop()  # 没有任何行为活跃：停车
        finally:
            self.io.stop()


def main():
    io = RobotIO()
    # TODO: 按层填行为，priority 从高到低：脱困 4 / 转弯 3 / marker 2 / 沿墙 1 / 前进 0
    actions = []
    Controller(actions, io).run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
