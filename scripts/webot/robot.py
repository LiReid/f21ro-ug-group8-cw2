"""唯一接触 Webots API 的地方。对控制器只暴露 sense() 和 actuate() 两个函数。

`from controller import Robot` 故意放在 __init__ 里而不是模块顶部，
这样在 Webots 之外 import 这个包不会失败（测试、画图都能用）。
"""

from typing import Optional

from .constants import MAX_SPEED, TIME_STEP
from .sensors import raw_to_distance


class WebotRobot:
    """e-puck 的感知与执行接口。一个周期固定为: sense() -> 计算 -> actuate()。"""

    def __init__(self):
        from controller import Robot
        self._robot = Robot()

        self._left_motor = self._robot.getDevice("left wheel motor")
        self._right_motor = self._robot.getDevice("right wheel motor")
        self._left_motor.setPosition(float("inf"))
        self._right_motor.setPosition(float("inf"))
        self._left_motor.setVelocity(0.0)
        self._right_motor.setVelocity(0.0)

        self._ps = [self._robot.getDevice(f"ps{i}") for i in range(8)]
        for sensor in self._ps:
            sensor.enable(TIME_STEP)

        self._gs = [self._robot.getDevice(f"gs{i}") for i in range(3)]
        for sensor in self._gs:
            sensor.enable(TIME_STEP)

    def sense(self) -> Optional[dict]:
        # return sensers' data
        # ps0-ps7 (0..4095)   d0-d7 distance(m)
        # gs0-gs2 (about 300..1000)   time(s)
        if self._robot.step(TIME_STEP) == -1:
            return None

        data = {}
        for i, sensor in enumerate(self._ps):
            raw = sensor.getValue()
            data[f"ps{i}"] = raw
            data[f"d{i}"] = raw_to_distance(raw)

        for i, sensor in enumerate(self._gs):
            data[f"gs{i}"] = sensor.getValue()

        data["t"] = self._robot.getTime()
        return data

    def actuate(self, left: float, right: float) -> None:
        # execute the speed command. rad/s
        self._left_motor.setVelocity(max(-MAX_SPEED, min(MAX_SPEED, left)))
        self._right_motor.setVelocity(max(-MAX_SPEED, min(MAX_SPEED, right)))
