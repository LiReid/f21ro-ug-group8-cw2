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
        from controller import Robot  # 延迟导入：只有真正连机器人时才需要

        self._robot = Robot()

        self._left_motor = self._robot.getDevice("left wheel motor")
        self._right_motor = self._robot.getDevice("right wheel motor")
        # 速度模式：位置设为无穷远，之后只用 setVelocity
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
        """推进一个控制周期并返回传感器数据。仿真结束时返回 None。

        ps0..ps7 原始值(0..4095)   d0..d7 距离(米)
        gs0..gs2 地面反射(约 300..1000)   t 仿真时间(秒)
        """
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
        """写电机，单位 rad/s，自动限幅到 +-MAX_SPEED。"""
        self._left_motor.setVelocity(max(-MAX_SPEED, min(MAX_SPEED, left)))
        self._right_motor.setVelocity(max(-MAX_SPEED, min(MAX_SPEED, right)))
