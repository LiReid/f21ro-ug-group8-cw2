"""唯一接触 Webots API 的地方：读传感器、写电机。

`from controller import Robot` 故意放在 __init__ 里而不是模块顶部，
这样在 Webots 之外 import 这个包不会失败（测试、画图都能用）。
"""

from .constants import MAX_SPEED, TIME_STEP
from .sensors import raw_to_distance


class RobotIO:
    """一个 tick 的节奏固定为: step() -> data 更新 -> 仲裁 -> drive()。"""

    def __init__(self):
        from controller import Robot  # 延迟导入：只有真正连机器人时才需要

        self.robot = Robot()

        self.left_motor = self.robot.getDevice("left wheel motor")
        self.right_motor = self.robot.getDevice("right wheel motor")
        # 速度模式：位置设为无穷远，之后只用 setVelocity
        self.left_motor.setPosition(float("inf"))
        self.right_motor.setPosition(float("inf"))
        self.left_motor.setVelocity(0.0)
        self.right_motor.setVelocity(0.0)

        self.ps = [self.robot.getDevice(f"ps{i}") for i in range(8)]
        for sensor in self.ps:
            sensor.enable(TIME_STEP)

        self.gs = [self.robot.getDevice(f"gs{i}") for i in range(3)]
        for sensor in self.gs:
            sensor.enable(TIME_STEP)

        self.data = {}

    def step(self) -> bool:
        """推进一个控制周期并刷新 self.data。仿真结束时返回 False。"""
        if self.robot.step(TIME_STEP) == -1:
            return False
        self.data = self.read()
        return True

    def read(self) -> dict:
        """一次读全，返回扁平 dict。

        ps0..ps7 原始值(0..4095)   d0..d7 距离(米)
        gs0..gs2 地面反射(约 300..1000)   t 仿真时间(秒)
        """
        data = {}
        for i, sensor in enumerate(self.ps):
            raw = sensor.getValue()
            data[f"ps{i}"] = raw
            data[f"d{i}"] = raw_to_distance(raw)

        for i, sensor in enumerate(self.gs):
            data[f"gs{i}"] = sensor.getValue()

        data["t"] = self.robot.getTime()
        return data

    def drive(self, left: float, right: float):
        """写电机，单位 rad/s，自动限幅到 +-MAX_SPEED。"""
        left = max(-MAX_SPEED, min(MAX_SPEED, left))
        right = max(-MAX_SPEED, min(MAX_SPEED, right))
        self.left_motor.setVelocity(left)
        self.right_motor.setVelocity(right)

    def stop(self):
        self.drive(0.0, 0.0)
