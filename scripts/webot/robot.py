from typing import Optional

from .constants import MAX_SPEED, TIME_STEP
from .sensors import raw2distance


#              forward (+x)
#           ps7(17°)   ps0(-17°)
#       ps6(46°)           ps1(-46°)
#     ps5(90°)               ps2(-90°)    <- left is +y, right is -y
#       ps4(151°)          ps3(-151°)
#                 back (-x)


class WebotRobot:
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
        # d0-d7 distance(m)
        # gs0-gs2 (about 300..1000)
        if self._robot.step(TIME_STEP) == -1:
            return None

        data = {}
        for i, sensor in enumerate(self._ps):
            raw = sensor.getValue()
            data[f"d{i}"] = raw2distance(raw)

        for i, sensor in enumerate(self._gs):
            data[f"gs{i}"] = sensor.getValue()

        data["t"] = self._robot.getTime()
        return data

    def actuate(self, left: float, right: float) -> None:
        # execute the speed command. rad/s
        self._left_motor.setVelocity(max(-MAX_SPEED, min(MAX_SPEED, left)))
        self._right_motor.setVelocity(max(-MAX_SPEED, min(MAX_SPEED, right)))
