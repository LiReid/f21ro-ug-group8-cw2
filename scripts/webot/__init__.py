"""Webots 接口层。BBR / ER / NR 三个控制器都可以用同一套。

典型用法::

    from scripts.webot import WebotRobot

    robot = WebotRobot()
    for data in iter(robot.sense, None):
        robot.actuate(1.0, 1.0)
"""

from .constants import GS_TABLE, MAX_SPEED, PS_MAX_RANGE, PS_TABLE, TIME_STEP, WHEEL_RADIUS
from .robot import WebotRobot
from .sensors import closeness, raw_to_distance

__all__ = [
    "WebotRobot",
    "TIME_STEP",
    "MAX_SPEED",
    "WHEEL_RADIUS",
    "PS_MAX_RANGE",
    "PS_TABLE",
    "GS_TABLE",
    "raw_to_distance",
    "closeness",
]
