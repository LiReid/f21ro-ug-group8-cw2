"""Webots IO 层。BBR / ER / NR 三个控制器都可以用同一套。

典型用法::

    from scripts.webots_io import RobotIO, TIME_STEP, MAX_SPEED, closeness

    io = RobotIO()
    while io.step():
        d_left = min(io.data["d1"], io.data["d2"])
        io.drive(1.0, 1.0)
"""

from .constants import GS_TABLE, MAX_SPEED, PS_MAX_RANGE, PS_TABLE, TIME_STEP, WHEEL_RADIUS
from .robot_io import RobotIO
from .sensors import closeness, raw_to_distance

__all__ = [
    "RobotIO",
    "TIME_STEP",
    "MAX_SPEED",
    "WHEEL_RADIUS",
    "PS_MAX_RANGE",
    "PS_TABLE",
    "GS_TABLE",
    "raw_to_distance",
    "closeness",
]
