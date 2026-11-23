"""纯函数：传感器原始值 <-> 物理量。

这个模块不 import Webots，可以直接在测试里用。
"""

from .constants import PS_MAX_RANGE, PS_TABLE


def raw_to_distance(raw: float) -> float:
    """把 ps 的原始读数反查成米。超出量程时返回 PS_MAX_RANGE。

    查表是单调递减的，所以按距离从近到远扫，落在哪一段就线性插值。
    """
    if raw >= PS_TABLE[0][1]:
        return PS_TABLE[0][0]
    for (d0, v0), (d1, v1) in zip(PS_TABLE, PS_TABLE[1:]):
        if raw >= v1:
            t = (v0 - raw) / (v0 - v1)
            return d0 + t * (d1 - d0)
    return PS_MAX_RANGE


def closeness(distance: float) -> float:
    """距离 -> 贴近度 0..1，1 表示贴上了。给激活函数直接用。"""
    return max(0.0, min(1.0, 1.0 - distance / PS_MAX_RANGE))
