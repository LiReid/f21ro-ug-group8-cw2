from .constants import PS_MAX_RANGE, PS_TABLE


def raw_to_distance(raw: float) -> float:
    if raw >= PS_TABLE[0][1]:
        return PS_TABLE[0][0]
    for (d0, v0), (d1, v1) in zip(PS_TABLE, PS_TABLE[1:]):
        if raw >= v1:
            t = (v0 - raw) / (v0 - v1)
            return d0 + t * (d1 - d0)
    return PS_MAX_RANGE


def closeness(distance: float) -> float:
    return max(0.0, min(1.0, 1.0 - distance / PS_MAX_RANGE))
