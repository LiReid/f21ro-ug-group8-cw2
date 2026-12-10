from __future__ import annotations

from scripts.webot.sensors import apply_noise

# sensor normalisation shared by the ER controller and evaluator


# ground sensor range in this world: white ~845-980, black ~300
GS_WHITE = 860.0
GS_BLACK = 330.0

# proximity raw -> distance (m) lookup table (e-puck, R2023b)
PS_TABLE = (
    (0.000, 4095), (0.005, 2133), (0.010, 1466), (0.015, 601),
    (0.020, 384), (0.030, 235), (0.040, 158), (0.050, 120),
    (0.060, 104), (0.070, 67),
)

PS_MAX_RANGE = 0.070  # m
TOUCH_RAW = 2500  # touching / millimetres from wall
CLOSE_RAW = 1000  # ~1-2 cm from wall
SENSOR_COUNT = 11  # 3 ground + 8 proximity


def clamp(value: float, low: float, high: float) -> float:
    return low if value < low else high if value > high else value


def raw_to_distance(raw: float) -> float:
    if raw >= PS_TABLE[0][1]:
        return PS_TABLE[0][0]
    for (d0, v0), (d1, v1) in zip(PS_TABLE, PS_TABLE[1:]):
        if raw >= v1:
            t = (v0 - raw) / (v0 - v1)
            return d0 + t * (d1 - d0)
    return PS_MAX_RANGE


def closeness(distance: float) -> float:
    return clamp(1.0 - distance / PS_MAX_RANGE, 0.0, 1.0)


def ground_cue(raw: float) -> float:
    return clamp((GS_WHITE - raw) / (GS_WHITE - GS_BLACK), 0.0, 1.0)


# 3 ground blackness + 8 proximity closeness
def sensor_vector(ground_raw, proximity_raw):
    values = [ground_cue(raw) for raw in ground_raw]
    values.extend(closeness(raw_to_distance(raw)) for raw in proximity_raw)
    return values


# noise is added in physical units (raw gs, distance m) before normalisation
def sensor_vector_noisy(ground_raw, proximity_raw, noise_std, rng):
    distances = [raw_to_distance(raw) for raw in proximity_raw]
    ground_raw, distances = apply_noise(ground_raw, distances, noise_std, rng)
    values = [ground_cue(raw) for raw in ground_raw]
    values.extend(closeness(distance) for distance in distances)
    return values

# reviewed by Renjie Li in 26/12/10 18:28
