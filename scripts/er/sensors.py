"""Sensor normalisation shared by the evolved controller and the evaluator.

The Webots e-puck returns raw values, not physical units.  Two different
normalisations are used:

* ground sensors: black mark -> 1.0, white floor -> 0.0;
* proximity sensors: raw value -> distance (lookup table) -> closeness in
  [0, 1], where 1.0 means "touching the wall".

The proximity lookup table is kept identical to the F21RO Lab 4 group helper
``scripts/webot`` module, and the perturbation model ``apply_noise`` is
imported from it, so the ER controller uses exactly the same sensor
interpretation and sensor noise as the BBR and NR controllers.
"""

from __future__ import annotations

from scripts.webot.sensors import apply_noise  # canonical perturbation model

# Ground sensor calibration measured in the supplied Webots world:
# white floor ~= 845-980, black mark ~= 300.
GS_WHITE = 860.0
GS_BLACK = 330.0

# Proximity sensor raw -> distance (m) lookup table (e-puck, R2023b).
PS_TABLE = (
    (0.000, 4095), (0.005, 2133), (0.010, 1466), (0.015, 601),
    (0.020, 384), (0.030, 235), (0.040, 158), (0.050, 120),
    (0.060, 104), (0.070, 67),
)
PS_MAX_RANGE = 0.070  # m

# A raw reading above TOUCH_RAW means the IR receiver is saturated, i.e. the
# robot is in contact with (or millimetres from) an obstacle.
TOUCH_RAW = 2500
# A raw reading above CLOSE_RAW means the wall is roughly 1-2 cm away.
CLOSE_RAW = 1000

SENSOR_COUNT = 11  # 3 ground + 8 proximity; the bias is added by the network


def clamp(value: float, low: float, high: float) -> float:
    return low if value < low else high if value > high else value


def raw_to_distance(raw: float) -> float:
    """Convert a raw e-puck proximity value to metres (saturating lookup)."""
    if raw >= PS_TABLE[0][1]:
        return PS_TABLE[0][0]
    for (d0, v0), (d1, v1) in zip(PS_TABLE, PS_TABLE[1:]):
        if raw >= v1:
            t = (v0 - raw) / (v0 - v1)
            return d0 + t * (d1 - d0)
    return PS_MAX_RANGE


def closeness(distance: float) -> float:
    """Map a distance in metres to [0, 1]; 1.0 means touching."""
    return clamp(1.0 - distance / PS_MAX_RANGE, 0.0, 1.0)


def ground_cue(raw: float) -> float:
    """Map a raw ground-sensor reading to blackness in [0, 1]."""
    return clamp((GS_WHITE - raw) / (GS_WHITE - GS_BLACK), 0.0, 1.0)


def sensor_vector(ground_raw, proximity_raw):
    """Build the 11-element input vector consumed by the evolved network.

    ``ground_raw`` is an iterable of three raw ground values (gs0..gs2) and
    ``proximity_raw`` an iterable of eight raw proximity values (ps0..ps7).
    """
    values = [ground_cue(raw) for raw in ground_raw]
    values.extend(closeness(raw_to_distance(raw)) for raw in proximity_raw)
    return values


def sensor_vector_noisy(ground_raw, proximity_raw, noise_std, rng):
    """``sensor_vector`` with the shared physical-domain sensor noise.

    The noise is added before normalisation -- to the raw ground counts and to
    the distance in metres -- exactly as ``scripts.webot.sensors.apply_noise``
    does, so ER, BBR and NR share one perturbation model.  Draw order is fixed
    (gs0..gs2, then d0..d7) and ``noise_std == 0`` draws nothing.
    """
    distances = [raw_to_distance(raw) for raw in proximity_raw]
    ground_raw, distances = apply_noise(ground_raw, distances, noise_std, rng)
    values = [ground_cue(raw) for raw in ground_raw]
    values.extend(closeness(distance) for distance in distances)
    return values
