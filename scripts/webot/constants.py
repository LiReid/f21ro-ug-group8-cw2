# constants from webot world. do not change

TIME_STEP = 32          # ms (must be same as basicTimeStep)
MAX_SPEED = 6.28        # rad/s
WHEEL_RADIUS = 0.02     # m


PS_TABLE = [
    (0.000, 4095), (0.005, 2133), (0.010, 1466), (0.015, 601),
    (0.020, 384), (0.030, 235), (0.040, 158), (0.050, 120),
    (0.060, 104), (0.070, 67),
]
PS_MAX_RANGE = 0.07     # m

# white -> 850-900; black -> 300-500
GS_TABLE = [(0.000, 1000), (0.016, 300)]

# noise scale for ground sensors: GS_WHITE (860) - GS_BLACK (330)
GS_NOISE_SCALE = 530.0
