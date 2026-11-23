"""Webots 硬件常量。数值来自 R2022b 的 e-puck proto，不要凭感觉改。"""

TIME_STEP = 32          # ms —— 必须和 world 的 basicTimeStep 一致
MAX_SPEED = 6.28        # rad/s —— 轮子硬件上限（约 0.126 m/s）
WHEEL_RADIUS = 0.02     # m

# ps 的 (distance[m], raw) 查表，来自 E-puckDistanceSensor.proto。
# 单调递减；raw < 67 表示超出量程。
PS_TABLE = [
    (0.000, 4095), (0.005, 2133), (0.010, 1466), (0.015, 601),
    (0.020, 384), (0.030, 235), (0.040, 158), (0.050, 120),
    (0.060, 104), (0.070, 67),
]
PS_MAX_RANGE = 0.07     # m

# gs 的 (distance[m], raw) 查表，来自 E-puckGroundSensors.proto。
# 白地约 850-900，黑色 mark 因为吸光会掉到 300-500。
GS_TABLE = [(0.000, 1000), (0.016, 300)]
