"""Single-trial BBR evaluation supervisor.

BBR is a persistent behaviour state machine with no reset handshake, so a
sequence of trials in one Webots process would leak state (a latched
"seek right wall" from maze B would contaminate maze A).  Each trial therefore
runs in a fresh Webots process: this supervisor resets the robot and the mark,
sends the trial ``config``, runs at most ``--seconds``, stops at the first
success and writes one row that ``scripts/bbr/evaluate.py`` aggregates.

The evaluation protocol matches ER (see ``scripts/webot/README.md``): yaw is a
pre-rotation ``Ry(yaw) * R0`` about the world +Y axis, the noise seed is
``1000 + trial``, and success is ``side*x >= 0.30`` with
``-0.40 <= z <= -0.05``.  Path length is integrated up to the first success.
"""

import argparse
import csv
import json
import math
from pathlib import Path

TIME_STEP = 32
START = [0.007, 0.0, 0.35]
START_ROT = (-0.5, 0.5, 0.5, 2.09)
MARK_X = 0.01
MARK_Z = 0.193
MARK_Y = {"A": -0.1, "B": -0.0249}  # A: hidden below the floor, B: flush
SIDE = {"A": -1, "B": +1}
CROSSBAR_Z_MIN = -0.40
CROSSBAR_Z_MAX = -0.05


# --------------------------------------------------------------------- maths
def _rotation_matrix(axis, angle):
    x, y, z = axis
    norm = math.sqrt(x * x + y * y + z * z)
    x, y, z = x / norm, y / norm, z / norm
    c, s = math.cos(angle), math.sin(angle)
    k = 1.0 - c
    return [
        [k * x * x + c, k * x * y - s * z, k * x * z + s * y],
        [k * x * y + s * z, k * y * y + c, k * y * z - s * x],
        [k * x * z - s * y, k * y * z + s * x, k * z * z + c],
    ]


def _matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _to_axis_angle(matrix):
    trace = matrix[0][0] + matrix[1][1] + matrix[2][2]
    angle = math.acos(max(-1.0, min(1.0, (trace - 1.0) / 2.0)))
    if angle < 1e-8:
        return (0.0, 0.0, 1.0, 0.0)
    scale = 1.0 / (2.0 * math.sin(angle))
    return (
        (matrix[2][1] - matrix[1][2]) * scale,
        (matrix[0][2] - matrix[2][0]) * scale,
        (matrix[1][0] - matrix[0][1]) * scale,
        angle,
    )


def start_rotation_with_yaw(yaw_deg):
    """Prescribed start rotation, pre-rotated about the world +Y axis."""
    if abs(yaw_deg) < 1e-9:
        return START_ROT
    ax, ay, az, angle = START_ROT
    r0 = _rotation_matrix((ax, ay, az), angle)
    ry = _rotation_matrix((0.0, 1.0, 0.0), math.radians(yaw_deg))
    return _to_axis_angle(_matmul(ry, r0))


# -------------------------------------------------------------------- trials
def is_success(x, z, side, threshold=0.30):
    return side * x > 0.0 and abs(x) >= threshold and CROSSBAR_Z_MIN <= z <= CROSSBAR_Z_MAX


def is_wrong_turn(x, z, side):
    return side * x < 0.0 and abs(x) >= 0.18 and z <= CROSSBAR_Z_MAX


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--maze", choices=("A", "B"), required=True)
    parser.add_argument("--yaw", type=float, default=0.0)
    parser.add_argument("--noise", type=float, default=0.0)
    parser.add_argument("--seed", type=int, default=1000)
    parser.add_argument("--seconds", type=float, default=60.0)
    parser.add_argument("--success-x", type=float, default=0.30)
    parser.add_argument("--stop-on-success", action="store_true", default=True)
    parser.add_argument("--no-stop-on-success", dest="stop_on_success", action="store_false")
    parser.add_argument("--trace", action="store_true")
    parser.add_argument("--trial-id", type=int, default=0)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()

    from controller import Supervisor

    supervisor = Supervisor()
    robot = supervisor.getFromDef("Controller")
    mark = supervisor.getFromDef("Mark")
    if robot is None or mark is None:
        raise SystemExit("world needs DEF Controller and DEF Mark nodes")
    robot_translation = robot.getField("translation")
    robot_rotation = robot.getField("rotation")
    mark_translation = mark.getField("translation")
    emitter = supervisor.getDevice("emitter")
    receiver = supervisor.getDevice("receiver")
    if receiver is not None:
        receiver.enable(TIME_STEP)

    robot_translation.setSFVec3f(list(START))
    robot_rotation.setSFRotation(list(start_rotation_with_yaw(args.yaw)))
    mark_translation.setSFVec3f([MARK_X, MARK_Y[args.maze], MARK_Z])
    robot.resetPhysics()
    mark.resetPhysics()

    # Same message shape as the shared ER/NR evaluators; BBR consumes only the
    # config (its WebotRobot does that internally) and ignores the rest.
    emitter.send(json.dumps({"type": "config", "noise": args.noise,
                             "seed": args.seed}).encode("utf-8"))

    side = SIDE[args.maze]
    start_time = supervisor.getTime()
    stats = {}
    previous = None
    path_length = 0.0
    steps = 0
    success_time = None
    wrong_turn = False
    timed_out = False
    final_x, final_z = START[0], START[2]
    trace = []

    while supervisor.step(TIME_STEP) != -1:
        if receiver is not None:
            while receiver.getQueueLength() > 0:
                raw = receiver.getString()
                receiver.nextPacket()
                try:
                    message = json.loads(raw)
                except ValueError:
                    continue
                if isinstance(message, dict) and message.get("type") == "bbr_stats":
                    stats = message
        x, _, z = robot.getPosition()
        elapsed = supervisor.getTime() - start_time
        if previous is not None:
            path_length += math.hypot(x - previous[0], z - previous[1])
        previous = (x, z)
        steps += 1
        final_x, final_z = x, z

        if success_time is None and is_success(x, z, side, args.success_x):
            success_time = elapsed
        if is_wrong_turn(x, z, side):
            wrong_turn = True
        if args.trace:
            trace.append((round(elapsed, 4), round(x, 5), round(z, 5),
                          int(success_time is not None), int(wrong_turn)))
        if success_time is not None and args.stop_on_success:
            break
        if elapsed >= args.seconds:
            timed_out = success_time is None
            break

    row = {
        "maze": args.maze,
        "trial": args.trial_id,
        "yaw_deg": args.yaw,
        "noise_std": args.noise,
        "seed": args.seed,
        "success": success_time is not None,
        "success_time": success_time,
        "wrong_turn": wrong_turn,
        "timed_out": timed_out,
        "steps": steps,
        "path_length": round(path_length, 5),
        "final_x": round(final_x, 5),
        "final_z": round(final_z, 5),
        "touch_steps": stats.get("touch"),
        "close_steps": stats.get("close"),
        "stats_steps": stats.get("steps"),
        "noise_applied": stats.get("noise"),
        "seed_applied": stats.get("seed"),
    }
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "trial.json").write_text(json.dumps(row, indent=2), encoding="utf-8")
    if args.trace:
        with (args.out / "trace.csv").open("w", encoding="utf-8", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow(["t", "x", "z", "success", "wrong_turn"])
            writer.writerows(trace)
    print("[bbr] maze={maze} trial={trial} yaw={yaw} noise={noise} success={success} "
          "time={time} path={path}".format(
              maze=row["maze"], trial=row["trial"], yaw=row["yaw_deg"],
              noise=row["noise_std"], success=row["success"], time=row["success_time"],
              path=row["path_length"]), flush=True)
    supervisor.simulationQuit(0)


if __name__ == "__main__":
    main()
