"""Place the e-puck at the Lab 4 trial pose once when the world starts."""

from controller import Supervisor


def main():
    supervisor = Supervisor()
    robot = supervisor.getFromDef("Controller")
    if robot is None:
        raise RuntimeError("Cannot set the start pose: missing DEF Controller")

    robot.getField("translation").setSFVec3f([0.007, 0.0, 0.35])
    robot.getField("rotation").setSFRotation([-0.5, 0.5, 0.5, 2.09])
    robot.resetPhysics()

    time_step = int(supervisor.getBasicTimeStep())
    if supervisor.step(time_step) == -1:
        return
    print("[Lab 4 supervisor] Applied the e-puck start pose.", flush=True)
    while supervisor.step(time_step) != -1:
        pass


if __name__ == "__main__":
    main()
