import random
from typing import Optional

from .constants import MAX_SPEED, TIME_STEP
from .messages import parse_config
from .sensors import apply_noise, raw2distance


#              forward (+x)
#           ps7(17°)   ps0(-17°)
#       ps6(46°)           ps1(-46°)
#     ps5(90°)               ps2(-90°)    <- left is +y, right is -y
#       ps4(151°)          ps3(-151°)
#                 back (-x)

# cap unread non-config messages in case a controller ignores the channel
INBOX_LIMIT = 256


class WebotRobot:
    def __init__(self):
        from controller import Robot
        self._robot = Robot()

        self._left_motor = self._robot.getDevice("left wheel motor")
        self._right_motor = self._robot.getDevice("right wheel motor")
        self._left_motor.setPosition(float("inf"))
        self._right_motor.setPosition(float("inf"))
        self._left_motor.setVelocity(0.0)
        self._right_motor.setVelocity(0.0)

        self._ps = [self._robot.getDevice(f"ps{i}") for i in range(8)]
        for sensor in self._ps:
            sensor.enable(TIME_STEP)

        self._gs = [self._robot.getDevice(f"gs{i}") for i in range(3)]
        for sensor in self._gs:
            sensor.enable(TIME_STEP)

        # optional supervisor channel
        self._noise_std = 0.0
        self._noise_rng = random.Random(0)
        self._inbox = []
        self._receiver = None
        try:
            self._receiver = self._robot.getDevice("receiver")
        except Exception:
            self._receiver = None
        if self._receiver is not None:
            self._receiver.enable(TIME_STEP)

    def _set_noise(self, std: float, seed: int) -> None:
        self._noise_std = max(0.0, std)
        self._noise_rng = random.Random(seed)

    _parse_config = staticmethod(parse_config)

    def _poll_messages(self) -> None:
        if self._receiver is None:
            return
        while self._receiver.getQueueLength() > 0:
            message = self._receiver.getString()
            self._receiver.nextPacket()
            config = self._parse_config(message)
            if config is None:
                if len(self._inbox) >= INBOX_LIMIT:
                    del self._inbox[0]
                self._inbox.append(message)
            else:
                self._set_noise(*config)

    def drain_messages(self):
        # return and clear buffered non-config messages
        messages = self._inbox
        self._inbox = []
        return messages

    def sense(self) -> Optional[dict]:
        # return sensers' data
        # d0-d7 distance(m), ps0-ps7 raw proximity, gs0-gs2 raw ground (about 300..1000)
        if self._robot.step(TIME_STEP) == -1:
            return None
        self._poll_messages()

        data = {}
        distances = []
        for i, sensor in enumerate(self._ps):
            raw = sensor.getValue()
            data[f"ps{i}"] = raw
            distances.append(raw2distance(raw))

        ground = [sensor.getValue() for sensor in self._gs]
        ground, distances = apply_noise(ground, distances, self._noise_std, self._noise_rng)

        for i, raw in enumerate(ground):
            data[f"gs{i}"] = raw
        for i, distance in enumerate(distances):
            data[f"d{i}"] = distance

        data["t"] = self._robot.getTime()
        return data

    def actuate(self, left: float, right: float) -> None:
        # execute the speed command. rad/s
        self._left_motor.setVelocity(max(-MAX_SPEED, min(MAX_SPEED, left)))
        self._right_motor.setVelocity(max(-MAX_SPEED, min(MAX_SPEED, right)))


# reviewed by Renjie Li in 26/12/10 20:22
