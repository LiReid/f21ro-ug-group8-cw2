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

# Upper bound on buffered non-config messages; only reached when a controller
# never drains the channel (BBR) and some other node keeps broadcasting.
INBOX_LIMIT = 256


class WebotRobot:
    """e-puck wrapper shared by the BBR, NR and ER controllers.

    ``sense()`` returns ``ps0..ps7`` (raw proximity), ``gs0..gs2`` (raw
    ground), ``d0..d7`` (distance in metres) and ``t``.  The raw proximity
    values are always unnoised, so contact statistics stay comparable across
    perturbation runs; the perturbation is applied to the raw ground values
    and to the distances (see ``sensors.apply_noise``).

    Messaging: a supervisor enables perturbation for one trial by sending
    ``config <noise_std> <seed>`` -- either plain text or the JSON form
    ``{"type": "config", "noise": 0.02, "seed": 5}``.  The shared layer
    consumes only those messages.  Every other message is kept, in arrival
    order, for the controller-specific protocol and is handed out by
    ``drain_messages()``.  Without a supervisor ``noise_std`` stays 0 and the
    readings are exactly the ones the controllers saw before this channel
    existed.
    """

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

        # Optional perturbation / control channel (supervisor -> robot).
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

    # ------------------------------------------------------------- messaging
    def _set_noise(self, std: float, seed: int) -> None:
        self._noise_std = max(0.0, std)
        self._noise_rng = random.Random(seed)

    # The parser lives in ``messages.parse_config``; the old name is kept as an
    # alias so existing callers of ``WebotRobot._parse_config`` keep working.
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
                    # Safety cap: a controller that does not use the channel
                    # (BBR) must not grow the list without bound if some other
                    # node broadcasts.  Keep the most recent messages.
                    del self._inbox[0]
                self._inbox.append(message)
            else:
                self._set_noise(*config)

    def drain_messages(self):
        """Return (and clear) every non-config message received so far.

        Controller-specific protocols (e.g. NR's JSON ``start``/``reset``)
        are delivered here in arrival order.  The buffer keeps at most
        ``INBOX_LIMIT`` messages (oldest dropped first) so a controller that
        ignores the channel cannot grow it without bound.  Controllers that
        do not use the channel can ignore this method entirely.
        """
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
