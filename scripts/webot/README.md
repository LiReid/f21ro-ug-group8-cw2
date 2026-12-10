# `scripts/webot` — shared e-puck layer (BBR / NR / ER)

This module is imported by the BBR, NR and ER controllers, so **every change
here must stay backward compatible**: do not rename or change the meaning of an
existing `sense()` key, and do not change where `step()` happens inside
`sense()`.

## `WebotRobot.sense()`

`sense()` steps the simulation (32 ms) and returns `None` at the end of the run,
so `iter(robot.sense, None)` is the normal loop. Keys returned:

| key        | type  | meaning                                       | noised? |
|------------|-------|-----------------------------------------------|---------|
| `ps0..ps7` | float | raw proximity reading (ADC counts)            | **no**  |
| `gs0..gs2` | float | raw ground reading (≈300 black … ≈1000 white) | yes     |
| `d0..d7`   | float | proximity distance in metres, via `PS_TABLE`  | yes     |
| `t`        | float | simulated time, s                             | —       |

The raw `ps` values are never noised: contact/close statistics (`raw >= 2500`
and `raw >= 1000`) must stay comparable with the unperturbed runs. Noise only
changes the inputs the controller actually drives with (`gs`, `d`).

## Message channel

`WebotRobot` owns the receiver, so **one receiver has exactly one reader** --
controllers must not call `robot._robot.getDevice("receiver")` themselves.

A supervisor enables a perturbation for one trial by sending, over the emitter
to the robot receiver, either

```
config <noise_std> <seed>
```

or the JSON form `{"type": "config", "noise": 0.02, "seed": 5}`.

The shared layer consumes **only** config messages. Every other message is
kept, in arrival order, and handed to the controller by
`robot.drain_messages()`, which returns the list and clears it. The buffer
holds at most `INBOX_LIMIT` (256) messages, dropping the oldest first, so a
controller that ignores the channel (BBR) cannot grow it without bound.
Controllers with their own protocol (NR's JSON `start`/`reset`) must read
their commands from `drain_messages()` and skip anything they do not
recognise -- never from the receiver directly, and never by raising on an
unknown message. BBR has no protocol of its own and can simply ignore the
inbox (a world used with BBR should not broadcast unrelated messages).

Timing: the queue is polled *after* the 32 ms step in `sense()`, so a message
sent during step *k* is consumed at the end of that same step, before the
sensors are read. A `config` sent together with the controller-specific start
message therefore already applies to that trial's first control step; the only
requirements are that `config` is sent before (or together with) the start
message, and that it is re-sent before every trial, because receiving a config
resets the noise RNG to `seed`.

`noise_std` is a fraction of full scale (`0.02` = 2 %). The robot stores it and
`apply_noise()` in `sensors.py` applies it every control step:

* ground: `gs_raw += N(0, noise_std * GS_NOISE_SCALE)`, with
  `GS_NOISE_SCALE = 530` (`GS_WHITE 860 − GS_BLACK 330`, see `constants.py`).
  This matches "add `noise_std` to the normalised blackness" only while the raw
  value is inside (330, 860). White-floor readings are ≈900, about 3.8 sigma
  above the 860 clip at `std = 0.02`, so they land in the normalisation dead
  zone: the raw-domain version is slightly weaker there, but it is also
  unbiased (the old normalised-input noise lifted the mean blackness on white
  by ≈ +0.008 through the clamp);
* proximity: the raw → distance lookup is non-linear, so the noise is added
  after the lookup: `d = clip(d + N(0, noise_std * PS_MAX_RANGE), 0, PS_MAX_RANGE)`.
  `closeness = 1 − d/PS_MAX_RANGE` is linear in `d`, so this is the same as
  adding `noise_std` to the normalised closeness. Do **not** noise raw `ps`:
  near the wall the ADC saturates, and far away 2 % of 4095 would move the wall
  by several centimetres.

Draw order is fixed: `gs0, gs1, gs2, d0..d7`, one draw per value per step.
`noise_std == 0` draws nothing, so a robot without a supervisor (standalone
script, GUI demo) behaves bit-identically to the unnoised version.

BBR and NR get perturbation support for free: they already build a
`WebotRobot`, and the receiver branch above is inside it. NR must read its own
commands through `drain_messages()` (see the timing note above); BBR needs no
message handling at all. ER does **not** use `WebotRobot` -- its controller
keeps its own receiver loop; it imports `messages.parse_config`, so it accepts
the same config messages without sharing `drain_messages()`.

## Evaluation interface (planned `scripts/webot/evaluate.py`)

The shared evaluator only resets, times, judges and records; it never injects
noise itself — noise belongs to the controller process and is passed with the
`config` message.

```
run(controller_factory, world, conditions, trials) -> list[dict]
```

* `conditions`: `(maze, yaw_deg, noise_std)` where maze is `"A"` (mark hidden
  below the floor) or `"B"` (mark flush with the floor);
* reset before every trial: translation `[0.007, 0, 0.35]`,
  rotation `R = Ry(yaw_deg) · R0` with `R0` the prescribed start rotation and
  `Ry` about the **world +Y axis** (Webots is Y-up; the ground is the x–z
  plane), mark at `z = -0.10` (A) / `z = -0.0249` (B), `resetPhysics()` on the
  robot and on the mark;
* one trial = at most 60 s; success is the first pose with
  `side * x >= 0.30` and `-0.40 <= z <= -0.05` (`side = -1` for A, `+1` for B);
* row keys: `maze, yaw_deg, noise_std, seed, success, wrong, t_success,
  path_m, collisions`;
* the same `(yaw, noise, seed)` triple is used for every controller so the
  comparison is paired. Concretely: the yaw grid is the same list for all
  three, the noise seed is `1000 + trial` (the ER convention), and the seed is
  recorded in every row;
* the time window for completion time, path length and contact statistics is
  identical for every controller: integrate up to the first success, or over
  the full 60 s for all three -- never one and the full window for another;
* **only `config` is common to all three controllers.**  ER is started with
  text `genes`/`start`/`stop`; NR uses its own JSON commands. The
  `controller_factory` therefore has to carry a per-controller adapter (load the genome and send `start`, or the NR
  equivalent) -- sending one
  `start` message does not start all three. The evaluator sends the identical
  `config` to every controller for a given trial, and may send it together with
  the controller-specific start message: the shared layer consumes the config
  in the same step, before the sensors are read.
