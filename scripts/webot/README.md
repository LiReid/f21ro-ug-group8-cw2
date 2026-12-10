# `scripts/webot` — shared e-puck layer (BBR / NR / ER)

Shared across BBR, NR and ER controllers. Keep changes backward compatible:
do not rename/redefine `sense()` keys or change where `step()` runs in `sense()`.

## `WebotRobot.sense()`

Steps the simulation (`32 ms`) and returns `None` at run end (`iter(robot.sense, None)`):

| key        | type  | meaning                                       | noised? |
|------------|-------|-----------------------------------------------|---------|
| `ps0..ps7` | float | raw proximity (ADC counts)                    | no      |
| `gs0..gs2` | float | raw ground (≈300 black … ≈1000 white)         | yes     |
| `d0..d7`   | float | proximity distance in metres, via `PS_TABLE`  | yes     |
| `t`        | float | simulated time (s)                            | —       |

Raw `ps` is never noised so contact/close statistics (`raw >= 2500`, `>= 1000`)
stay comparable with unperturbed runs; noise only affects controller inputs (`gs`, `d`).

## Message channel

`WebotRobot` exclusively owns `receiver` — never call `robot._robot.getDevice("receiver")`.

- Config messages (consumed by `WebotRobot`, resetting the noise RNG to `seed`):
  `config <noise_std> <seed>` or `{"type": "config", "noise": 0.02, "seed": 5}`.
- Other messages: buffered FIFO (capped at `INBOX_LIMIT = 256`, dropping oldest)
  and retrieved via `robot.drain_messages()` (returns and clears the list).
- Timing: polled after the `32 ms` step in `sense()`, before sensors are read.
  Send `config` before or alongside a trial's start message, and re-send every trial.
- Per-controller usage:
  - BBR: ignores the inbox (worlds used with BBR should not broadcast unrelated messages).
  - NR: reads its JSON commands (`start`/`reset`) from `drain_messages()`, ignoring unknown messages.
  - ER: does not use `WebotRobot`; keeps its own receiver loop and imports `messages.parse_config`.

## Sensor noise (`sensors.apply_noise`)

`noise_std` is a fraction of full scale (`0.02` = 2%). `noise_std == 0` draws
nothing (bit-identical to unnoised). Fixed draw order per step: `gs0..gs2`, then `d0..d7`.

- Ground: `gs_raw += N(0, noise_std * GS_NOISE_SCALE)` with `GS_NOISE_SCALE = 530`
  (`860 - 330`). Applied in raw units to avoid clamp-induced bias on white floor.
- Proximity: `d = clip(d + N(0, noise_std * PS_MAX_RANGE), 0, PS_MAX_RANGE)`
  (post-lookup, equivalent to adding `noise_std` to normalised closeness; raw `ps` stays untouched).

## Evaluation interface (planned `scripts/webot/evaluate.py`)

Resets, times, judges, and records only — noise is injected inside the controller via `config`.

```python
run(controller_factory, world, conditions, trials) -> list[dict]
```

- Conditions: `(maze, yaw_deg, noise_std)` where `maze` is `"A"` (mark hidden,
  `z = -0.10`) or `"B"` (mark flush, `z = -0.0249`).
- Reset per trial: translation `[0.007, 0, 0.35]`, rotation `Ry(yaw_deg) · R0`
  (`Ry` about world `+Y`, ground on `x–z`), mark position, `resetPhysics()` on robot and mark.
- Horizon & success: max `60 s`; success at first pose with `side * x >= 0.30`
  and `-0.40 <= z <= -0.05` (`side = -1` for A, `+1` for B).
- Output row keys: `maze, yaw_deg, noise_std, seed, success, wrong, t_success, path_m, collisions`.
- Paired protocol: share the same yaw grid and `(yaw, noise, seed)` with
  `seed = 1000 + trial`; integrate time, path length, and contact stats over the
  same window for all controllers (up to first success, or full `60 s`).
- Start adapters: only `config` is shared across controllers (ER uses text
  `genes`/`start`/`stop`; NR uses JSON), so `controller_factory` carries the
  per-controller start adapter.
