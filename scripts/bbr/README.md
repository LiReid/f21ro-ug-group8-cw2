# BBR

Subsumption-style e-puck controller for the two T-maze configurations:

* T-maze A (no black mark) → turn left at the T-junction.
* T-maze B (black mark in the stem) → turn right.

Uses only the e-puck's 8 proximity sensors (`ps0`–`ps7`) and 3 ground sensors (`gs0`–`gs2`), without GPS, camera, or
changes to the supplied world geometry.

## Files

| Path                                     | Role                                                             |
|------------------------------------------|------------------------------------------------------------------|
| [`bbr_controller.py`](bbr_controller.py) | Subsumption controller (`ActionManager` and 8 behaviour actions) |
| `controllers/bbr/bbr.py`                 | Webots robot controller entry point                              |
| [`supervisor.py`](supervisor.py)         | Single-trial Webots evaluation supervisor                        |
| [`evaluate.py`](evaluate.py)             | Batch perturbation runner (one Webots process per trial)         |

## Architecture

`ActionManager` calls `update(data)` on every action each step (including suppressed ones) and executes the
highest-priority action with `activation(data) > 0.5`:

| Priority | Action                         | Role                                                                                                                                                                                      |
|---------:|--------------------------------|-------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------|
|      200 | `START`                        | Aligns up the stem (if starting from a rotated pose such as the world file's saved orientation), leans toward the left wall, then exits permanently. |
|      121 | `TURN_RIGHT`                   | Executes a ~90° right turn at the T-junction when `FOLLOW_RIGHT` is active.                                                                                                               |
|      120 | `TURN_LEFT`                    | Executes a ~90° left turn at the T-junction when `FOLLOW_LEFT` is active.                                                                                                                 |
|       60 | `SEEK_RIGHT_WALL`              | Triggered by the black mark; steers toward the right wall via PD control until the right wall is clearly nearer than the left.                                                            |
|       50 | `STOP`                         | Latches a full stop at the end of a crossbar arm (front blocked and balanced, both sides near). Placed below `START`/`TURN_*`/`SEEK_RIGHT_WALL` to prevent false stops during manoeuvres. |
|       20 | `FOLLOW_LEFT` / `FOLLOW_RIGHT` | Independent PD wall-following behaviours; `update()` activates whichever side (`d5` vs `d2`) is nearer, and preserves the active follower across open junctions.                          |
|       -1 | `IDLE`                         | Fallback zero-velocity output.                                                                                                                                                            |

### How the black mark selects the turn

The controller stores no explicit marker or turn flag.
Detecting the black mark only activates `SEEK_RIGHT_WALL`, which physically shifts the robot closer to the right wall.
Once it exits, `FOLLOW_RIGHT` naturally becomes active (and `FOLLOW_LEFT` inactive) from the proximity readings,
persists through the open T-junction, and enables `TURN_RIGHT`. Without the mark, `FOLLOW_LEFT` stays active and enables
`TURN_LEFT`.

## Running in Webots

1. Open the unmodified supplied world `worlds/e-puck_Robotics_TMaze_Webots2023.wbt` and keep its default `DEF GA`
   supervisor (`supervisorGA - ER`), which places the e-puck at the prescribed start pose (`[0.007, 0.0, 0.35]`,
   `[-0.5, 0.5, 0.5, 2.09]`). For T-maze B, set `DEF Mark` `translation.y` to `-0.0249` (default `-0.1` is T-maze A).
   (`START` also handles the world file's raw saved pose if run without the supervisor.)
2. Set the e-puck controller (`DEF Controller`) to `bbr` (`controllers/bbr/bbr.py`) and restart the simulation.
3. `controllers/bbr/runtime.ini` is tracked and already configures `PYTHONPATH` for Windows/Linux/macOS.
   If Webots cannot find your Python interpreter, set it in Webots Preferences or add a local `[python] COMMAND` entry.

## Evaluation

Because BBR keeps persistent behavioural state and has no reset handshake, [`evaluate.py`](evaluate.py) launches a
**fresh headless Webots process per trial** using a temporary copy of `worlds/er_tmaze.wbt` (only controller names and
`controllerArgs` are patched).

The protocol matches ER and NR:

* Reset to `[0.007, 0, 0.35]` with pre-rotation `Ry(yaw) · R0`; mark at `y = -0.10` (A) or `y = -0.0249` (B).
* Physical-domain sensor noise via `{"type": "config", "noise": <std>, "seed": 1000 + trial}`.
* 60 s cap; success on first entry to `side * x >= 0.30` with `-0.40 <= z <= -0.05` (path integrated up to that pose).
* Contact telemetry (`touch >= 2500`, `close >= 1000`) is collected via a non-intrusive `WebotRobot` shim without
  modifying controller logic.

Run from the repository root:

```bash
python scripts/bbr/evaluate.py --mazes A,B --trials 10 --yaw-list=0 --noise-list=0 --out results/bbr/eval_standard
python scripts/bbr/evaluate.py --mazes A,B --trials 3 --yaw-list=-10,-5,0,5,10 --noise-list=0,0.02 --out results/bbr/eval_robust
python scripts/bbr/evaluate.py --mazes A,B --trials 5 --yaw-list=0 --noise-list=0.05 --out results/bbr/eval_noise05
python scripts/bbr/evaluate.py --mazes A,B --trials 3 --yaw-list=-15,15 --noise-list=0 --out results/bbr/eval_yaw15
```

Outputs are written to `results/bbr/eval_*/eval_trials.csv` and `summary.json` (combined in `results/bbr/summary.csv`).

## Results

| Condition              | Trials / maze |     A success | B success |     A time (s) |     B time (s) | A path (m) | B path (m) | A touch / trial | B touch / trial | A close / trial | B close / trial |
|------------------------|--------------:|--------------:|----------:|---------------:|---------------:|-----------:|-----------:|----------------:|----------------:|----------------:|----------------:|
| standard               |            10 |          100% |      100% | 30.592 ± 0.000 | 30.560 ± 0.000 |    0.81588 |    0.80182 |               0 |               0 |               0 |               0 |
| yaw ±10°, noise 0–0.02 |            30 | 96.7% (29/30) |      100% | 30.637 ± 0.090 | 30.513 ± 0.144 |    0.81710 |    0.80062 |               0 |               0 |               0 |               0 |
| noise 0.05             |             5 |          100% |      100% | 30.592 ± 0.099 | 30.330 ± 0.121 |    0.81588 |    0.79761 |               0 |               0 |               0 |            18.8 |
| yaw ±15°               |             6 |          100% |      100% | 30.784 ± 0.210 | 30.704 ± 0.158 |    0.81617 |    0.80103 |               0 |               0 |               0 |               0 |
