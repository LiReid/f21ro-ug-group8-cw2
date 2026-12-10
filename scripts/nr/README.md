# NR

Implemented with the Python standard library only (no evolutionary training). Uses only `ps0`–`ps7` and `gs0`–`gs2`;
maze labels, robot pose, and target directions never enter the network.

## Files

| Path                                   | Role                                                                        |
|----------------------------------------|-----------------------------------------------------------------------------|
| [`nr_controller.py`](nr_controller.py) | 11-neuron SNN, sensor encoding, motor spike decoding, replay & demo         |
| `controllers/nr/nr.py`                 | Webots robot controller entry point                                         |
| [`supervisor.py`](supervisor.py)       | Webots evaluation supervisor (resets, noise/RNG audit, pose-aligned traces) |
| [`evaluate.py`](evaluate.py)           | CLI launcher for closed-loop Webots evaluation                              |
| [`metrics.py`](metrics.py)             | Computes first-success trial metrics and summaries from traces              |

## Network Architecture

Each update computes `u = max(0, leak * v + current)`, fires a spike when `u >= threshold`, and resets the membrane
(hard reset to 0 for decision/memory units; subtractive reset with `leak = 1` and per-substep input saturation for motor
units):

* Cue & memory (`cue`, `m1`, `m2`): Mean ground blackness across `gs0`–`gs2` drives the leaky `cue` unit
  (`leak = 0.92`), rejecting single-frame or single-sensor glitches. A sustained black mark latches the mutually
  excitatory recurrent pair `m1`/`m2`, whose weights scale with `threshold` to preserve memory dynamics.
* Decision & gating (`junction`, `aligned`, `turn_left`, `turn_right`, `turned`, `stop`): Memoryless threshold units
  (`leak = 0`) detect the T-junction and post-turn corridor alignment from proximity openness currents. Mutually
  inhibitory `turn_left`/`turn_right` select direction from memory bias; turns end on `aligned` (no fixed timer),
  recurrent `turned` prevents a second turn, and `stop` inhibits drive at the arm end-wall.
* Motor decoding (`left_motor`, `right_motor`): Side/diagonal proximity currents drive two motor neurons over 24
  substeps per 32 ms step. Spike counts decode to `6.28 * spikes / 24` rad/s plus differential turn spikes, scaled by
  `motor_gain` and clamped to ±6.28 rad/s.

## Usage

### Interactive GUI (Webots)

1. Open the unmodified supplied world `worlds/e-puck_Robotics_TMaze_Webots2023.wbt` and keep its default `DEF GA`
   supervisor (`supervisorGA - ER`), which places the e-puck at the prescribed start pose (`[0.007, 0.0, 0.35]`,
   `[-0.5, 0.5, 0.5, 2.09]`). For T-maze B, set `DEF Mark` `translation.y` to `-0.0249` (default `-0.1` is T-maze A).
2. Set the e-puck controller (`DEF Controller`) to `nr` (`controllers/nr/nr.py`; no extra `controllerArgs` needed).
3. Restart the simulation.

Run all CLI commands below from the repository root with Python 3 and Webots R2023b.

### Closed-loop evaluation

[`evaluate.py`](evaluate.py) builds a temporary copy of the supplied world under `_tmp/nr_runs/` (only controller
names/args changed) and runs all trials in one Webots session. Before each trial, [`supervisor.py`](supervisor.py)
resets pose (`[0.007, 0, 0.35]`, `Ry(yaw) · R0`), mark position, and SNN state, sends shared physical-domain noise
(`seed = 1000 + trial`), verifies the robot's first-frame RNG digest (`config_received.jsonl`), and joins measured poses
to neural telemetry by Webots timestamp.

```bash
# Standard (10 trials/maze, 60 s cap)
python scripts/nr/evaluate.py --trials 10 --trial-seconds 60

# Shared perturbation & stress suites (fixed threshold=1, motor_gain=1)
python scripts/nr/evaluate.py --trials 3 --yaw-list=-10,-5,0,5,10 --noise-list=0,0.02 --out results/nr/eval_robust
python scripts/nr/evaluate.py --trials 5 --yaw-list=0 --noise-list=0.05 --out results/nr/eval_noise05
python scripts/nr/evaluate.py --trials 3 --yaw-list=-15,15 --noise-list=0 --out results/nr/eval_yaw15
```

Outputs include `configuration.json`, `eval_trials.csv`, `summary.json`, `config_received.jsonl`, and full 60 s
per-trial `trace_*.csv` files. Existing output directories are not overwritten.

### Standalone, replay & parameter sweeps

```bash
python controllers/nr/nr.py --demo
python controllers/nr/nr.py --replay results/nr/eval_standard/trace_B_0.csv --trace results/nr/replay_B.csv
python scripts/nr/evaluate.py --trials 3 --threshold 1.2 --out results/nr/threshold_trial
python scripts/nr/evaluate.py --trials 3 --motor-gain 1.2 --out results/nr/gain_trial
```

* `--replay` feeds a recorded sensor trace into a zero-initialised SNN offline (open-loop).
* `--threshold` scales sensory/motor excitability (recurrent synapses scale with it); `--motor-gain` scales decoded
  wheel speeds only.

## Results

Combined first-success-window metrics (`side * x >= 0.30`, `-0.40 <= z <= -0.05`) from `results/nr/summary.csv`:

| Condition              | Trials / maze | A success | B success |    A time (s) |    B time (s) | A path (m) | B path (m) | A touch / trial | B touch / trial |
|------------------------|--------------:|----------:|----------:|--------------:|--------------:|-----------:|-----------:|----------------:|----------------:|
| standard               |            10 |      100% |      100% | 8.870 ± 0.067 | 8.902 ± 0.102 |      0.823 |      0.806 |               0 |               0 |
| yaw ±10°, noise 0–0.02 |            30 |      100% |      100% | 8.867 ± 0.065 | 8.898 ± 0.092 |      0.822 |      0.807 |               0 |               0 |
| noise 0.05             |             5 |      100% |      100% | 9.024 ± 0.075 | 8.966 ± 0.094 |      0.825 |      0.807 |               0 |               0 |
| yaw ±15°               |             6 |      100% |      100% | 8.997 ± 0.106 | 9.072 ± 0.083 |      0.824 |      0.808 |               0 |               0 |

