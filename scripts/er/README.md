# Evolutionary Robotics (ER) — e-puck T-maze

This package is the ER part of CW2. It evolves a small feedback controller for
the supplied e-puck T-maze worlds, evaluates it on **T-maze A** (no black mark,
turn left) and **T-maze B** (black mark, turn right), and provides the scripts,
model, logs and result figures needed to reproduce the numbers in the poster.

The submitted controller is `models/er/best_genome.json`. The Webots entry
points are `controllers/er` (robot) and `controllers/er_supervisor` (training /
evaluation). Everything the controller needs is inside `scripts/er`; the ER
package does **not** import the Lab 4 starter controllers.

中文介绍图（任务、记忆控制回路与遗传算法训练流程）：
[er_overview.svg](er_overview.svg)（可编辑矢量版），
[PNG 导出版](../../results/er/figures/er_overview.png)。

![ER 任务与控制流程介绍](er_overview.svg)

## 中文摘要

- 控制器：3 个地面传感器 + 8 个接近传感器 → 1 个显式**双稳态记忆单元** `m`
  → 8 个 tanh 隐藏单元 → `drive` / `turn` 两个输出 → 左右轮速。
- 记忆机制：`m ← tanh(a·m + b·cue + c)`，`cue` 是三个地面传感器黑度的平均值。
  A 图没有黑线，`m ≈ -1`；B 图看到黑线后 `m` 锁存到 `+1` 并在黑线离开视野后
  保持为正，直到路口。A/B 的差别只体现在这一个状态上，不存在“转向标志位”。
- 遗传算法：种群 32，锦标赛选择（5 个候选），单点交叉（0.85），高斯变异
  （0.10，步长自适应），精英保留 2，50 代；每个个体在 A、B 两个配置里各跑一次
  Webots 试验，适应度为两者平均。
- 结果：标准 10 次/图 100% 成功，A/B 平均完成时间 8.63 s / 7.47 s；
  起始朝向 ±10° + 传感器噪声 0.02 的 60 次试验 100% 成功；
  噪声 0.05、朝向 ±15° 也 100%。深区测试（|x| ≥ 0.34）仍能进入臂末端
  （A x=-0.381 m，B x=+0.385 m）。
- 代价：从零进化 50 代约 490 s 墙钟（1600 个个体评估，约 6.4 万模拟秒）；
  最终模型运行时每 32 ms 控制步约 6.5 µs（纯 Python），训练成本与运行时成本
  完全分离。

## Files

| Path | Purpose |
| --- | --- |
| `scripts/er/network.py` | memory unit + feed-forward policy, genome encode/decode |
| `scripts/er/sensors.py` | ground/proximity normalisation (same lookup as BBR/NR) |
| `scripts/er/ga.py` | population, tournament selection, crossover, mutation, elitism |
| `scripts/er/fitness.py` | T-maze potential, reward zones and fitness equation |
| `scripts/er/supervisor.py` | Webots supervisor: reset, handshake, trials, GA, evaluation |
| `scripts/er/controller.py` | Webots e-puck controller (supervised and standalone modes) |
| `scripts/er/train.py` | launch one training run in Webots |
| `scripts/er/evaluate.py` | launch evaluation trials in Webots |
| `scripts/er/plots.py` | regenerate the figures in `results/er/figures/` (matplotlib, analysis only) |
| `controllers/er/` | Webots entry point for the robot |
| `controllers/er_supervisor/` | Webots entry point for the supervisor |
| `worlds/er_tmaze.wbt` | copy of the supplied world with ER controller names (geometry unchanged) |
| `models/er/best_genome.json` | final evolved genome (125 genes) |
| `results/er/train_*` | evolution logs (`evolution.csv`, `summary.json`) |
| `results/er/eval_*` | evaluation trials and summaries |
| `results/er/figures/` | evolution, trajectory, memory, network and metric figures |
| `results/er/summary.csv` | combined result table used below (physical-domain noise) |
| `results/er/summary_normalised_noise.csv` | previous table (noise added to the normalised inputs), kept for comparison; raw rows in `results/er/eval_*_v1norm/` |

## Task interface (unchanged from the Lab 4 world)

* e-puck start pose: `translation 0.007 0 0.35`, `rotation -0.5 0.5 0.5 2.09`.
* T-maze A: black mark at `0.01 -0.1 0.193` (below the floor, invisible).
* T-maze B: black mark at `0.01 -0.0249 0.193` (top flush with the floor).
* Wheel limit: ±6.28 rad/s. Sensors: `ps0..ps7`, `gs0..gs2`.
* No GPS, no world geometry changes, no change to the mark's x/z position.
* Trial limit in the final evaluation: 60 s; success is the first entry into the
  correct reward zone (`side*x >= 0.30`, `-0.40 <= z <= -0.05`).

The supervisor resets pose, physics and mark before **every** trial, including
every fitness evaluation. The robot receives each candidate genome over the
same emitter/receiver pair used by the Lab 4 supervisor.

## Controller

![network](../../results/er/figures/network.png)

### Inputs

The 11 sensor inputs are normalised exactly as in the Lab 4 helper:

* ground: `blackness = clamp((860 - gs) / 530, 0, 1)` (white ≈ 0, black ≈ 1);
* proximity: raw value → distance with the Lab 4 lookup table → `1 - d/0.07`,
  so 1 means touching a wall.

### Memory unit

```
cue = (blackness(gs0) + blackness(gs1) + blackness(gs2)) / 3
m   = tanh(a * m_prev + b * cue + c)
```

`a`, `b`, `c` are genes (evolved values in the submitted model:
`a = 2.2855`, `b = 1.5728`, `c = -0.2594`).  The unit is bistable:

* no mark → `m` converges to ≈ **-0.986** (cue = 0) / **-0.99** on the white
  floor (cue ≈ 0.026);
* mark seen → `m` saturates at ≈ **+0.998**; after the mark leaves the ground
  sensors it relaxes to the positive fixed point of the white floor,
  ≈ **+0.96** (0.959 at cue = 0; the deep-zone trace reads 0.961 at the
  junction, z ≈ -0.08);
* the update is reset to `m = 0` at the beginning of every trial.

The flip is a saddle-node bifurcation of `m = tanh(a·m + b·cue + c)`: the
negative fixed point disappears when

```
cue* = (0.75·a - atanh(0.75) - c) / b ≈ 0.64
```

i.e. the latch flips only when the three-sensor mean blackness exceeds ≈ 0.64.
Below that the negative attractor still exists: at cue = 0.6 the three roots are
-0.852 (stable), -0.609 (unstable -- the boundary between the two basins) and
+0.995 (stable), so a negative `m` stays negative; at cue = 0 they are
-0.987 / 0.204 / 0.959.  The ≈ 0.11 m mark drives the cue to ≈ 1.0, so the
margin is large.  This threshold is the useful robustness boundary for the
report.

Averaging the three ground sensors (rather than taking the maximum) is a
deliberate robustness choice: in one evaluation the first ground-sensor frame
was a stale black reading under a single sensor.  A maximum-based latch was set
by that single frame and turned the wrong way in T-maze A; the average rejects
single-sensor dropouts while still reaching 1.0 over the real 0.11 m mark.
The trace below is from the final controller and shows the latch (T-maze B)
and the absence of a latch (T-maze A).

![memory](../../results/er/figures/memory.png)

### Policy and outputs

The eight hidden units receive the 11 sensors plus `m`:

```
h_j = tanh(b_h[j] + Σ_i W_in[j,i] * x_i),   x = [sensors..., m]
drive = tanh(b_out[0] + Σ_j W_out[0,j] * h_j)
turn  = tanh(b_out[1] + Σ_j W_out[1,j] * h_j)
left  = (drive - turn) * 6.28
right = (drive + turn) * 6.28
```

The drive/turn decomposition follows differential-drive kinematics and makes
the search easier than evolving two independent wheel speeds.  The only state
carried between 32 ms control steps is `m`; the hidden layer is feed-forward.
This was a deliberate change from a fully recurrent RNN, which evolved a
solution that was numerically fragile: it used a high-dimensional transient
rather than a clear memory state, and a 2 cm shift in the approach trajectory
could flip the B turn.  The isolated latch is both easier to evolve and much
more robust.

### Genome

125 genes, each clipped to `[-3, 3]`:

| Part | Count |
| --- | --- |
| memory `a`, `b`, `c` | 3 |
| `W_in` (8 × 12) | 96 |
| hidden biases | 8 |
| `W_out` (2 × 8) | 16 |
| output biases (drive, turn) | 2 |

## Genetic algorithm

`scripts/er/ga.py` adapts the Lab 4 operators and fixes the rates that were
left as `?` exercises in the starter file.

| Component | Choice |
| --- | --- |
| Population | 32 (from-scratch run); 24 / 16 in refinements |
| Initialisation | random weights; memory `a≈2.0, b≈1.5, c≈-0.5`; drive bias 0.5 |
| Parent selection | tournament, 5 candidates, fittest wins |
| Crossover | one-point, rate 0.85 |
| Mutation | per-gene Gaussian, rate 0.10, σ = 0.12; 1% large step (σ = 0.5) |
| Adaptive σ | ×1.25 after a generation without improvement, ×0.9 on improvement, clamped to [0.05, 0.45] |
| Survivor selection | elitism 2, then offspring fill the population |
| Stopping | fitness target, or 15 generations without improvement, or a wall-clock budget |
| Trials per genome | one A trial + one B trial per generation (training), fitness = mean |

The **fitness** is computed by the supervisor from the pose trace and the
robot's contact statistics:

```
phi = 0.45 * stem_progress                                  (stem, z >= -0.08)
    = 0.45 + 0.55 * arm_progress    (correct arm)
    = 0.45 - 0.55 * arm_progress    (wrong arm)

fitness = 60*phi
        + 100*success + 30*(1 - t_success/T)*success
        - 50*wrong_turn
        - 0.35*touch_steps - 0.01*close_steps - 0.05*low_drive_steps
        - 2
```

* Success: correct arm, `|x| >= 0.30`, crossbar depth.
* Wrong turn: wrong arm, `|x| >= 0.18`.
* `touch_steps`: steps with a proximity raw value ≥ 2500 (wall contact);
  `close_steps`: ≥ 1000; `low_drive_steps`: both wheels < 0.5 rad/s.
* `T` is the trial limit (20 s during training, 60 s in the final evaluation).
* Trials stop early on success (training and standard evaluation), so the
  completion time is the first entry into the zone.  The deep-zone test below
  disables that early stop.

## Training and evaluation protocol

All robot motion, sensor reads and fitness evaluations happen inside Webots
R2023b; the Python scripts only launch Webots with the appropriate
`controllerArgs`.  Training uses the supplied world with a 20 s safety cap
(successful controllers finish in 8–9 s); final evaluation uses the common 60 s
limit.

### Reproduce the reported model

```sh
# from the repository root
python scripts/er/train.py --seed 2 --population 32 --generations 50 \
    --trial-seconds 20 --target 185 --patience 15 \
    --out results/er/train_mem_seed2

# optional robustness refinement (yaw ±12°, sensor noise 0.02, 2 trials/maze)
python scripts/er/train.py --seed 7 --population 24 --generations 20 \
    --trial-seconds 20 --maze-repeats 2 --train-yaw 12 --train-noise 0.02 \
    --seed-genome results/er/train_mem_seed2/best_genome.json --local-search \
    --target 190 --patience 8 --mutation-sigma 0.08 \
    --out results/er/train_mem_jitter

# final local refinement (this produced models/er/best_genome.json)
python scripts/er/train.py --seed 11 --population 16 --generations 8 \
    --trial-seconds 20 --maze-repeats 2 --train-yaw 12 --train-noise 0.02 \
    --seed-genome results/er/train_mem_jitter/best_genome.json --local-search \
    --target 190 --patience 5 --mutation-sigma 0.06 \
    --out results/er/train_final_refine
```

`train.py` installs the best genome into `models/er/best_genome.json` unless
`--no-install` is passed.  Each run writes `evolution.csv`, `summary.json` and
`best_genome.json` into its output directory.

### Evaluate

```sh
# standard: 10 trials per maze, 60 s limit
python scripts/er/evaluate.py --genome models/er/best_genome.json \
    --trials 10 --trial-seconds 60 --success-x 0.30 \
    --out results/er/eval_standard

# shared perturbation: starting yaw ±10°, sensor noise 0 / 0.02
python scripts/er/evaluate.py --genome models/er/best_genome.json \
    --trials 3 --trial-seconds 60 --success-x 0.30 \
    --yaw-list=-10,-5,0,5,10 --noise-list=0,0.02 \
    --out results/er/eval_robust

# stress: noise 0.05, and starting yaw ±15°
python scripts/er/evaluate.py --genome models/er/best_genome.json \
    --trials 5 --trial-seconds 60 --success-x 0.30 --yaw-list=0 \
    --noise-list=0.05 --out results/er/eval_noise05
python scripts/er/evaluate.py --genome models/er/best_genome.json \
    --trials 3 --trial-seconds 60 --success-x 0.30 --yaw-list=-15,15 \
    --noise-list=0 --out results/er/eval_yaw15

# deep reward-zone test: require |x| >= 0.34 and do not stop at first entry
python scripts/er/evaluate.py --genome models/er/best_genome.json \
    --mazes A,B --trials 1 --trial-seconds 30 --success-x 0.34 \
    --no-stop-on-success --trace --out results/er/eval_deep
```

`evaluate.py` writes `eval_trials.csv`, `summary.json`, and (with `--trace`)
per-step CSVs containing pose, ground readings, the memory value, hidden
activations and wheel commands.

### Webots GUI

Copy `controllers/er/runtime.ini.example` and
`controllers/er_supervisor/runtime.ini.example` to `runtime.ini` and set
`COMMAND` to a Python 3 interpreter that can import Webots' `controller`
package.  Then open `worlds/er_tmaze.wbt`; the supervisor's `controllerArgs`
are `--mode demo`, so it runs T-maze A and T-maze B with the saved model.  For
training in the GUI, change the supervisor's `controllerArgs` to
`--mode train ...` (the same options as `train.py`).  The e-puck controller can
also be run standalone with
`--genome models/er/best_genome.json --auto` if the supervisor is disabled.

## Results

All numbers below are from actual Webots runs; the per-trial rows are in
`results/er/eval_standard/`, `eval_robust/`, `eval_noise05/` and
`eval_yaw15/` (`summary.json` + `eval_trials.csv`), and the combined table is
`results/er/summary.csv`.

| Condition | Trials / maze | A success | B success | A time (s) | B time (s) | A path (m) | B path (m) | A touch / trial | B touch / trial |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| standard | 10 | 100% | 100% | 8.630 | 7.469 | 0.813 | 0.760 | 0.8 | 0.0 |
| yaw ±10°, noise 0–0.02 | 30 | 100% | 100% | 8.703 ± 0.145 | 7.484 ± 0.137 | 0.812 | 0.761 | 0.4 | 0.0 |
| noise 0.05 | 5 | 100% | 100% | 8.723 ± 0.222 | 7.584 ± 0.143 | 0.810 | 0.760 | 0.2 | 0.0 |
| yaw ±15° | 6 | 100% | 100% | 8.768 ± 0.040 | 7.664 ± 0.121 | 0.812 | 0.762 | 0.5 | 0.0 |
| deep zone (\|x\| ≥ 0.34) | 1 | 100% | 100% | 8.928 | 7.744 | 0.908 | 0.866 | 1.0 | 0.0 |

The perturbation rows were regenerated with the shared physical-domain noise
model (`scripts/webot`): the noise is a fraction of full scale added to the raw
ground counts and, after the lookup, to the proximity distance.  The earlier
numbers added the noise to the normalised inputs; they are kept unchanged in
`results/er/summary_normalised_noise.csv`, with their per-trial rows in the
`results/er/eval_*_v1norm/` directories.  The two models differ only in how
the noise interacts with the normalisation clamps (white floor sits in the dead
zone of the blackness clamp) and in the RNG draw order, so the no-noise
standard rows are identical and the perturbation rows move by at most 0.1 s:
robust A 8.642 → 8.703 s, B 7.505 → 7.484 s; noise 0.05 A 8.666 → 8.723 s,
B 7.475 → 7.584 s.  The yaw ±15° row carries no noise and is bit-identical to
the previous table (8.768 / 7.664 s), which isolates the change to the noise
model.

**Contact statistics.**  `collisions` is the mean number of `touch_steps` per
trial, where a touch step is one with a raw proximity reading ≥ 2500.  All the
contact is on maze A (11 touch steps over the 30 robust trials, 1 at noise
0.05, 3 at yaw ±15°); maze B has none.  The A turn grazes the junction wall
while the B turn does not, so this A/B asymmetry is a property of the turn
geometry rather than of the noise condition.

**Figures.**  `scripts/er/plots.py` regenerates the PNGs in
`results/er/figures/` (matplotlib; analysis only, not part of the controller).
Every data panel is a no-noise run, so the figures are unaffected by the
change of noise model: `evolution.png` comes from
`results/er/train_mem_seed2/evolution.csv`, `trajectories.png` and
`memory.png` from the deep-zone traces in `results/er/eval_deep/`, and
`metrics.png` from the `standard` rows of `results/er/summary.csv` (10 trials
per maze, 8.630 / 7.469 s, 0.813 / 0.760 m, 0.8 / 0.0 touch steps per trial).
`network.png` is the architecture diagram.  The deep-zone traces use a 30 s
trial limit (the standard evaluation uses 60 s).

The script needs matplotlib installed for the interpreter running it:

```sh
python -m pip install matplotlib
python scripts/er/plots.py
```

For a repository-local installation on CPython 3.14, use:

```sh
python -m pip install --only-binary=:all: --target _tmp/pylibs-cpython-314 matplotlib
python scripts/er/plots.py
```

The optional local directory is `_tmp/pylibs-<sys.implementation.cache_tag>`
(`cpython-314` for CPython 3.14).  Installed environment packages take priority.
The old `_tmp/pylibs` contains CPython 3.11 binary extensions and is no longer
loaded: NumPy/matplotlib binaries must match the running Python version.

The five perturbations share the prescribed start pose only at yaw 0°; yaw
offsets are applied about the world up axis (rotation `Ry(yaw) · R0`).  No
geometry or mark position is changed.

**Determinism.**  Webots reproduces a given trial sequence exactly: the
regenerated standard run gives the same per-trial success times and path
lengths as before.  The SD quoted for the perturbation rows therefore reflects
the spread of the perturbed conditions (yaw, noise), not run-to-run
randomness; the standard-condition trial-to-trial SD (0.05 s / 0.08 s) comes
from the residual physics state that each reset leaves behind, so it must not
be read as sampling error.


**Deep-zone test.**  With `--success-x 0.34 --no-stop-on-success` the robot
does not stop at the 0.30 threshold: it continues to the end of the arm and
stops at `x = -0.381 m` (A) and `x = +0.385 m` (B), both within ~0.03 m of the
end wall.  This shows that the 0.30 success threshold is not being gamed.

**Robustness.**  The controller succeeds at every tested combination of yaw
(-15° … +15°) and sensor noise (0 … 0.05).  The ±10°/0.02 condition is the
shared perturbation used in the comparison table; each cell contains 3 trials,
so the 100% cells are 30/30 per maze.  Completion times are stable across all
perturbations: standard A `8.63 ± 0.05 s` (n=10), B `7.47 ± 0.08 s` (n=10);
robust A `8.70 ± 0.15 s` (n=30), B `7.48 ± 0.14 s` (n=30, the SD is the spread
over the ten yaw/noise cells); noise 0.05 A `8.72 ± 0.22 s` (n=5), B
`7.58 ± 0.14 s` (n=5); yaw ±15° A `8.77 ± 0.04 s` (n=6), B `7.66 ± 0.12 s`
(n=6).  Path length stays between 0.760 and 0.813 m in every condition; its
standard deviation within a condition is below 2 mm.

![trajectories](../../results/er/figures/trajectories.png)

## Memory and state analysis (working notes for the group)

> These bullets and measurements are working notes for the group's own
> discussion.  The poster/video wording and the reflective analysis must be
> written by the group in their own words, following the coursework AI rules.

* **Where the cue is represented.**  The three ground sensors are averaged into
  `cue`; the only persistent variable is the memory unit `m`.  There is no
  turn-direction flag, no marker flag, and no lookup table of positions.
* **How it persists.**  `m` has an evolved self-connection `a = 2.2855` and
  bias `c = -0.2594`, making the update bistable.  A black mark drives `m` to
  ≈ +0.998; when the floor returns to white, the positive fixed point is still
  ≈ +0.96, so the cue survives the several seconds between the mark and the
  junction.  Without a mark, `m` sits at ≈ -0.986.
* **How it changes the turn.**  The hidden layer sees `m` as a 12th input; the
  `turn` output is a function of the hidden state.  In A, the negative `m`
  biases the junction policy to the left turn; in B, the positive `m` biases it
  to the right turn.  The trace figure shows this directly: the only difference
  between the two runs is the value of `m` when the robot reaches the junction.
* **Failure mode.**  A sustained false black reading over the whole mark-sized
  area would set the latch, and a controller that reaches the junction after a
  very long delay would still see the (slowly decaying) latch.  The latch is
  deliberately slow: it is not a general working-memory system, only a
  one-bit cue detector with an evolved time constant.

## Cost: evolution vs runtime

| Run | Population × generations | Genotype evaluations | Wall time |
| --- | ---: | ---: | ---: |
| from scratch (`train_mem_seed2`) | 32 × 50 | 1,600 | 489.9 s |
| jitter refinement (`train_mem_jitter`) | 24 × 18 | 432 | 270.2 s |
| final refinement (`train_final_refine`) | 16 × 6 | 96 | 55.9 s |

Each genotype is evaluated on both mazes.  The from-scratch run uses one trial
per maze (two 20 s Webots trials per genome), so it is about 64,000 simulated
seconds (≈ 17.8 h) of robot time, compressed to 490 s wall-clock by Webots fast
mode.  The two refinement runs use two trials per maze (four 20 s trials per
genome), adding 34,560 s and 7,680 s of simulated time.  The full development
cost is therefore about 106,000 simulated seconds (≈ 29.5 h) in ≈ 816 s
(13.6 min) of wall-clock time.

At runtime the controller performs about 114 multiply-adds and eleven `tanh`
evaluations per 32 ms control step.  On the test laptop a pure-CPython
`MemoryController.step` takes about **6.5 µs** (≈ 155,000 steps/s), i.e. far
below 1% of the 32 ms control period.  Evolution cost is therefore paid once
offline; the deployed controller is as cheap as the hand-written BBR/NR
controllers.

## ER vs BBR and NR (working notes, not final poster text)

> These are technical comparison notes and ER measurements for the group to
> build on; the final critical comparison should be written by the group.

* **BBR** stores the cue in the robot's pose/environment (wall-following side)
  and in persisting behaviour activation; **ER** stores it in one evolved
  analog state `m`; **NR** must store it in spiking neural dynamics.  The three
  mechanisms produce similar paths but are not the same computation.
* ER is the only approach here whose controller parameters were searched
  automatically; the cost is the 13.6 min offline evolution, not runtime.
* ER's memory is a single scalar and is less expressive than a spiking network,
  but it is interpretable: the trace of `m` explains the turn decision.
* BBR has no training cost and is deterministic; NR has no evolutionary cost
  but needs careful parameter prediction.  ER's advantage is that the
  sensor-to-wheel mapping and the memory time constant are both discovered from
  the fitness function.

## Limitations

* Training uses a 20 s cap; a controller that would solve the maze after 20 s
  is not discovered (the final 60 s evaluation is more generous).
* The memory is one bit.  A long dark floor patch would be treated as a cue;
  the current world has only the prescribed mark, so this is not exercised.
* The policy is feed-forward apart from `m`; a different maze geometry would
  require retraining, whereas the BBR behaviour could be re-tuned by hand.
* The reported results use one seed for the final model.  Different seeds find
  different weightings, although the memory architecture constrains them to
  the same qualitative strategy.
* Starting yaw beyond ±15° and sensor noise beyond 0.05 were not tested.

## Credits, reused code and AI use

The GA operators and the Webots supervisor/controller scaffolding are adapted
from the F21RO Lab 4 starter code:

* `scripts/er/ga.py` — tournament selection, one-point crossover, per-gene
  mutation and elitism adapted from `controllers/supervisorGA - ER/ga.py`
  (the `?` rate exercises are replaced by explicit rates).
* `scripts/er/network.py` — flat weight-vector layout follows
  `controllers/epuck_python - ER/mlp.py` (Nicolas P. Rougier, BSD licence);
  the recurrent/memory architecture and drive/turn decoding are new.
* `scripts/er/supervisor.py` — pose reset, mark reset and emitter/receiver
  handshake adapted from `controllers/supervisorGA - ER/supervisorGA - ER.py`.
* `scripts/er/controller.py` — e-puck device setup and 32 ms loop adapted from
  `controllers/epuck_python - ER/epuck_python - ER.py`.

All reused logic has been moved into `scripts/er`; the Lab 4 starter folders
are left untouched for reference and are not imported at runtime.

The ER code, figures and this README were produced with AI coding assistance
and then executed and checked in Webots during development.  The group's
separate AI reflective statement covers the prompting/review process; no
evaluation data in this README was fabricated — every table row is backed by a
CSV in `results/er`.
