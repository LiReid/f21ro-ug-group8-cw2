# ER

The final model is `models/er/best_genome.json` (125 genes).
Webots entry points are `controllers/er` (robot) and `controllers/er_supervisor` (training / evaluation).
Uses only `ps0`–`ps7` and `gs0`–`gs2` with no GPS or world geometry modifications.

## Files

| Path                                                  | Purpose                                                              |
|-------------------------------------------------------|----------------------------------------------------------------------|
| [`network.py`](network.py)                            | Bistable memory unit + feed-forward policy, genome encode/decode     |
| [`sensors.py`](sensors.py)                            | Ground/proximity normalisation (shared lookup with BBR/NR)           |
| [`ga.py`](ga.py)                                      | Tournament selection, crossover, adaptive Gaussian mutation, elitism |
| [`fitness.py`](fitness.py)                            | T-maze potential, reward zones, and fitness function                 |
| [`supervisor.py`](supervisor.py)                      | Webots supervisor (`train`, `eval`, `demo` modes)                    |
| [`controller.py`](controller.py)                      | Webots e-puck controller (supervised and standalone modes)           |
| [`train.py`](train.py) / [`evaluate.py`](evaluate.py) | CLI launchers for Webots training and evaluation                     |
| [`plots.py`](plots.py)                                | Regenerates figures in `results/er/figures/` (requires `matplotlib`) |
| `worlds/er_tmaze.wbt`                                 | Auxiliary world copy (same geometry) for ER CLI & `demo` mode        |
| `models/er/best_genome.json`                          | Final evolved genome                                                 |

## Controller Architecture

![network](../../results/er/figures/network.png)

* **Inputs (11):** 3 normalised ground readings (`blackness = clamp((860 - gs) / 530, 0, 1)`) and 8 normalised proximity
  readings (`1 - d / 0.07`, where `1` is wall contact).
* **Bistable memory unit (1 state):**
  ```text
  cue = (blackness(gs0) + blackness(gs1) + blackness(gs2)) / 3
  m   = tanh(a * m_prev + b * cue + c)
  ```
  Reset to `m = 0` at the start of every trial. With evolved parameters (`a = 2.2855`, `b = 1.5728`, `c = -0.2594`), `m`
  settles to `≈ -0.99` on the white floor (T-maze A), flips to `≈ +0.998` when the averaged `cue` exceeds `≈ 0.64` over
  the black mark (rejecting single-sensor dropouts), and remains latched at `≈ +0.96` until the junction (T-maze B).
* **Feed-forward policy:** 8 `tanh` hidden units receive `[sensors..., m]` and output `drive, turn ∈ [-1, 1]`, mapped to
  differential wheel velocities `left = (drive - turn) * 6.28`, `right = (drive + turn) * 6.28`.
* **Genome (125 genes, clipped to `[-3, 3]`):** 3 memory parameters (`a, b, c`), `W_in` (`8 × 12`), 8 hidden biases,
  `W_out` (`2 × 8`), and 2 output biases.

![memory](../../results/er/figures/memory.png)

## Genetic Algorithm & Fitness

| Component           | Setting                                                                                                                 |
|---------------------|-------------------------------------------------------------------------------------------------------------------------|
| Population          | 32 (from scratch), 24 / 16 (refinements)                                                                                |
| Selection & elitism | Tournament (k = 5), elitism = 2                                                                                         |
| Crossover           | One-point, rate 0.85                                                                                                    |
| Mutation            | Per-gene Gaussian, rate 0.10, adaptive σ ∈ [0.05, 0.45] (×0.9 on improvement, ×1.25 on stall) + 1% large step (σ = 0.5) |
| Evaluation          | Mean fitness across T-maze A and B (20 s cap during training; 60 s in final evaluation)                                 |

```text
phi = 0.45 * stem_progress                             (stem, z >= -0.08)
    = 0.45 + 0.55 * arm_progress   (correct arm)
    = 0.45 - 0.55 * arm_progress   (wrong arm)

fitness = 60*phi + 100*success + 30*(1 - t_success/T)*success
        - 50*wrong_turn - 0.35*touch_steps - 0.01*close_steps
        - 0.05*low_drive_steps - 2
```

Success is first entry into the correct arm at `|x| >= 0.30` (`-0.40 <= z <= -0.05`); wrong turn is `|x| >= 0.18` in the
opposite arm. `touch_steps` counts steps with raw proximity ≥ 2500 (`close_steps` ≥ 1000).

## Usage

### Interactive GUI (Webots)

1. Open the unmodified supplied world `worlds/e-puck_Robotics_TMaze_Webots2023.wbt` and keep its default `DEF GA`
   supervisor (`supervisorGA - ER`), which places the e-puck at the prescribed start pose (`[0.007, 0.0, 0.35]`,
   `[-0.5, 0.5, 0.5, 2.09]`). For T-maze B, set `DEF Mark` `translation.y` to `-0.0249` (default `-0.1` is T-maze A).
2. Set the e-puck controller (`DEF Controller`) to `er` (`controllers/er/er.py`) and pass `--auto` in `controllerArgs`
   (automatically loads `models/er/best_genome.json` and starts after a `0.30 s` settling delay).
3. Restart the simulation. (Alternatively, open `worlds/er_tmaze.wbt` directly to run the built-in `er_supervisor --mode demo`
   sequence across T-maze A and B.)

All CLI commands below run from the repository root and launch Webots R2023b automatically.

### Training (reproduce `models/er/best_genome.json`)

```bash
# From-scratch evolution
python scripts/er/train.py --seed 2 --population 32 --generations 50 \
    --trial-seconds 20 --target 185 --patience 15 --out results/er/train_mem_seed2

# Robustness refinement (yaw ±12°, noise 0.02, 2 repeats/maze)
python scripts/er/train.py --seed 7 --population 24 --generations 20 \
    --trial-seconds 20 --maze-repeats 2 --train-yaw 12 --train-noise 0.02 \
    --seed-genome results/er/train_mem_seed2/best_genome.json --local-search \
    --target 190 --patience 8 --mutation-sigma 0.08 --out results/er/train_mem_jitter

# Final local refinement
python scripts/er/train.py --seed 11 --population 16 --generations 8 \
    --trial-seconds 20 --maze-repeats 2 --train-yaw 12 --train-noise 0.02 \
    --seed-genome results/er/train_mem_jitter/best_genome.json --local-search \
    --target 190 --patience 5 --mutation-sigma 0.06 --out results/er/train_final_refine
```

### Evaluation

```bash
# Standard (10 trials/maze, 60 s cap)
python scripts/er/evaluate.py --genome models/er/best_genome.json \
    --trials 10 --trial-seconds 60 --success-x 0.30 --out results/er/eval_standard

# Shared perturbation grid (yaw ±10°, noise 0 / 0.02)
python scripts/er/evaluate.py --genome models/er/best_genome.json \
    --trials 3 --trial-seconds 60 --success-x 0.30 \
    --yaw-list=-10,-5,0,5,10 --noise-list=0,0.02 --out results/er/eval_robust

# Stress tests (noise 0.05; yaw ±15°)
python scripts/er/evaluate.py --genome models/er/best_genome.json \
    --trials 5 --trial-seconds 60 --success-x 0.30 --yaw-list=0 --noise-list=0.05 --out results/er/eval_noise05
python scripts/er/evaluate.py --genome models/er/best_genome.json \
    --trials 3 --trial-seconds 60 --success-x 0.30 --yaw-list=-15,15 --noise-list=0 --out results/er/eval_yaw15

# Deep-zone check (|x| >= 0.34, no early stop, save traces)
python scripts/er/evaluate.py --genome models/er/best_genome.json \
    --mazes A,B --trials 1 --trial-seconds 30 --success-x 0.34 \
    --no-stop-on-success --trace --out results/er/eval_deep
```

## Results

Measured with the shared physical-domain noise model (`scripts/webot`). Raw rows are in
`results/er/eval_*/eval_trials.csv` and combined in `results/er/summary.csv`.

| Condition                | Trials / maze | A success | B success |    A time (s) |    B time (s) | A path (m) | B path (m) | A touch / trial | B touch / trial |
|--------------------------|--------------:|----------:|----------:|--------------:|--------------:|-----------:|-----------:|----------------:|----------------:|
| standard                 |            10 |      100% |      100% |         8.630 |         7.469 |      0.813 |      0.760 |             0.8 |             0.0 |
| yaw ±10°, noise 0–0.02   |            30 |      100% |      100% | 8.703 ± 0.145 | 7.484 ± 0.137 |      0.812 |      0.761 |             0.4 |             0.0 |
| noise 0.05               |             5 |      100% |      100% | 8.723 ± 0.222 | 7.584 ± 0.143 |      0.810 |      0.760 |             0.2 |             0.0 |
| yaw ±15°                 |             6 |      100% |      100% | 8.768 ± 0.040 | 7.664 ± 0.121 |      0.812 |      0.762 |             0.5 |             0.0 |
| deep zone (\|x\| ≥ 0.34) |             1 |      100% |      100% |         8.928 |         7.744 |      0.908 |      0.866 |             1.0 |             0.0 |


![trajectories](../../results/er/figures/trajectories.png)

