# Neurorobotics controller

Run commands below from the repository root with Python 3 and Webots R2023b.
The controller uses the standard library only. Parameters are hand set; no
evolutionary algorithm trains the SNN.

## Controller overview

![NR overview: sensory currents, recurrent cue memory, turn selection and motor spike decoding](neural_overview.svg)

The diagram summarises functional connections; maze routes are schematic.

## Neural implementation

`nr_controller.py` simulates 11 neurons. Each control update uses
`u = max(0, leak * v + current)`, emits a spike when `u >= threshold`, and
resets the membrane. Decision and memory neurons reset to zero; motor neurons
subtract the threshold to retain fractional rate information. Motor input is
saturated to at most one threshold per substep to prevent a backlog of voltage.

Ground values become continuous blackness currents, averaged over three
sensors. The cue neuron integrates `0.22 * blackness` with leak 0.92. At the
default threshold one fully black frame, or one persistently black sensor with
two white sensors, cannot latch memory. A sustained marker excites two recurrent
memory neurons. Self and mutual excitation retain activity after the marker.
The recurrent weights scale with threshold so that changing the sensory firing
threshold does not trivially disable an already acquired memory.
NR uses 900 as its white-floor reference; ER uses 860. Both use a 530-count
normalization span. The shared noise scale of 530 comes from ER's 860−330
calibration, rather than NR's white reference.

Proximity distances become bounded openness currents. Weighted currents drive
the junction and alignment neurons. The two mutually inhibitory turn neurons
receive junction spikes and opposing memory biases. A turn ends when the
alignment neuron responds to an open front and summed side-wall currents; there
is no fixed turn duration. A recurrent `turned` neuron prevents a second turn.
An end-wall neuron inhibits drive after the turn.
`junction` and `aligned` have leak 0: they are instantaneous threshold units,
not temporal integrators. The cue and recurrent neurons provide the network's
temporal integration and retention; motor neurons use leak 1 with subtractive
reset. Thus the network combines LIF neurons and memoryless threshold units.

Signed side and diagonal sensor currents excite/inhibit the two motor neurons,
which update 24 times per 32 ms sensor step. Their spike counts decode as
`6.28 * spikes / 24` rad/s, with differential turn spikes added. `motor_gain`
scales decoded commands, which are clamped to ±6.28 rad/s. Forward velocity
depends on neural activity and front-wall current; it is not matched to ER's
full-speed command. Speed differences affect completion-time comparisons.

Retained directional information lives in neuron voltages/spikes. Maze labels,
robot pose, reward locations and a desired direction never enter the network.
Python handles normalization, weighted currents, neural updates, motor decoding,
recording and the trial communication protocol.

## Closed-loop evaluation

```sh
python scripts/nr/evaluate.py --trials 10 --trial-seconds 60
```

Use `--webots PATH` if automatic discovery cannot find Webots, and `--out PATH`
for a new output directory. Existing results are protected from overwriting.
Generated worlds, controller shims and interpreter configuration stay under
`_tmp/nr_runs/`. The supplied world is copied with only controller names and
controller arguments replaced. Before each trial the supervisor resets the
prescribed pose: `translation = 0.007 0 0.35`,
`rotation = -0.5 0.5 0.5 2.09`. Marker translations are
A: `0.01 -0.1 0.193`, B: `0.01 -0.0249 0.193`.
Neural state is recreated; sensors settle while motors are stopped.

The supervisor observes the robot but never steers it. Each trial lasts the full
60 seconds, including after reward entry. Success is the first sample with the
correct sign of x, `abs(x) >= 0.30`, and `-0.400 <= z <= -0.050`, matching ER.
Wrong turn is entering the opposite arm past `abs(x) >= 0.18` with `z <= -0.05`.
For new runs, path length and contact statistics cover samples up to and
including the first success, or the full limit when unsuccessful. Traces still
record the full 60 seconds. Path length is sampled displacement in the x-z
plane. `touch_steps` (raw ps ≥2500)
and `close_steps` (raw ps ≥1000) are proximity proxies, not physical contact
sensor measurements.

Files in the output directory:

- `configuration.json`: parameters and generated world path.
- `eval_trials.csv`: first-success-window metrics, with separately named
  `full_trial_*` metrics, seed, yaw, noise and relative trace filename.
- `config_received.jsonl`: robot-side noise setting and first-input RNG digest,
  verified against seed `1000 + trial` after that frame's 11 sensor draws.
- `summary.json`: success rates and mean completion times.
- `trace_A_0.csv` etc.: sensors, raw ps, pre-reset membranes, spikes, motor spike
  counts, wheel commands, elapsed time and measured pose.

`results/nr/summary.csv` collects the standard and three perturbation sets using
the first-success window. `results/nr/verification.json` records independent
raw-trace checks, per-trace hashes and the unchanged neural-class fingerprint.

Pose samples are joined to neural telemetry by absolute Webots timestamp `t`,
avoiding a one-step emitter/receiver delay. `heading_deg` is measured from local
+X: 0° points along the stem toward -Z, negative toward the left arm, and positive
toward the right arm. Motor voltages and binary spikes show the final substep;
spike counts cover the full 32 ms.

The original `results/nr/eval_standard/eval_trials.csv` and `summary.json` retain
their full-60-second statistics for provenance. Use its
`first_success_trials.csv` and `first_success_summary.json` for comparisons;
these are recomputed from the unchanged traces. Completion times are unchanged.

Perturbation runs use the group's shared physical-noise implementation,
the ER evaluator's `Ry(yaw) * R0` world-Y rotation and seed `1000 + trial`.
The SNN parameters remain fixed at threshold 1 and motor gain 1.

```sh
python scripts/nr/evaluate.py --trials 3 --yaw-list=-10,-5,0,5,10 --noise-list=0,0.02 --out results/nr/eval_robust
python scripts/nr/evaluate.py --trials 5 --yaw-list=0 --noise-list=0.05 --out results/nr/eval_noise05
python scripts/nr/evaluate.py --trials 3 --yaw-list=-15,15 --noise-list=0 --out results/nr/eval_yaw15
python -m scripts.nr.metrics results/nr/eval_standard
```

The robust set has 30 trials per maze, noise-0.05 has 5, and yaw-15 has 6.
Each condition cell uses the same seeds as ER. After the ten stationary sensor
steps, JSON config and start are sent together; the first active sensor sample
receives the first 11 noise draws. A first-frame robot-side RNG digest checks
this explicitly. ER's previously recorded trials apply config before their
handshake/settling steps, so identical seed labels do not imply identical
sample-by-sample noise sequences at the first active control step. The shared
distribution, yaw grid and per-trial seed labels are matched.

NR time zero is the first neural sensor sample, as in the original recordings;
ER measures from its start command and BBR includes its startup period. This
small timing-origin difference is retained and must be stated in comparisons.

## Standalone, replay and parameter runs

```sh
python controllers/nr/nr.py --demo
python controllers/nr/nr.py --replay results/nr/eval_standard/trace_B_0.csv --trace results/nr/replay_B.csv
python controllers/nr/nr.py --replay results/nr/eval_standard/trace_B_0.csv --motor-gain 1.2 --trace results/nr/replay_B_gain.csv
python scripts/nr/evaluate.py --trials 3 --threshold 1.2 --out results/nr/threshold_trial
python scripts/nr/evaluate.py --trials 3 --motor-gain 1.2 --out results/nr/gain_trial
```

Replay starts from zero neural state and reads the recorded sensor sequence.
Identical parameters reproduce neural and motor traces. Changed wheel outputs
do not influence later replay inputs. `threshold` changes sensory and motor
firing thresholds while recurrent synapses scale with it; `motor_gain` changes
only the output decoder. Change one parameter at a time. Implementation test
hypotheses were recorded before parameter runs in
`results/nr/experiments/plan.json`; these are not final coursework analysis.

The threshold experiment changes excitability in `cue`, `junction`, `aligned`
and the motor neurons. Inputs to `m1`, `m2`, `turn_left`, `turn_right` and
`turned` scale with threshold, leaving their normalized dynamics unchanged.
The stop neuron has scaled recurrent/gating weights but unscaled sensory input,
so its sensory response also remains threshold dependent. A synthetic junction
with front distance 0.029 m supplies about 1.02 current: it fires at threshold
1.0 and stays silent at 1.2. A closed-loop robot can approach closer and supply
more current; the synthetic demo is not a closed-loop success test.

In the saved standard traces, the first `turned` spike occurs at headings
A: −82.14° to −71.54°, B: +73.16° to +90.02°. This event ends the rotation;
wall-following feedback subsequently corrects the remaining heading error.
These values describe the recorded transition, not an exact 90° turn.

In supervised mode the shared `WebotRobot` owns the receiver. It consumes
plain-text or JSON `config` messages and exposes other traffic through
`drain_messages()`. NR accepts JSON `reset`/`start`/`stop` commands from that
inbox and ignores malformed or unrelated messages. The SNN never reads the
receiver directly.

For GUI use, copy a supplied world beside `ground.png`, select `nr` for the
e-puck and `<none>` for the supervisor, and reset to the pose specified above.
The controller stops after 60 seconds of simulation time. `--trace PATH` saves
a CSV to an existing directory. Local `runtime.ini` files are machine specific;
`.example` files show portable configuration.
