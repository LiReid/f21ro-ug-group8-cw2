# Neurorobotics

The e-puck follows the corridor, turns left in T-maze A (no black cue) or
right in T-maze B (black cue), and stops near the end of the chosen arm.
The controller updates every 32 ms and keeps wheel commands within ±6.28 rad/s.

## Network

- A ground reading below 600 excites two mutually connected LIF neurons.
  Their spikes re-excite each other at the next step, keeping the cue active
  after the floor returns to white. Both neurons start silent on each trial.
- At the junction, both side distances exceed 0.060 m and the closest front
  reading reaches 0.030 m. The junction input excites the right-turn neuron
  when the memory neurons spike and the left-turn neuron when they are quiet.
  The selected neuron sustains its spikes through recurrent excitation.
- A neural integrator counts 36 turn spikes and activates a neuron that ends
  the turn and inhibits further junction decisions.
- Drive and steering spike counts determine forward speed and corrections from
  side and diagonal proximity readings. Turn spikes drive the wheels in
  opposite directions. A recurrent stop neuron inhibits drive when the robot
  reaches the wall at the end of the arm.

## Run in Webots R2023b

Make a trial copy of the supplied world beside the original so it can resolve
`ground.png`. Set the `DEF Controller` e-puck controller to `nr` and the
`DEF GA` supervisor controller to `<none>` for standalone trials. Use the
common Lab 4 trial settings.

| Field | Value |
| --- | --- |
| e-puck `translation` | `0.007 0 0.35` |
| e-puck `rotation` | `-0.5 0.5 0.5 2.09` |
| `DEF Mark` translation for A | `0.01 -0.1 0.193` |
| `DEF Mark` translation for B | `0.01 -0.0249 0.193` |
| Trial duration | 60 s |

Reset the simulation between trials to restart simulation time and neural state.
To record a trial, add two e-puck `controllerArgs` entries, `--trace` and
the absolute path to a CSV file in an existing directory. The CSV records
sensors, membrane potentials before reset, spikes and commanded wheel velocities.
For each motor neuron, the binary spike and voltage are from the final substep
and the spike count covers the full 32 ms.

## Replay and parameter experiments

From the repository root, run with Python 3.

```sh
python controllers/nr/nr.py --demo
python controllers/nr/nr.py --replay B.csv --trace B-replay.csv
python controllers/nr/nr.py --replay B.csv --threshold 1.2 --trace B-replay-threshold.csv
```

Replay starts with zero neural activity and takes its inputs from the sensor
columns of the recording. With identical parameters, its neural and wheel
command traces should match the original. Changes to commands during replay
leave the subsequent sensor readings fixed by the recording.

For closed-loop parameter trials, add `--threshold` and a value, or
`--motor-gain` and a value, to `controllerArgs`. Both default to 1.0.
Threshold changes the firing level of the LIF neurons. The turn integrator
uses its own threshold of 36 spikes. Motor gain scales the decoded wheel
commands before clamping. Repeat both mazes with each parameter changed
individually and write each trial to its own CSV.
