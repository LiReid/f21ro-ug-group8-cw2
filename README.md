# f21ro UG Group8 cw2

## Group menbers
- a example.hw.ac.uk
- b example.hw.ac.uk
- c example.hw.ac.uk
- d example.hw.ac.uk

### contributions
- a works for xxx
- b works for xxx
- c works for xxx
- d works for xxx

## Problem describption

Imagine a T-Maze with two arms, with food available at the end of each arm
depending on environmental clues (Fig. 1). A “robot-rat” should start at the
beginning of the first T-Maze arm and move forward towards the end of the
second arm by turning right or left at the end of the first arm. The robot should
move forward in the T-Maze while avoiding obstacles (e.g., the T-Maze walls).  
The ‘food/reward’ will be at the end of one of the second arms. If the
“robot-rat” senses a clue in the environment (e.g., a black mark on the floor
in the middle of the first arm), the robot should turn right at the end of the
first-arm corridor. Otherwise, the robot should turn left. (Fig. 1).

For more details, see `./docs/Coursework_2 (CW2)_2026.pdf`.

## status

- bbr: almost finished (claude-opus-5.5)
- er : done (deepseek-v-4.1-flash) - see `scripts/er/README.md`
- nr : still working (gpt-6.2-sol)
- compare: not started yet

## what should we do?

Develop three independently designed solutions: (A) a behaviour-based
controller, (B) an evolved feedback controller, and (C) a closed-loop spiking
neural network (SNN) controller. All three must operate in the provided
Webots T-maze worlds with the same starting pose, available ground and
proximity sensors, wheel-speed limits, trial durations and evaluation
conditions using the e-puck robot (Fig. 2).

Behaviour-Based Robotics (BBR) uses a subsumption architecture to
coordinate sensor-driven behaviours; behaviour activation may persist, but
the detected marker or required turn must not be stored in a separate memory
variable. Evolutionary Robotics (ER) uses population-based evolutionary
search to optimise a robot behaviour against a T-maze navigation fitness
function. Neurorobotics (NR) uses an explicitly simulated neural dynamical
system with sensory encoding, membrane/spiking dynamics, neural memory
and spike-to-wheel decoding in a closed perception-action loop. The required
SNN must not be trained by the required evolutionary algorithm: the
coursework isolates these approaches for comparison.

## environment

- PC in GRID
- Webot 2023b

Python environment:

- default Python libraries (e.g. math, os, sys, etc.)
- numpy, scikit-learn
- all the libraries provided by Webots.
  Other libraries such as TensorFlow or hugginface are not allowed. 

