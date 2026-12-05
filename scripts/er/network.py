"""Memory-augmented feedback controller evolved for the T-maze.

Architecture
------------
The controller is a small feed-forward network with one explicit memory unit:

* 11 sensory inputs: three ground sensors (blackness) and eight proximity
  sensors (closeness);
* one memory unit ``m`` updated by ``m <- tanh(a*m + b*cue + c)``, where
  ``cue`` is the mean of the three ground-sensor blackness values.  This is a
  leaky bistable latch: a black mark pushes ``m`` towards 1 and the
  self-connection keeps it there after the mark is out of view.  Without a
  mark ``m`` stays near -1.  Averaging (rather than taking the maximum) means
  a single dark/glitched sensor frame cannot set the memory.
* eight tanh hidden units that see the 11 sensors plus ``m``;
* two tanh outputs decoded as **drive** and **turn**:
  ``left = drive - turn`` and ``right = drive + turn`` (scaled to 6.28 rad/s).

Why this architecture?
----------------------
The task is memory dependent: the marker is seen in the first corridor but the
turn happens at the junction, several seconds later.  A purely feed-forward
network cannot solve it, while a fully recurrent network can hide the cue in a
high-dimensional chaotic attractor that is hard to evolve and brittle to noise
(we observed exactly that in an earlier training run).  Isolating the memory
in one bistable unit and keeping the policy feed-forward gives the GA a much
better-conditioned search space and a controller whose state is easy to
inspect: the memory unit's value is the only state carried between sensor
frames.

The memory parameters (``a``, ``b``, ``c``) are part of the genome, so the
latch's persistence and sensitivity are evolved rather than hand-tuned.  The
drive/turn output decomposition follows differential-drive kinematics and
decouples speed from steering, which makes the search easier than evolving two
wheel speeds independently.

The flat weight-vector layout follows the F21RO Lab 4 ``mlp.py`` convention
(row-major matrices, bias vectors at the end), extended with the memory gene.
"""

from __future__ import annotations

import math

from .sensors import SENSOR_COUNT

HIDDEN_UNITS = 8
OUTPUT_UNITS = 2  # drive, turn
MAX_SPEED = 6.28  # rad/s, e-puck wheel limit in the supplied world

# 11 sensors + the memory unit.
INPUT_UNITS = SENSOR_COUNT + 1

# Genome layout:
#   memory: a, b, c                     (3 genes)
#   W_in  : HIDDEN_UNITS x INPUT_UNITS  (row-major)
#   b_h   : HIDDEN_UNITS
#   W_out : OUTPUT_UNITS x HIDDEN_UNITS (row-major)
#   b_out : OUTPUT_UNITS
MEMORY_GENES = 3
GENOME_SIZE = (
    MEMORY_GENES
    + HIDDEN_UNITS * INPUT_UNITS
    + HIDDEN_UNITS
    + OUTPUT_UNITS * HIDDEN_UNITS
    + OUTPUT_UNITS
)

GENE_MIN = -3.0
GENE_MAX = 3.0


def random_genome(rng):
    """Create a random genome with a locomotion- and memory-biased prior.

    * The memory latch starts self-exciting and slightly inhibited
      (``a ~ N(2.0, 0.10)``, ``b ~ N(1.5, 0.20)``, ``c ~ N(-0.5, 0.10)``): a
      cue drives it high, white floor keeps it low.
    * The drive bias is 0.5 so newborn controllers move forwards instead of
      sitting still; steering still has to be evolved.
    """
    genome = [
        rng.gauss(2.0, 0.10),
        rng.gauss(1.5, 0.20),
        rng.gauss(-0.5, 0.10),
    ]
    for _ in range(HIDDEN_UNITS * INPUT_UNITS):
        genome.append(rng.uniform(-0.6, 0.6))
    for _ in range(HIDDEN_UNITS):
        genome.append(rng.uniform(-0.1, 0.1))
    for _ in range(OUTPUT_UNITS * HIDDEN_UNITS):
        genome.append(rng.uniform(-0.6, 0.6))
    genome.extend([0.5, 0.0])  # drive bias, turn bias
    return clip_genome(genome)


def clip_genome(genome):
    return [GENE_MIN if g < GENE_MIN else GENE_MAX if g > GENE_MAX else g for g in genome]


def decode(genome):
    if len(genome) != GENOME_SIZE:
        raise ValueError(f"expected {GENOME_SIZE} genes, got {len(genome)}")
    pos = 0
    memory = genome[pos:pos + MEMORY_GENES]
    pos += MEMORY_GENES
    w_in = genome[pos:pos + HIDDEN_UNITS * INPUT_UNITS]
    pos += HIDDEN_UNITS * INPUT_UNITS
    b_h = genome[pos:pos + HIDDEN_UNITS]
    pos += HIDDEN_UNITS
    w_out = genome[pos:pos + OUTPUT_UNITS * HIDDEN_UNITS]
    pos += OUTPUT_UNITS * HIDDEN_UNITS
    b_out = genome[pos:pos + OUTPUT_UNITS]
    return memory, w_in, b_h, w_out, b_out


class MemoryController:
    """Bistable cue memory + feed-forward drive/turn policy."""

    def __init__(self, genome):
        memory, w_in, b_h, w_out, b_out = decode(genome)
        self.memory_a, self.memory_b, self.memory_c = memory
        self.w_in = w_in
        self.b_h = b_h
        self.w_out = w_out
        self.b_out = b_out
        self.m = 0.0
        self.hidden = [0.0] * HIDDEN_UNITS
        self.cue = 0.0

    def reset(self):
        self.m = 0.0
        self.hidden = [0.0] * HIDDEN_UNITS
        self.cue = 0.0

    @property
    def state(self):
        """Memory value followed by the hidden activations (for traces)."""
        return [self.m] + list(self.hidden)

    def step(self, values):
        """Advance one 32 ms control step and return (left, right) rad/s."""
        # Average the three ground sensors instead of taking the maximum: a
        # single saturated/dark sensor frame must not set the bistable memory.
        self.cue = (values[0] + values[1] + values[2]) / 3.0
        self.m = math.tanh(
            self.memory_a * self.m + self.memory_b * self.cue + self.memory_c
        )

        x = list(values)
        x.append(self.m)
        n = HIDDEN_UNITS
        ni = INPUT_UNITS
        hidden = [0.0] * n
        for j in range(n):
            total = self.b_h[j]
            row = j * ni
            for i in range(ni):
                total += self.w_in[row + i] * x[i]
            hidden[j] = math.tanh(total)
        self.hidden = hidden

        drive = 0.0
        turn = 0.0
        for o in range(OUTPUT_UNITS):
            row = o * n
            total = self.b_out[o]
            for j in range(n):
                total += self.w_out[row + j] * hidden[j]
            if o == 0:
                drive = math.tanh(total)
            else:
                turn = math.tanh(total)
        left = (drive - turn) * MAX_SPEED
        right = (drive + turn) * MAX_SPEED
        return left, right


def genome_to_dict(genome):
    return {
        "architecture": "memory_mlp",
        "hidden_units": HIDDEN_UNITS,
        "memory_genes": MEMORY_GENES,
        "genes": list(genome),
    }


def genome_from_dict(data):
    genes = [float(g) for g in data["genes"]]
    if len(genes) != GENOME_SIZE:
        raise ValueError(
            f"model has {len(genes)} genes but this controller expects {GENOME_SIZE}"
        )
    return genes
