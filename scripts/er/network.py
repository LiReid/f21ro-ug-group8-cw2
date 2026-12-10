from __future__ import annotations

import math

from .sensors import SENSOR_COUNT

# memory-augmented MLP controller for the T-maze
# 11 sensors + 1 bistable memory unit -> 8 tanh hidden -> (drive, turn)

HIDDEN_UNITS = 8
OUTPUT_UNITS = 2  # drive, turn
MAX_SPEED = 6.28  # rad/s

INPUT_UNITS = SENSOR_COUNT + 1  # 11 sensors + memory

# genome layout: memory (a, b, c), W_in, b_h, W_out, b_out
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
    # memory prior: self-exciting latch, slightly inhibited on white floor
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
        return [self.m] + list(self.hidden)

    def step(self, values):
        # average ground sensors so a single noisy reading does not latch memory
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

# reviewed by Renjie Li in 26/12/10 18:35
