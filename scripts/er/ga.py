from __future__ import annotations

import random
from dataclasses import dataclass, field
from typing import Callable, Optional

from .network import GENE_MAX, GENE_MIN, random_genome

# genetic algorithm operators for the ER controller

# config
TOURNAMENT_SIZE = 5
CROSSOVER_RATE = 0.85
MUTATION_RATE = 0.10
MUTATION_SIGMA = 0.12
BIG_MUTATION_RATE = 0.01
BIG_MUTATION_SIGMA = 0.50


@dataclass
class Individual:
    genome: list
    fitness: float = float("-inf")
    metrics: list = field(default_factory=list)
    generation: int = 0

    def copy(self):
        return Individual(list(self.genome), self.fitness, list(self.metrics), self.generation)


def rank(population):
    return sorted(population, key=lambda individual: individual.fitness, reverse=True)


def tournament(population, rng, size=TOURNAMENT_SIZE):
    best = None
    for _ in range(size):
        candidate = population[rng.randrange(len(population))]
        if best is None or candidate.fitness > best.fitness:
            best = candidate
    return best


def crossover(parent_a, parent_b, rng):
    if len(parent_a) < 2 or rng.random() >= CROSSOVER_RATE:
        return list(parent_a)
    point = rng.randrange(1, len(parent_a))
    return list(parent_a[:point]) + list(parent_b[point:])


def mutate(genome, rng, rate=MUTATION_RATE, sigma=MUTATION_SIGMA):
    mutated = []
    for gene in genome:
        if rng.random() < rate:
            step = rng.gauss(0.0, sigma)
            if rng.random() < BIG_MUTATION_RATE:
                step += rng.gauss(0.0, BIG_MUTATION_SIGMA)
            gene = gene + step
            if gene < GENE_MIN:
                gene = GENE_MIN
            elif gene > GENE_MAX:
                gene = GENE_MAX
        mutated.append(gene)
    return mutated


def initial_population(size, rng, seeds=()):
    population = []
    for genome in seeds:
        population.append(Individual(list(genome)))
    while len(population) < size:
        population.append(Individual(random_genome(rng)))
    return population[:size]


def next_population(ranked, size, elite, rng, mutation_rate=MUTATION_RATE,
                    mutation_sigma=MUTATION_SIGMA):
    ranked = rank(ranked)
    elite = max(1, min(elite, size))
    new_population = [individual.genome[:] for individual in ranked[:elite]]
    while len(new_population) < size:
        parent_a = tournament(ranked, rng)
        parent_b = tournament(ranked, rng)
        child = crossover(parent_a.genome, parent_b.genome, rng)
        child = mutate(child, rng, mutation_rate, mutation_sigma)
        new_population.append(child)
    return new_population


# standalone GA loop for offline tests (supervisor runs its own loop)
def run(evaluate, population_size=24, generations=40, elite=2, seed=0,
        seeds=(), log: Optional[Callable] = None):
    rng = random.Random(seed)
    population = initial_population(population_size, rng, seeds)
    history = []
    for generation in range(generations):
        for individual in population:
            individual.generation = generation
            individual.fitness = float(evaluate(individual.genome))
        population = rank(population)
        best = population[0]
        history.append({
            "generation": generation,
            "best": best.fitness,
            "mean": sum(i.fitness for i in population) / len(population),
        })
        if log is not None:
            log(generation, best.fitness, history[-1]["mean"])
        if generation == generations - 1:
            break
        population = [Individual(g) for g in next_population(
            population, population_size, elite, rng)]
    return population, history

# reviewed by Renjie Li in 26/12/10 18:33
