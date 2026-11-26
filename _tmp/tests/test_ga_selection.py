"""Check tournament selection without filling in the lab's rate exercises."""

import random
import types
import unittest
from pathlib import Path
from unittest.mock import patch


def load_ga():
    path = Path(__file__).resolve().parents[1] / "controllers/supervisorGA - ER/ga.py"
    # The rate placeholders are student exercises unrelated to selection.
    source = path.read_text().replace("cp = ?", "cp = 0").replace("mp = ?", "mp = 0")
    module = types.ModuleType("ga_selection_test")
    exec(compile(source, str(path), "exec"), module.__dict__)
    return module


class TournamentSelectionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.ga = load_ga()

    def test_middle_individual_can_be_selected(self):
        population = [([0], 1.0), ([1], 10.0), ([2], 2.0)]
        # Always draw the second available choice: it must be the middle member.
        with patch.object(random, "choice", side_effect=lambda choices: choices[1]):
            parent = self.ga.selectParent(population)
        self.assertIs(parent, population[1])

    def test_tournament_draws_five_candidates(self):
        population = [([0], 1.0), ([1], 2.0)]
        with patch.object(random, "choice", side_effect=lambda choices: choices[0]) as draw:
            self.ga.selectParent(population)
        self.assertEqual(draw.call_count, 5)

    def test_returns_highest_fitness_among_sampled_candidates(self):
        population = [([0], 1.0), ([1], 9.0), ([2], 4.0), ([3], 100.0)]
        indices = iter([0, 2, 1, 0, 2])
        with patch.object(random, "choice", side_effect=lambda choices: choices[next(indices)]):
            parent = self.ga.selectParent(population)
        self.assertIs(parent, population[1])


class FitnessAndMutationTests(unittest.TestCase):
    def setUp(self):
        self.ga = load_ga()

    def test_average_includes_every_individual(self):
        population = [([0], 2.0), ([1], 4.0), ([2], 6.0)]
        self.assertEqual(self.ga.getAverageGenotype(population), 4.0)

    def test_average_of_single_individual(self):
        self.assertEqual(self.ga.getAverageGenotype([([0], 6.0)]), 6.0)

    def test_mutation_percentages_include_the_boundary(self):
        path = Path(__file__).resolve().parents[1] / "controllers/supervisorGA - ER/ga.py"
        source = path.read_text().replace("cp = ?", "cp = 0")
        for percentage in (0, 1, 50, 100):
            with self.subTest(percentage=percentage):
                module = types.ModuleType("ga_mutation_test")
                exec(compile(source.replace("mp = ?", f"mp = {percentage}"), str(path), "exec"), module.__dict__)
                # Exercise each equally likely integer draw once.
                with patch.object(random, "randint", side_effect=range(1, 101)), patch.object(
                    module.numpy.random, "uniform", return_value=[0.5]
                ):
                    mutated = module.mutation([0.0] * 100)
                self.assertEqual(mutated.count(0.5), percentage)
                self.assertEqual(mutated.count(0.0), 100 - percentage)


if __name__ == "__main__":
    unittest.main()
