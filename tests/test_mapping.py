import math
import unittest

import numpy as np

from common import RES
from parking_system.grid import LogOddsGrid, ObstacleMap


class LogOddsGridTests(unittest.TestCase):
    def setUp(self):
        self.grid = LogOddsGrid((0.0, 0.0), size=10.0, resolution=0.1)

    def test_beam_marks_cells_free_before_the_hit_and_occupied_at_it(self):
        for _ in range(3):
            self.grid.update((0.0, 0.0, 0.0), np.array([0.0]), np.array([2.0]), 6.0)
        before, hit, beyond = self.grid.lookup(np.array([[0.5, 0.0], [2.02, 0.0], [3.0, 0.0]]))
        self.assertLess(before, 0)
        self.assertGreater(hit, 0)
        self.assertEqual(beyond, 0)

    def test_hit_wins_over_a_miss_in_the_same_scan(self):
        self.grid.update((0.0, 0.0, 0.0), np.array([0.0, 0.0]), np.array([2.0, 4.0]), 6.0)
        self.assertGreater(self.grid.lookup(np.array([[2.02, 0.0]]))[0], 0)

    def test_empty_beam_clears_but_invalid_beam_does_not(self):
        self.grid.update((0.0, 0.0, 0.0), np.array([0.0, math.pi/2]), np.array([math.inf, math.nan]), 3.0)
        clear, untouched = self.grid.lookup(np.array([[1.5, 0.0], [0.0, 1.5]]))
        self.assertLess(clear, 0)
        self.assertEqual(untouched, 0)

    def test_evidence_is_bounded(self):
        for _ in range(50):
            self.grid.update((0.0, 0.0, 0.0), np.array([0.0]), np.array([2.0]), 6.0)
        self.assertLessEqual(self.grid.lookup(np.array([[2.02, 0.0]]))[0], LogOddsGrid.L_MAX)


class ObstacleMapTests(unittest.TestCase):
    def setUp(self):
        data = np.zeros((100, 100), dtype=np.int16)
        data[40:60, 70:72] = 100
        data[:, :5] = -1
        self.map = ObstacleMap(data, 100, 100, RES, (0.0, 0.0, 0.0))

    def test_ray_stops_at_the_first_occupied_cell(self):
        self.assertAlmostEqual(self.map.ray((1.0, 2.5), 0.0, 4.0), 2.5, delta=RES)
        self.assertIsNone(self.map.ray((1.0, 1.0), 0.0, 4.0))

    def test_unknown_space_is_neither_free_nor_occupied(self):
        occupied, free = self.map.classify([(0.1, 2.5)])
        self.assertFalse(occupied[0] or free[0])

    def test_low_lidar_grid_adds_obstacles_slam_cannot_see(self):
        low = LogOddsGrid((2.5, 2.5), size=6.0, resolution=0.1)
        for _ in range(3):
            low.update((1.0, 1.0, 0.0), np.array([0.0]), np.array([1.0]), 6.0)
        combined = ObstacleMap(self.map.data, 100, 100, RES, (0.0, 0.0, 0.0), low)
        self.assertFalse(self.map.classify([(2.02, 1.0)])[0][0])
        self.assertTrue(combined.classify([(2.02, 1.0)])[0][0])

    def test_returns_in_free_space_away_from_mapped_obstacles_are_unexpected(self):
        unexpected = self.map.unexpected(np.array([[2.0, 1.0], [3.45, 2.5], [0.1, 2.5]]), 0.35)
        self.assertEqual(unexpected.tolist(), [True, False, False])


if __name__ == "__main__":
    unittest.main()
