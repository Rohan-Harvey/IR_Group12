import math
import unittest

import numpy as np

from common import CFG, RES
from parking_system.particle_filter import (LikelihoodMap, ParticleFilter, odometry_delta, systematic_resample,
                                            weighted_pose)


def room():
    data = np.zeros((200, 200), dtype=np.int16)
    data[:3, :] = data[-3:, :] = data[:, :3] = data[:, -3:] = 100
    data[60:90, 120:125] = 100
    return data


def scan(data, pose, angles):
    ranges = []
    for a in angles:
        for r in np.arange(0.1, 12.0, 0.02):
            x, y = pose[0] + r*math.cos(pose[2] + a), pose[1] + r*math.sin(pose[2] + a)
            if data[int(y/RES), int(x/RES)] >= 65:
                ranges.append(r)
                break
        else:
            ranges.append(math.inf)
    return np.array(ranges)


class ParticleFilterTests(unittest.TestCase):
    def setUp(self):
        self.config = {**CFG["pf"], "random_seed": 3}
        self.data = room()
        self.pf = ParticleFilter(LikelihoodMap(self.data, RES, (0.0, 0.0, 0.0), self.config), self.config)

    def test_resampling_keeps_count_and_favours_heavy_particles(self):
        picked = systematic_resample(np.array([0.7, 0.1, 0.1, 0.1]), np.random.default_rng(0))
        self.assertEqual(len(picked), 4)
        self.assertGreaterEqual(int(np.sum(picked == 0)), 2)

    def test_mean_heading_handles_the_wrap_at_pi(self):
        particles = np.array([[0.0, 0.0, math.pi - 0.05], [0.0, 0.0, -math.pi + 0.05]])
        mean, _ = weighted_pose(particles, np.array([0.5, 0.5]))
        self.assertAlmostEqual(abs(mean[2]), math.pi, places=6)

    def test_odometry_delta_is_expressed_in_the_previous_robot_frame(self):
        delta = odometry_delta((1.0, 1.0, math.pi/2), (1.0, 3.0, math.pi/2))
        self.assertTrue(np.allclose(delta, (2.0, 0.0, 0.0)))

    def test_particles_start_only_in_free_space(self):
        self.pf.initialize((4.0, 5.0, 0.3))
        self.assertTrue(self.pf.map.pose_allowed_at(self.pf.particles[:, :2]).all())

    def test_prediction_moves_particles_by_the_odometry_and_spreads_them(self):
        self.pf.initialize((4.0, 5.0, 0.0))
        before = self.pf.particles.copy()
        self.pf.predict(np.array([1.0, 0.0, 0.0]))
        moved = self.pf.particles[:, 0] - before[:, 0]
        self.assertAlmostEqual(float(np.mean(moved)), 1.0, delta=0.05)
        self.assertGreater(float(np.std(moved)), 0.0)

    def test_filter_converges_to_the_true_pose_from_an_offset_start(self):
        truth = (4.0, 5.0, 0.3)
        angles = np.linspace(-math.pi, math.pi, 180, endpoint=False)
        ranges = scan(self.data, truth, angles)
        self.pf.initialize((4.25, 4.8, 0.36))
        for _ in range(8):
            self.pf.predict(np.zeros(3))
            mean, covariance = self.pf.correct(angles, ranges, 0.1, 12.0, (0.0, 0.0, 0.0))
        self.assertLess(math.hypot(mean[0] - truth[0], mean[1] - truth[1]), 0.1)
        self.assertLess(abs(mean[2] - truth[2]), math.radians(3))
        self.assertLess(math.sqrt(covariance[0, 0]), CFG["localisation"]["max_position_std_m"])


if __name__ == "__main__":
    unittest.main()
