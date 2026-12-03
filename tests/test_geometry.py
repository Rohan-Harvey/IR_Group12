import math
import unittest

import numpy as np

from common import VEHICLE
from parking_system.geometry import compose, inverse, to_local, to_world, wrap


class GeometryTests(unittest.TestCase):
    def test_compose_then_inverse_returns_the_start(self):
        a, b = (1.0, -2.0, 0.7), (0.5, 0.3, -1.2)
        self.assertTrue(np.allclose(compose(compose(a, b), inverse(b)), a))

    def test_local_and_world_frames_round_trip(self):
        frame, points = (3.0, -1.0, 2.2), np.array([[1.0, 2.0], [-4.0, 0.5]])
        self.assertTrue(np.allclose(to_world(frame, to_local(frame, points)), points))

    def test_wrap_keeps_angles_between_minus_pi_and_pi(self):
        self.assertAlmostEqual(wrap(3*math.pi/2), -math.pi/2)
        self.assertAlmostEqual(wrap(-3*math.pi/2), math.pi/2)

    def test_minimum_turning_radius_follows_the_ackermann_steering_limit(self):
        self.assertAlmostEqual(VEHICLE.min_radius, VEHICLE.wheelbase/math.tan(VEHICLE.max_steer))

    def test_footprint_is_measured_from_the_rear_axle(self):
        inside = VEHICLE.contains((0.0, 0.0, 0.0), [(VEHICLE.front - 0.01, 0.0), (-VEHICLE.rear + 0.01, 0.0)])
        outside = VEHICLE.contains((0.0, 0.0, 0.0), [(VEHICLE.front + 0.05, 0.0), (0.0, VEHICLE.half_width + 0.05)])
        self.assertTrue(inside.all())
        self.assertFalse(outside.any())


if __name__ == "__main__":
    unittest.main()
