import math
import unittest

import numpy as np

from common import CFG, VEHICLE
from parking_system.control import AisleFollower, PathTracker, moving_clusters, path_blocked


class GuardTests(unittest.TestCase):
    def setUp(self):
        self.ahead = np.array([[VEHICLE.front + 1.0, 0.0]])
        self.behind = np.array([[-VEHICLE.rear - 1.0, 0.0]])

    def test_obstacle_within_reach_blocks_forward_motion(self):
        self.assertAlmostEqual(path_blocked(self.ahead, 0.5, 0.0, VEHICLE, 2.0, 0.1), 1.0, delta=0.1)

    def test_obstacle_beyond_reach_does_not_block(self):
        self.assertEqual(path_blocked(self.ahead, 0.5, 0.0, VEHICLE, 0.5, 0.1), math.inf)

    def test_reversing_checks_behind_not_ahead(self):
        self.assertEqual(path_blocked(self.ahead, -0.5, 0.0, VEHICLE, 2.0, 0.1), math.inf)
        self.assertAlmostEqual(path_blocked(self.behind, -0.5, 0.0, VEHICLE, 2.0, 0.1), 1.0, delta=0.1)

    def test_turning_away_clears_an_obstacle_beside_the_straight_path(self):
        point = np.array([[VEHICLE.front + 1.5, -1.0]])
        self.assertLess(path_blocked(point, 0.5, 0.0, VEHICLE, 3.0, 0.1), math.inf)
        self.assertEqual(path_blocked(point, 0.5, 1/VEHICLE.min_radius, VEHICLE, 3.0, 0.1), math.inf)


class PeopleTests(unittest.TestCase):
    def test_a_tight_group_of_returns_is_kept_and_a_lone_return_is_dropped(self):
        points = np.array([[3.0, 0.0], [3.1, 0.1], [3.0, 0.2], [8.0, 4.0]])
        kept = moving_clusters(points, CFG["people"]["min_points"])
        self.assertEqual(len(kept), 3)
        self.assertNotIn([8.0, 4.0], kept.tolist())


class TrackingTests(unittest.TestCase):
    def setUp(self):
        reverse = [(-x, 0.0, 0.0) for x in np.arange(0.0, 3.01, 0.1)]
        self.tracker = PathTracker([(-1, reverse)], VEHICLE, CFG["track"])

    def test_reverse_leg_commands_negative_speed(self):
        v, _, status = self.tracker.update((0.0, 0.0, 0.0), 0.0)
        self.assertEqual(status, "track")
        self.assertLess(v, 0.0)

    def test_leg_finishes_only_once_the_car_has_stopped(self):
        _, _, status = self.tracker.update((-3.0, 0.0, 0.0), -0.3)
        self.assertEqual(status, "stop")
        _, _, status = self.tracker.update((-3.0, 0.0, 0.0), 0.0)
        self.assertEqual(status, "done")

    def test_large_tracking_error_is_reported(self):
        _, _, status = self.tracker.update((-1.0, 2.0, 0.0), 0.0)
        self.assertEqual(status, "deviated")


class AisleTests(unittest.TestCase):
    def test_follower_steers_back_towards_the_aisle_centre(self):
        xs = np.arange(-1.0, 12.0, 0.1)
        walls = np.vstack([np.column_stack((xs, np.full_like(xs, 2.5))), np.column_stack((xs, np.full_like(xs, -4.5)))])
        follower = AisleFollower(VEHICLE, CFG["explore"])
        v, curvature = follower.update(walls, 0.0)
        self.assertGreater(v, 0.0)
        self.assertLess(curvature, 0.0)


if __name__ == "__main__":
    unittest.main()
