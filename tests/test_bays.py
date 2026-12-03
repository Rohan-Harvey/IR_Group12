import unittest
from dataclasses import replace

from common import CFG, RES, VEHICLE, car_park, decide
from parking_system import bays


class BayDecisionTests(unittest.TestCase):
    def test_clear_bay_is_accepted_by_both_checks(self):
        self.assertEqual(decide(*car_park(3.4)), ("accept", "accept"))

    def test_bollard_fools_the_final_pose_check_but_not_the_path_check(self):
        decision, final_only = decide(*car_park(3.4, bollard=True))
        self.assertEqual(final_only, "accept")
        self.assertEqual(decision, "reject_entry_sweep")

    def test_narrow_gap_is_rejected(self):
        self.assertEqual(decide(*car_park(2.1)), ("reject_final_pose", "reject"))

    def test_gap_without_side_margins_is_rejected(self):
        self.assertEqual(decide(*car_park(2.3))[0], "reject_final_pose")

    def test_block_inside_the_bay_is_rejected(self):
        self.assertEqual(decide(*car_park(3.4, block=True))[0], "reject_final_pose")

    def test_shallow_bay_fails_the_depth_rule_but_a_normal_bay_passes(self):
        needed = VEHICLE.length + CFG["bay"]["rear_clearance_m"]
        self.assertLess(2.77, needed)
        self.assertGreater(3.80, needed)

    def test_localisation_margin_does_not_push_either_check_into_the_kerb(self):
        grid, bay = car_park(3.4)
        bays.assess(grid, bay, (13.0, -3.5, 0.0), VEHICLE, CFG["bay"], margin=0.25)
        self.assertEqual((bay.decision, bay.detail["final_occupied_cells"]), ("accept", 0))

    def test_parked_goal_leaves_the_rear_clearance(self):
        _, bay = car_park(3.4)
        rear = bay.goal[1] + VEHICLE.rear
        self.assertAlmostEqual(3.8 - rear, CFG["bay"]["rear_clearance_m"], places=6)


class BayDetectionTests(unittest.TestCase):
    def test_gap_between_two_cars_is_found_at_its_centre_and_width(self):
        for gap in (2.6, 3.4):
            grid, _ = car_park(gap)
            found = bays.detect(grid, (18.0, -3.5, 0.0), 0.0, VEHICLE, CFG["bay"])
            self.assertEqual(len(found), 1)
            self.assertAlmostEqual(found[0].mouth[0], 20.0, delta=0.15)
            self.assertAlmostEqual(found[0].width, gap, delta=2*RES + 0.01)

    def test_a_bay_is_committed_after_three_accepts_in_four_checks(self):
        bay = bays.Bay((0.0, 0.0, 0.0), 1, None)
        results = []
        for decision in ("accept", "accept", "reject_swept_path", "accept", "reject_swept_path", "accept"):
            bay.decision = decision
            results.append(bays.settled(bay))
        self.assertEqual(results, [False, False, False, True, False, False])

    def test_one_stray_estimate_does_not_move_a_tracked_bay(self):
        grid, _ = car_park(3.4)
        found = bays.detect(grid, (18.0, -3.5, 0.0), 0.0, VEHICLE, CFG["bay"])[0]
        tracked = replace(found, seen=[found.mouth[:2]])
        for _ in range(3):
            bays.merge(tracked, replace(found))
        stray = replace(found, mouth=(found.mouth[0] + 0.4, *found.mouth[1:]),
                        goal=(found.goal[0] + 0.4, *found.goal[1:]))
        bays.merge(tracked, stray)
        self.assertAlmostEqual(tracked.mouth[0], found.mouth[0], places=6)
        self.assertAlmostEqual(tracked.goal[0], found.goal[0], places=6)

    def test_open_end_without_a_second_car_is_not_a_bay(self):
        grid, _ = car_park(3.4, left_car=False)
        found = bays.detect(grid, (18.0, -3.5, 0.0), 0.0, VEHICLE, CFG["bay"])
        self.assertEqual([b for b in found if abs(b.mouth[0] - 20.0) < 1.0], [])


class ReversePlanTests(unittest.TestCase):
    def test_plan_ends_reversing_into_the_bay_at_the_goal_heading(self):
        grid, bay = car_park(3.4)
        plan = bays.assess(grid, bay, (13.0, -3.5, 0.0), VEHICLE, CFG["bay"])
        direction, poses = plan.legs[-1]
        self.assertEqual(direction, -1)
        self.assertAlmostEqual(poses[-1][0], bay.goal[0], delta=0.05)
        self.assertAlmostEqual(poses[-1][1], bay.goal[1], delta=0.05)

    def test_plan_never_turns_tighter_than_the_car_can(self):
        grid, bay = car_park(3.4)
        plan = bays.assess(grid, bay, (13.0, -3.5, 0.0), VEHICLE, CFG["bay"])
        self.assertGreaterEqual(plan.radius, VEHICLE.min_radius)


if __name__ == "__main__":
    unittest.main()
