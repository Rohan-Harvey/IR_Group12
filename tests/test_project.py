import math
import sys
import unittest
import xml.etree.ElementTree as ET

import numpy as np

from common import CFG, ROOT, VEHICLE
from parking_system.geometry import to_local

sys.path.insert(0, str(ROOT/"evaluation"))
import analyse
import sweep

REFERENCE = analyse.REF
RULES = REFERENCE["rules"]
POINTS = analyse.OBSTACLE_POINTS


def in_band(case, x0, x1, depth0, depth1):
    x, depth = POINTS[:, 0] - case["x"], np.abs(POINTS[:, 1]) - abs(case["mouth_y"])
    same_row = np.sign(POINTS[:, 1]) == np.sign(case["mouth_y"])
    return POINTS[same_row & (x >= x0) & (x <= x1) & (depth >= depth0) & (depth <= depth1)]


def parked_position_clear(case):
    half = RULES["car_width_m"]/2 + RULES["side_margin_m"]
    kerb = RULES["kerb_face_y_m"] - abs(case["mouth_y"])
    front = kerb - RULES["rear_clearance_m"] - RULES["car_length_m"]
    return len(in_band(case, -half, half, front, kerb - 0.01)) == 0


class GroundTruthSeparationTests(unittest.TestCase):
    def test_robot_bridge_does_not_carry_ground_truth(self):
        self.assertNotIn("ground_truth", (ROOT/"config/bridge.yaml").read_text())

    def test_no_robot_code_reads_ground_truth(self):
        for path in (ROOT/"parking_system").glob("*.py"):
            text = path.read_text()
            self.assertNotIn("ground_truth", text, path.name)
            self.assertNotIn("/evaluation", text, path.name)

    def test_robot_publishes_ground_truth_on_a_gazebo_only_topic(self):
        self.assertIn("<odom_topic>/evaluation/ground_truth</odom_topic>",
                      (ROOT/"models/limo/model.sdf").read_text())


class ReferenceTests(unittest.TestCase):
    def test_twelve_cases_and_the_last_bay_of_each_row_is_valid(self):
        self.assertEqual(len(REFERENCE["cases"]), 12)
        self.assertEqual([c["name"] for c in REFERENCE["cases"] if c["valid"]], ["S6", "N6"])

    def test_tolerances_match_the_robot_configuration(self):
        mission, bay = CFG["mission"], CFG["bay"]
        self.assertEqual(RULES["final_position_tolerance_m"], mission["final_position_tolerance_m"])
        self.assertEqual(RULES["final_heading_tolerance_deg"], mission["final_heading_tolerance_deg"])
        self.assertEqual(RULES["side_margin_m"], bay["side_margin_m"])
        self.assertEqual(RULES["rear_clearance_m"], bay["rear_clearance_m"])
        self.assertAlmostEqual(RULES["car_length_m"], VEHICLE.length, places=2)
        self.assertAlmostEqual(RULES["car_width_m"], 2*VEHICLE.half_width, places=2)

    def test_launch_starts_at_the_entrance_by_default(self):
        launch = (ROOT/"parking.launch.py").read_text()
        entrance = REFERENCE["starts"][0]
        for key in ("x", "y", "yaw"):
            self.assertIn(f'DeclareLaunchArgument("{key}", default_value="{entrance[key]}")', launch)

    def test_every_start_pose_is_clear_of_obstacles(self):
        origin_to_axle = 0.9326
        for start in REFERENCE["starts"]:
            local = to_local((start["x"], start["y"], start["yaw"]), POINTS) + (origin_to_axle, 0.0)
            near = ((local[:, 0] > -VEHICLE.rear - 0.5) & (local[:, 0] < VEHICLE.front + 0.5)
                    & (np.abs(local[:, 1]) < VEHICLE.half_width + 0.5))
            self.assertFalse(near.any(), start["name"])


class WorldMatchesLabelsTests(unittest.TestCase):
    def cases(self, *kinds):
        return [c for c in REFERENCE["cases"] if c["checks"] in kinds]

    def test_gap_widths_match_the_labels(self):
        for case in REFERENCE["cases"]:
            if case.get("angled"):
                continue
            row = in_band(case, -4.0, 4.0, 0.2, 1.0)[:, 0] - case["x"]
            gap = row[row > 0].min() - row[row < 0].max()
            self.assertAlmostEqual(gap, case["width_m"], delta=0.06, msg=case["name"])

    def test_parked_position_is_blocked_only_where_the_label_says(self):
        for case in REFERENCE["cases"]:
            blocked = case["checks"] in ("final_pose", "depth")
            self.assertEqual(parked_position_clear(case), not blocked, case["name"])

    def test_shallow_bay_is_shallower_than_the_car_needs(self):
        needed = RULES["car_length_m"] + RULES["rear_clearance_m"]
        for case in self.cases("depth"):
            depth = in_band(case, -0.5, 0.5, 0.0, 5.0)
            self.assertLess(np.abs(depth[:, 1]).min() - abs(case["mouth_y"]), needed, case["name"])
        for case in self.cases(None):
            depth = in_band(case, -0.5, 0.5, 0.0, 5.0)
            self.assertGreater(np.abs(depth[:, 1]).min() - abs(case["mouth_y"]), needed, case["name"])

    def test_the_reverse_entry_is_blocked_only_where_the_label_says(self):
        for case in REFERENCE["cases"]:
            if case["checks"] in ("entry", None):
                result = sweep.label_check(case, POINTS)
                self.assertTrue(result["parked_position_clear"], case["name"])
                self.assertEqual(result["entry_with_margins"], case["valid"], case["name"])

    def test_the_person_walks_inside_their_bay(self):
        world = ET.parse(ROOT/"models/parking_lot.sdf").getroot().find("world")
        people = [frame for name, frame, _ in analyse.scene_models(world) if name.startswith("person")]
        for case in self.cases("person"):
            self.assertTrue(any(abs(x - case["x"]) < case["width_m"]/2 and abs(y) > abs(case["mouth_y"])
                                for x, y, _ in people), case["name"])



class EvaluationTests(unittest.TestCase):
    def test_wilson_interval_never_claims_certainty_from_few_runs(self):
        low, high = analyse.wilson(0, 10)
        self.assertEqual(low, 0.0)
        self.assertGreater(high, 0.25)
        low, high = analyse.wilson(10, 10)
        self.assertLess(low, 0.75)

    def test_each_reference_bay_is_matched_from_its_own_mouth(self):
        for case in analyse.REF["cases"]:
            self.assertEqual(analyse.match_case((case["x"], case["mouth_y"])), case["name"])
        self.assertIsNone(analyse.match_case((-40.0, 0.0)))

    def test_clearance_is_measured_against_the_world_geometry(self):
        n6 = analyse.CASES["N6"]
        rules = analyse.REF["rules"]
        parked = (n6["x"], rules["kerb_face_y_m"] - rules["rear_clearance_m"] - analyse.VEHICLE.rear, -math.pi/2)
        gap, nearest = analyse.clearance(parked)
        kerb_width = 0.18
        self.assertEqual(nearest, "perimeter_walls")
        self.assertAlmostEqual(gap, rules["rear_clearance_m"] + kerb_width, delta=0.03)
        inside_a_car = (n6["x"] + 2.8, 11.6, -math.pi/2)
        self.assertEqual(analyse.clearance(inside_a_car)[0], 0.0)


if __name__ == "__main__":
    unittest.main()
