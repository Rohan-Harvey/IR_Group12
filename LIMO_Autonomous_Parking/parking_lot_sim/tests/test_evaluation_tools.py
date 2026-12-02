"""Tests for map_region.py, compare_methods.py and run_trials.py. No ROS needed.

Each test builds a small fake run folder where the correct answer is known
in advance, runs the script on it, and checks the script reports that answer.

Run from parking_lot_sim:
  python3 -m unittest tests/test_evaluation_tools.py -v
or use the VS Code Testing panel (unittest, folder "tests", pattern "test_*.py").
"""
import csv
import json
import math
import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[1]
SCRIPTS = PROJECT/"scripts"
REPO = PROJECT.parents[1]
ARCHIVED_RUN = REPO/"results"/"verified_two_lap_entrance"

CSV_HEADER = ("sim_s", "phase", "guard", "odom_x", "odom_y", "odom_heading",
              "odom_v", "odom_yaw_rate", "request_v", "request_yaw_rate",
              "final_v", "final_yaw_rate", "steering_left", "steering_right",
              "imu_yaw_rate", "world_rear_x", "world_rear_y", "world_heading",
              "odom_stamp_s", "joint_stamp_s", "imu_stamp_s", "world_stamp_s",
              "navigation_source", "nav_map_x", "nav_map_y", "nav_map_heading")


def run_script(name, *args):
    done = subprocess.run([sys.executable, str(SCRIPTS/name), *map(str, args)],
                          capture_output=True, text=True, cwd=PROJECT)
    return done.returncode, done.stdout+done.stderr


def counts_from(output):
    return {k: int(re.search(rf"{k}\s+(\d+)", output).group(1)) for k in ("free", "occupied", "unknown")}


def write_map(folder, image, name="parking_map", res=0.12, origin=(-5.0, -3.0), comment=False):
    """image[0] is the LOWEST map row, the same way round as the mission's grid."""
    import numpy as np
    h, w = image.shape
    note = "# test comment\n" if comment else ""
    header = "P5\n" + note + f"{w} {h}\n255\n"
    (folder/f"{name}.pgm").write_bytes(header.encode()+np.asarray(image, np.uint8)[::-1].tobytes())
    (folder/f"{name}.yaml").write_text(f"image: {name}.pgm\nresolution: {res}\n"
                                      f"origin: [{origin[0]}, {origin[1]}, 0.0]\n")


class MapRegionTests(unittest.TestCase):
    def setUp(self):
        import numpy as np
        self.tmp = tempfile.TemporaryDirectory()
        self.run = Path(self.tmp.name)
        # 120 x 80 map: unknown border, free inside, two 20 x 10 "cars".
        img = np.full((80, 120), 205, np.uint8)
        img[10:70, 10:110] = 254
        img[30:40, 20:40] = 0
        img[30:40, 70:90] = 0
        self.img = img

    def tearDown(self):
        self.tmp.cleanup()

    def test_whole_map_counts_match_pixels(self):
        write_map(self.run, self.img)
        code, out = run_script("map_region.py", self.run)
        self.assertEqual(code, 0, out)
        self.assertEqual(counts_from(out), {"free": 5600, "occupied": 400, "unknown": 3600})

    def test_occupied_and_unknown_are_not_swapped(self):
        # 1 occupied cell and 3 unknown: a swap would report 3 occupied.
        import numpy as np
        img = np.full((2, 2), 205, np.uint8)
        img[0, 0] = 0
        write_map(self.run, img)
        code, out = run_script("map_region.py", self.run)
        self.assertEqual(code, 0, out)
        self.assertEqual(counts_from(out), {"free": 0, "occupied": 1, "unknown": 3})

    def test_crop_picks_the_right_cells(self):
        # x -2.6..0 -> columns 20..41, y 0.6..1.8 -> rows 30..39 (origin -5, -3; 0.12 m cells).
        # Car covers columns 20..39 = 20 x 10 = 200 occupied; columns 40..41 free = 20.
        write_map(self.run, self.img)
        code, out = run_script("map_region.py", self.run, "--x", -2.6, 0, "--y", 0.6, 1.8)
        self.assertEqual(code, 0, out)
        self.assertEqual(counts_from(out), {"free": 20, "occupied": 200, "unknown": 0})

    def test_y_axis_is_not_flipped(self):
        # Occupied block only in the bottom rows of the map (low y).
        import numpy as np
        img = np.full((40, 40), 254, np.uint8)
        img[0:5, :] = 0
        write_map(self.run, img, origin=(0.0, 0.0))
        _, bottom = run_script("map_region.py", self.run, "--x", 0, 4.8, "--y", 0, 0.6)
        _, top = run_script("map_region.py", self.run, "--x", 0, 4.8, "--y", 4.2, 4.8)
        self.assertEqual(counts_from(bottom)["occupied"], 200)
        self.assertEqual(counts_from(top)["occupied"], 0)

    def test_pgm_comment_line_is_tolerated(self):
        write_map(self.run, self.img, comment=True)
        code, out = run_script("map_region.py", self.run)
        self.assertEqual(code, 0, out)
        self.assertEqual(counts_from(out)["occupied"], 400)

    def test_prefers_first_lap_map_and_map_flag_overrides(self):
        import numpy as np
        write_map(self.run, np.zeros((5, 5), np.uint8), name="first_lap_map")
        write_map(self.run, np.full((5, 5), 254, np.uint8), name="parking_map")
        _, auto = run_script("map_region.py", self.run)
        _, chosen = run_script("map_region.py", self.run, "--map", "parking_map")
        self.assertEqual(counts_from(auto)["occupied"], 25)
        self.assertEqual(counts_from(chosen)["free"], 25)

    def test_region_outside_map_fails_clearly(self):
        write_map(self.run, self.img)
        code, out = run_script("map_region.py", self.run, "--x", 50, 60, "--y", 0, 1)
        self.assertNotEqual(code, 0)
        self.assertIn("outside the map", out)

    def test_missing_map_fails_clearly(self):
        code, out = run_script("map_region.py", self.run)
        self.assertNotEqual(code, 0)
        self.assertIn("No saved map", out)

    def test_png_is_written(self):
        write_map(self.run, self.img)
        out_png = self.run/"figure.png"
        code, out = run_script("map_region.py", self.run, "--out", out_png, "--label", "test")
        self.assertEqual(code, 0, out)
        self.assertGreater(out_png.stat().st_size, 1000)


@unittest.skipUnless((ARCHIVED_RUN/"first_lap_map.pgm").is_file(),
                     "restore results/verified_two_lap_entrance from commit 8f3f0af to run this")
class ArchivedRunRegressionTest(unittest.TestCase):
    def test_mapping_check_numbers(self):
        """The crop posted to the group: 4099 free, 242 occupied, 765 unknown."""
        code, out = run_script("map_region.py", ARCHIVED_RUN, "--x", 10.81, 24.11, "--y", 19.93, 25.43,
                               "--out", Path(tempfile.gettempdir())/"archived_check.png")
        self.assertEqual(code, 0, out)
        self.assertIn("col 225, row 88", out)
        self.assertEqual(counts_from(out), {"free": 4099, "occupied": 242, "unknown": 765})


def fake_run(root, scenario, trial, spawn, path_world, events, result):
    """One run folder shaped like v0.7.4 output. Odom starts at (0, 0) on the spawn, heading 0."""
    folder = root/scenario/f"trial_{trial:02d}"
    run = folder/"20261202T000000_000000Z"
    run.mkdir(parents=True)
    (folder/"trial.json").write_text(json.dumps({"scenario": scenario, "trial": trial, "seed": 1}))
    sx, sy = spawn
    with (run/"run.csv").open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(CSV_HEADER)
        for i, (x, y, yaw) in enumerate(path_world):
            ox, oy = x-sx, y-sy
            source = "slam_toolbox" if i == 0 else "particle_filter"
            phase = "executing_parking" if i > 0 else "survey"
            writer.writerow([i, phase, "ok", ox, oy, yaw, 0, 0, 0, 0, 0, 0, 0, 0, 0, x, y, yaw,
                             i, i, i, i, source, ox, oy, yaw])
    (run/"decisions.jsonl").write_text("".join(json.dumps(e)+"\n" for e in events))
    (run/"result.json").write_text(json.dumps(result))


class CompareMethodsTests(unittest.TestCase):
    """S1 should be accepted; S5 has a final pocket that fits but no room to reverse in."""

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        root = Path(cls.tmp.name)
        s1 = (-7.125, 10.475)          # spawn positions from config/parking_scenarios.json
        s5 = (14.0, -7.5)
        goal_s1 = [-13.85-s1[0], 14.6-s1[1], -math.pi/2]   # S1 bay, odom frame
        goal_s5 = [14.0-s5[0], -14.6-s5[1], math.pi/2]     # S5 bay, odom frame
        outside = [-2.0, -1.0, 0.0]                         # world (12, -8.5): not in the S5 bay
        start1 = (s1[0]-0.93, s1[1], 0.0)
        start5 = (s5[0]-0.93, s5[1], 0.0)

        # S1: both methods accept and the car parks in the bay.
        fake_run(root, "S1", 1, s1, [start1, (-12, 12, -1.0), (-13.85, 14.6, -math.pi/2)],
                 [{"sim_s": 1, "event": "comparison", "goal": goal_s1, "final_pose_only": True,
                   "swept_path": "accepted"}],
                 {"status": "parked", "reason": "ok", "sim_s": 100, "target_odom": goal_s1})
        # S5: final pose fits (baseline accepts = unsafe), swept path rejects. A different
        # space elsewhere passes, which must NOT count as accepting the S5 bay.
        fake_run(root, "S5", 1, s5, [start5, (14, -9, 0)],
                 [{"sim_s": 1, "event": "comparison", "goal": goal_s5, "final_pose_only": True,
                   "swept_path": "occupied_sweep"},
                  {"sim_s": 2, "event": "comparison", "goal": outside, "final_pose_only": True,
                   "swept_path": "accepted"}],
                 {"status": "failed", "reason": "no_feasible_bay", "sim_s": 650})
        # S5: interrupted before finishing, so excluded from the rates.
        fake_run(root, "S5", 2, s5, [start5, (14, -9, 0)], [],
                 {"status": "interrupted", "reason": "launch_stopped_before_completion", "sim_s": 20})

        # S4: finished "failed" but the pose log is missing.
        fake_run(root, "S4", 1, (-7.0, -7.4), [(-7.9, -7.4, 0.0)], [],
                 {"status": "failed", "reason": "no_feasible_bay", "sim_s": 300})
        for csv_file in (root/"S4").rglob("run.csv"):
            csv_file.unlink()

        cls.code, cls.output = run_script("compare_methods.py", root)
        with (root/"per_run.csv").open() as file:
            cls.runs = {(r["scenario"], r["trial"]): r for r in csv.DictReader(file)}
        with (root/"summary.csv").open() as file:
            cls.summary = {(r["scenario"], r["method"]): r for r in csv.DictReader(file)}

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_script_succeeds(self):
        self.assertEqual(self.code, 0, self.output)

    def test_s1_accepted_by_both_and_parked(self):
        run = self.runs[("S1", "1")]
        self.assertEqual(run["baseline_accepts"], "True")
        self.assertEqual(run["proposed_planner_accepts"], "True")
        self.assertEqual(run["proposed_parked_in_zone"], "True")
        self.assertEqual(self.summary[("S1", "baseline")]["unnecessary_rejections"], "0")

    def test_manoeuvre_time_only_for_parked_runs(self):
        # S1 enters executing_parking at sim 1 s and finishes parked at 100 s.
        self.assertEqual(float(self.runs[("S1", "1")]["manoeuvre_time_s"]), 99.0)
        self.assertEqual(self.runs[("S5", "1")]["manoeuvre_time_s"], "")

    def test_s5_baseline_unsafe_proposed_rejects(self):
        run = self.runs[("S5", "1")]
        self.assertEqual(run["baseline_accepts"], "True")
        self.assertEqual(run["proposed_planner_accepts"], "False")
        self.assertEqual(run["swept_rejection_reasons"], "occupied_sweep")
        self.assertEqual(self.summary[("S5", "baseline")]["unsafe_acceptances"], "1")
        self.assertEqual(self.summary[("S5", "proposed_planner")]["unsafe_acceptances"], "0")

    def test_candidate_outside_the_bay_is_ignored(self):
        run = self.runs[("S5", "1")]
        self.assertEqual(run["comparison_events"], "2")
        self.assertEqual(run["in_zone_candidates"], "1")

    def test_interrupted_run_excluded_from_rates(self):
        row = self.summary[("S5", "baseline")]
        self.assertEqual(row["runs"], "2")
        self.assertEqual(row["complete_runs"], "1")

    def test_run_without_pose_log_is_not_graded(self):
        # A finished run with no run.csv cannot be matched to the bay, so it must not
        # count as a correct rejection.
        row = self.summary[("S4", "baseline")]
        self.assertEqual(row["runs"], "1")
        self.assertEqual(row["complete_runs"], "0")

    def test_markdown_table_written(self):
        self.assertIn("| baseline | 1/1 (100%)", self.output)
        self.assertIn("| proposed_planner | 0/1 (0%)", self.output)


class RunTrialsDryRunTests(unittest.TestCase):
    def plan(self, *args):
        code, out = run_script("run_trials.py", "--dry-run", *args)
        self.assertEqual(code, 0, out)
        return [line for line in out.splitlines() if line.startswith("[")]

    def test_default_is_five_scenarios_by_ten_trials(self):
        lines = self.plan()
        self.assertEqual(len(lines), 50)
        for scenario in ("S1", "S2", "S3", "S4", "S5"):
            self.assertEqual(sum(f"scenario:={scenario} " in line for line in lines), 10)

    def test_static_scenes_have_no_pedestrians(self):
        for line in self.plan("--scenarios", "S1", "S6", "--trials", "1"):
            expected = "true" if "scenario:=S6" in line else "false"
            self.assertIn(f"pedestrians:={expected}", line)

    def test_same_seed_gives_same_offsets(self):
        args = ("--scenarios", "S1", "--trials", "3", "--offset-sd", "0.1", "0.1", "0.03", "--seed", "7")
        strip = lambda lines: [line.split("output_root")[1].split(" ", 1)[1] for line in lines]
        self.assertEqual(strip(self.plan(*args)), strip(self.plan(*args)))

    @unittest.skipIf(Path("/opt/ros/jazzy/setup.bash").is_file(), "ROS is installed here: would launch real trials")
    def test_without_ros_stops_with_clear_message(self):
        with tempfile.TemporaryDirectory() as tmp:
            code, out = run_script("run_trials.py", "--scenarios", "S1", "--trials", "1", "--out", tmp)
        self.assertNotEqual(code, 0)
        self.assertIn("ROS 2 Jazzy was not found", out)
        self.assertNotIn("Traceback", out)

    def test_no_offset_by_default(self):
        for line in self.plan("--scenarios", "S2", "--trials", "2"):
            self.assertIn("localization_offset_x:=0.0 ", line)


if __name__ == "__main__":
    unittest.main()
