"""Boundary checks for v0.7.4's real path_crosses_motion implementation.

These checks use synthetic motion histories, not a Gazebo observation.
Run with LIMO_PROJECT_DIR pointing to the extracted parking_lot_sim directory.
"""
import ast
import math
import os
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np

ROOT = Path(os.environ['LIMO_PROJECT_DIR'])
sys.path.insert(0, str(ROOT/'scripts'))
from parking_core import distance, in_box
from patrol_route import Point, wrap

tree = ast.parse((ROOT/'scripts/parking_mission.py').read_text())
cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'ParkingMission')
method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'path_crosses_motion')
namespace = dict(math=math, distance=distance, in_box=in_box, Point=Point, wrap=wrap)
exec(compile(ast.Module(body=[method], type_ignores=[]), 'parking_mission.py', 'exec'), namespace)


class MotionPolicyTests(unittest.TestCase):
    def check_history(self, stamps, expected, point=(0.5, 0.0), now=4.0):
        node = SimpleNamespace(
            settings={'exploration_motion_memory_s':14.0},
            footprint=SimpleNamespace(bounds=lambda margin: (-0.3, 0.7, 0.4)),
            motion_history=[(s,np.array([point])) for s in stamps])
        legs=[(-1,[Point(0,0,0,0),Point(1,0,0,0)])]
        self.assertEqual(namespace['path_crosses_motion'](node,legs,now),expected)

    def test_two_updates_do_not_trigger(self):
        self.check_history([3.0,3.8],False)

    def test_three_updates_over_required_span_trigger(self):
        self.check_history([3.0,3.2,3.4],True)

    def test_three_updates_with_short_span_do_not_trigger(self):
        self.check_history([3.0,3.1,3.2],False)

    def test_four_updates_can_trigger_in_exploration(self):
        self.check_history([3.0,3.2,3.4,3.6],True)

    def test_motion_outside_the_path_does_not_trigger(self):
        self.check_history([3.0,3.2,3.4],False,point=(0.5,4.0))

    def test_old_updates_outside_memory_do_not_trigger(self):
        self.check_history([3.0,3.2,3.4],False,now=18.0)


if __name__ == '__main__':
    unittest.main(verbosity=2)
