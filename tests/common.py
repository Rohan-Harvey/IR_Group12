import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from parking_system import bays
from parking_system.geometry import Vehicle
from parking_system.grid import ObstacleMap

CFG = json.loads((ROOT/"config/parking.json").read_text())
VEHICLE = Vehicle(**CFG["vehicle"])
RES = 0.05


def car_park(gap, bollard=False, block=False, depth=3.8, left_car=True):
    data = np.zeros((int(20/RES), int(40/RES)), dtype=np.int16)

    def fill(x0, x1, y0, y1):
        data[int((y0 + 12)/RES):int((y1 + 12)/RES), int(x0/RES):int(x1/RES)] = 100

    fill(0, 40, depth, depth + 0.2)
    if left_car:
        fill(20 - gap/2 - 2.12, 20 - gap/2, 0.3, 3.3)
    fill(20 + gap/2, 20 + gap/2 + 2.12, 0.3, 3.3)
    if bollard:
        fill(19.85, 20.15, -0.35, -0.05)
    if block:
        fill(19.4, 20.6, 1.4, 2.0)
    grid = ObstacleMap(data, data.shape[1], data.shape[0], RES, (0.0, -12.0, 0.0))
    bay = bays._make_bay((0.0, -3.5, 0.0), 1, 3.5, 20.0, depth, VEHICLE, CFG["bay"])
    return grid, bay


def decide(grid, bay):
    bays.assess(grid, bay, (13.0, -3.5, 0.0), VEHICLE, CFG["bay"])
    return bay.decision, bay.detail["final_pose_only"]
