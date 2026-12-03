import json
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT/"evaluation")]
import analyse
from parking_system import bays
from parking_system.geometry import Vehicle, to_local, to_world
from parking_system.grid import ObstacleMap

CFG = json.loads((ROOT/"config/parking.json").read_text())
VEHICLE = Vehicle(**CFG["vehicle"])
CAR_W, CAR_L, KERB, RES = 2.12, 3.0, 3.618, 0.05
MARGINS = CFG["bay"]["side_margin_m"], CFG["bay"]["bay_margin_m"]
REF = analyse.REF
BASE = {"gap": 3.4, "angle": 0.0, "pillar": 0.0, "aisle": 7.0, "margin": 0.1}


def box_points(x, y, yaw, sx, sy, step=0.05):
    xs, ys = np.arange(-sx/2, sx/2 + 1e-9, step), np.arange(-sy/2, sy/2 + 1e-9, step)
    return to_world((x, y, yaw), np.stack(np.meshgrid(xs, ys), axis=-1).reshape(-1, 2))


def scene(gap, angle, pillar, aisle, **_):
    near = gap/2 + CAR_W/2
    boxes = [(-near - k*(CAR_W + 0.75), CAR_L/2, 0.0, CAR_W, CAR_L) for k in range(3)]
    boxes += [(near + k*(CAR_W + 0.75), CAR_L/2, 0.0, CAR_W, CAR_L) for k in range(1, 3)]
    a = math.radians(angle)
    boxes.append((near - math.sin(a)*CAR_L/2, CAR_L - math.cos(a)*CAR_L/2, -a, CAR_W, CAR_L))
    if pillar > 0:
        boxes.append((near, -pillar/2, 0.0, CAR_W, pillar))
    boxes += [(0.0, KERB + 0.1, 0.0, 30.0, 0.2), (0.0, -aisle - CAR_L/2, 0.0, 30.0, CAR_L)]
    return np.vstack([box_points(*b) for b in boxes])


def raster(points):
    width, height = int(30/RES), int(24/RES)
    data = np.zeros((height, width), dtype=np.int16)
    i, j = np.floor((points - (-15.0, -14.0))/RES).astype(int).T
    keep = (i >= 0) & (i < width) & (j >= 0) & (j < height)
    data[j[keep], i[keep]] = 100
    return ObstacleMap(data, width, height, RES, (-15.0, -14.0, 0.0))


def touches(poses, points, margin=0.0):
    near = points[np.hypot(*(points - poses[0][:2]).T) < 15]
    return any(VEHICLE.contains(p, near, margin).any() for p in poses)


def entry_exists(points, bay, start, final_margin=0.0, path_margin=0.0):
    if touches([bay.goal], points, final_margin):
        return False
    lane = to_local(bay.mouth, [start[:2]])[0][1]
    for dy in CFG["bay"]["lane_offsets_m"]:
        for radius in np.arange(VEHICLE.min_radius + CFG["bay"]["radius_margin_m"], 10.0, 0.2):
            plan = bays.reverse_entry(bay, start, float(radius), lane - bay.side*dy, VEHICLE)
            if plan and not touches([p for _, leg in plan.legs for p in leg], points, path_margin):
                return True
    return False


def world_bay(case):
    sign = math.copysign(1.0, case["mouth_y"])
    heading, lane = (math.pi if sign > 0 else 0.0), sign*6.647
    depth = REF["rules"]["kerb_face_y_m"] - abs(case["mouth_y"])
    bay = bays._make_bay((case["x"], lane, heading), -1, abs(case["mouth_y"] - lane), 0.0, depth, VEHICLE, CFG["bay"])
    return bay, (case["x"] - 6.0*math.cos(heading), lane, heading)


def label_check(case, points):
    bay, start = world_bay(case)
    return {"parked_position_clear": not touches([bay.goal], points, CFG["bay"]["side_margin_m"]),
            "contact_free_entry": entry_exists(points, bay, start),
            "entry_with_margins": entry_exists(points, bay, start, *MARGINS)}


def decide(points, aisle, margin):
    grid, pose = raster(points), (-1.0, -aisle/2, 0.0)
    found = [b for b in bays.detect(grid, pose, 0.0, VEHICLE, CFG["bay"])
             if b.side == 1 and abs(b.mouth[0]) < 1.0]
    if not found:
        return False, False
    bay = found[0]
    if bay.goal is None:
        return False, False
    bays.assess(grid, bay, (-6.0, -aisle/2, 0.0), VEHICLE, CFG["bay"], margin)
    return bay.decision == "accept", bay.detail.get("final_pose_only") == "accept"


def case(**change):
    p = {**BASE, **change}
    points = scene(**p)
    ours, baseline = decide(points, p["aisle"], p["margin"])
    bay = bays._make_bay((0.0, -p["aisle"]/2, 0.0), 1, p["aisle"]/2, 0.0, KERB, VEHICLE, CFG["bay"])
    start = (-6.0, -p["aisle"]/2, 0.0)
    return {**p, "reachable": entry_exists(points, bay, start), "truth": entry_exists(points, bay, start, *MARGINS),
            "ours": ours, "baseline": baseline}


SWEEPS = {"gap": ("Gap between neighbours (m)", np.round(np.arange(2.2, 3.81, 0.1), 2)),
          "angle": ("Angle of the car beyond the bay (deg)", np.arange(-30, 31, 5)),
          "pillar": ("Pillar protruding into the aisle (m)", np.round(np.arange(0.0, 3.01, 0.25), 2)),
          "aisle": ("Aisle width (m)", np.round(np.arange(3.5, 8.01, 0.5), 2))}


def main():
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT/"results/sweep"
    out.mkdir(parents=True, exist_ok=True)
    rows = [case(**{key: float(v)}) | {"sweep": key} for key, (_, values) in SWEEPS.items() for v in values]
    rows += [case(pillar=float(v), margin=m) | {"sweep": f"margin_{m}"}
             for m in (0.0, 0.2) for v in SWEEPS["pillar"][1]]
    (out/"sweep.json").write_text(json.dumps(rows, indent=1))
    fig, axes = plt.subplots(1, 4, figsize=(16, 3.4), sharey=True)
    for ax, (key, (label, _)) in zip(axes, SWEEPS.items()):
        sel = [r for r in rows if r["sweep"] == key]
        x = [r[key] for r in sel]
        ax.fill_between(x, 0, [r["truth"] for r in sel], step="mid", color="tab:green", alpha=0.2, label="Safe with the fixed margins")
        ax.step(x, [r["baseline"] + 0.04 for r in sel], where="mid", color="tab:red", label="Final position only")
        ax.step(x, [r["ours"] - 0.04 for r in sel], where="mid", color="tab:blue", label="Ours, margin 0.1 m")
        if key == "pillar":
            for m, style in ((0.0, ":"), (0.2, "--")):
                alt = [r for r in rows if r["sweep"] == f"margin_{m}"]
                ax.step(x, [r["ours"] - 0.08 for r in alt], where="mid", color="tab:blue", ls=style, lw=1,
                        label=f"Ours, margin {m} m")
            ax.legend(fontsize=7, loc="center left")
        ax.set_xlabel(label)
        ax.set_yticks([0, 1], ["reject", "accept"])
    axes[0].legend(fontsize=7, loc="center left")
    fig.tight_layout()
    fig.savefig(out/"sweep.png", dpi=150)
    lines = ["| Sweep | Cases | Safe | Final-position-only: accepted, no contact-free entry | "
             "Ours: accepted, not safe | Ours: rejected, safe |", "|---|---|---|---|---|---|"]
    for key in [*SWEEPS, "margin_0.0", "margin_0.2"]:
        sel = [r for r in rows if r["sweep"] == key]
        lines.append(f"| {key} | {len(sel)} | {sum(r['truth'] for r in sel)} | "
                     f"{sum(r['baseline'] and not r['reachable'] for r in sel)} | "
                     f"{sum(r['ours'] and not r['truth'] for r in sel)} | {sum(r['truth'] and not r['ours'] for r in sel)} |")
    lines += ["", "Labels of the simulated car park checked against its true collision geometry:", "",
              "| Bay | Label | Parked position clear | Contact-free entry | Entry with the fixed margins |", "|---|---|---|---|---|"]
    for c in REF["cases"]:
        r = label_check(c, analyse.OBSTACLE_POINTS)
        lines.append(f"| {c['name']} | {c['checks'] or 'valid'} | " + " | ".join("yes" if v else "no" for v in r.values()) + " |")
    (out/"summary.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
