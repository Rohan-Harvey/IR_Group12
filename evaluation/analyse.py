import csv
import json
import math
import os
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
WORLD = os.environ.get("WORLD", "parking_lot")
sys.path.insert(0, str(ROOT))
from parking_system.geometry import Vehicle, compose, outline, to_local, to_world, wrap


def pose2d(text):
    v = [float(x) for x in text.split()] if text else [0.0]*6
    return (v[0], v[1], v[5])


def scene_models(world):
    for model in world.findall("model"):
        yield model.get("name"), pose2d(model.findtext("pose")), model
    for include in world.findall("include"):
        path = ROOT/include.findtext("uri").replace("model://", "")/"model.sdf"
        yield include.findtext("name"), pose2d(include.findtext("pose")), ET.parse(path).getroot().find("model")


def obstacles(step=0.05):
    world = ET.parse(ROOT/f"models/{WORLD}.sdf").getroot().find("world")
    points, owners = [], []
    for name, frame, model in scene_models(world):
        if model.findtext("static") != "true" or name in ("ground", "curbs"):
            continue
        for collision in model.iter("collision"):
            sx, sy, _ = (float(v) for v in collision.findtext("geometry/box/size").split())
            edge = outline(-sx/2, sx/2, -sy/2, sy/2, step)
            points.append(to_world(compose(frame, pose2d(collision.findtext("pose"))), edge))
            owners += [name]*len(edge)
    return np.vstack(points), np.array(owners)

REF = json.loads((ROOT/"evaluation"/("reference.json" if WORLD == "parking_lot" else f"reference_{WORLD}.json")).read_text())
CFG = json.loads((ROOT/"config/parking.json").read_text())
VEHICLE = Vehicle(**CFG["vehicle"])
CASES = {c["name"]: c for c in REF["cases"]}
OBSTACLE_POINTS, OBSTACLE_NAMES = obstacles()
KINDS = {"entry": "Entry blocked, parked position clear", "final_pose": "Parked position blocked",
         "depth": "Too shallow", "person": "Person in the bay"}
ESTIMATORS = {"slam": ("tab:blue", "SLAM Toolbox"), "pf": ("tab:orange", "Particle filter"),
              "odom": ("tab:red", "Wheel odometry")}


def gap_to(pose, points):
    local = to_local(pose, points)
    dx = np.maximum(np.maximum(-VEHICLE.rear - local[:, 0], local[:, 0] - VEHICLE.front), 0)
    return np.hypot(dx, np.maximum(np.abs(local[:, 1]) - VEHICLE.half_width, 0))


def clearance(pose):
    near = np.hypot(*(OBSTACLE_POINTS - pose[:2]).T) < 6.0
    if not near.any():
        return math.inf, ""
    d = gap_to(pose, OBSTACLE_POINTS[near])
    k = int(np.argmin(d))
    return float(d[k]), OBSTACLE_NAMES[near][k]


def read(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def wilson(k, n, z=1.96):
    if n == 0:
        return (0.0, 1.0)
    p = k/n
    centre, half = (p + z*z/(2*n))/(1 + z*z/n), z*math.sqrt(p*(1 - p)/n + z*z/(4*n*n))/(1 + z*z/n)
    return (max(0.0, centre - half), min(1.0, centre + half))


def rate(k, n):
    lo, hi = wilson(k, n)
    return f"{k}/{n} ({lo:.0%}–{hi:.0%})"


def match_case(point):
    row = "north" if point[1] > 0 else "south"
    best = min((c for c in REF["cases"] if c["row"] == row), key=lambda c: abs(c["x"] - point[0]))
    return best["name"] if abs(best["x"] - point[0]) < 2.0 else None


def align(t_log, odom, t_truth, true_pose, window_s=8.0):
    early = (t_log >= t_truth[0]) & (t_log <= t_truth[0] + window_s)
    truth_yaw = np.interp(t_log[early], t_truth, np.unwrap(true_pose[:, 2]))
    gap = truth_yaw - odom[early, 2]
    yaw = math.atan2(np.sin(gap).mean(), np.cos(gap).mean())
    b = np.column_stack([np.interp(t_log[early], t_truth, true_pose[:, i]) for i in (0, 1)])
    c, s = math.cos(yaw), math.sin(yaw)
    shift = (b - odom[early, :2] @ np.array([[c, s], [-s, c]])).mean(axis=0)
    return (float(shift[0]), float(shift[1]), yaw)


def analyse_run(path):
    result = json.loads((path/"result.json").read_text())
    log, truth = read(path/"run.csv"), read(path/"truth.csv")
    t_truth = np.array([float(r["sim_s"]) for r in truth])
    true_pose = np.array([[float(r["x"]), float(r["y"]), float(r["yaw"])] for r in truth])
    t_log = np.array([float(r["sim_s"]) for r in log])
    odom = np.array([[float(r["odom_x"]), float(r["odom_y"]), float(r["odom_yaw"])] for r in log])
    origin = align(t_log, odom, t_truth, true_pose)

    text = (path/"launch.log").read_text(errors="ignore")
    checks = re.findall(r"bay (\d+): (\w+) \{'final_pose_only': '(\w+)'", text)
    ours = {int(i) for i, decision, _ in checks if decision == "accept"}
    final_only = {int(i) for i, _, decision in checks if decision == "accept"}
    stopped = {int(i) for i in re.findall(r"stopping \{'bay': (\d+)\}", text)}
    recentred = [float(v) for v in re.findall(r"re-centred by ([-+.\d]+) m", text)]
    robot, baseline, committed, measured = {}, {}, {}, {}
    for bay in result["bays"]:
        mouth = compose(origin, tuple(bay["mouth"]))
        name = match_case(mouth[:2])
        if name is not None:
            if "width_m" in bay:
                measured[name] = (bay["width_m"], mouth[0] - CASES[name]["x"])
            robot[name] = robot.get(name, False) or bay["id"] in ours
            baseline[name] = baseline.get(name, False) or bay["id"] in final_only
            committed[name] = committed.get(name, False) or bay["id"] in stopped

    yaw_truth = np.unwrap(true_pose[:, 2])
    estimates, errors = {}, {}
    for key in ESTIMATORS:
        est = np.array([[float(r[f"{key}_x"]), float(r[f"{key}_y"]), float(r[f"{key}_yaw"])] for r in log])
        ok = np.isfinite(est).all(axis=1)
        world = np.array([compose(origin, tuple(p)) for p in est[ok]])
        t = t_log[ok]
        estimates[key] = (t, world)
        inside = (t >= t_truth[0]) & (t <= t_truth[-1])
        tx, ty = (np.interp(t[inside], t_truth, true_pose[:, i]) for i in (0, 1))
        heading = np.degrees(np.abs([wrap(a) for a in world[inside, 2] - np.interp(t[inside], t_truth, yaw_truth)]))
        errors[key] = (t[inside], np.hypot(world[inside, 0] - tx, world[inside, 1] - ty), heading)

    states = np.array([r["state"] for r in log])
    parking_times = t_log[states == "parking"]
    gaps = [(clearance(tuple(true_pose[i])), t_truth[i]) for i in range(0, len(true_pose), 5)]
    min_all = min(gaps, key=lambda g: g[0][0])
    in_parking = [g for g in gaps if len(parking_times) and parking_times[0] <= g[1] <= parking_times[-1] + 2]
    min_parking = min(in_parking, key=lambda g: g[0][0]) if in_parking else ((math.inf, ""), 0)

    passes = 0
    for case in (c for c in REF["cases"] if c["valid"]):
        travel = -1 if case["mouth_y"] > 0 else 1
        in_aisle = (true_pose[:, 1]*np.sign(case["mouth_y"]) > 3.0) & (np.abs(np.cos(true_pose[:, 2]) - travel) < 0.2)
        beyond = travel*(true_pose[:, 0] - case["x"]) > 0
        passes += int(np.sum(in_aisle[1:] & ~beyond[:-1] & beyond[1:]))
    person_gap, moving_gap = math.inf, math.inf
    speed = np.hypot(*np.gradient(true_pose[:, :2], t_truth, axis=0).T)
    if (path/"people.csv").exists():
        people = read(path/"people.csv")
        for row in people:
            t = float(row["sim_s"])
            if t_truth[0] <= t <= t_truth[-1]:
                pose = tuple(np.interp(t, t_truth, true_pose[:, i]) for i in (0, 1)) + (np.interp(t, t_truth, yaw_truth),)
                gap = float(gap_to(pose, [(float(row["x"]), float(row["y"]))])[0]) - 0.25
                person_gap = min(person_gap, gap)
                if np.interp(t, t_truth, speed) > 0.05:
                    moving_gap = min(moving_gap, gap)
    run = {"name": path.name, "start": path.name.rsplit("_", 1)[0], "reason": result.get("reason", ""),
           "person_m": person_gap, "moving_person_m": moving_gap, "yields": text.count("stopping for a person nearby"),
           "guard_stops": len(re.findall(r"guard stop \{'parking': True\}", text)), "status": result["status"], "robot": robot, "baseline": baseline,
           "committed": committed, "measured": measured, "errors": errors, "estimates": estimates, "truth": (t_truth, true_pose),
           "passes": passes,
           "min_clearance_m": min_all[0][0], "nearest": min_all[0][1],
           "min_parking_clearance_m": min_parking[0][0], "parked_case": None, "lateral_m": math.inf,
           "heading_deg": math.inf, "mission_s": float(t_log[-1]),
           "recentre_m": recentred[-1] if recentred else math.nan}
    if "bay" in result:
        bay = next(b for b in result["bays"] if b["id"] == result["bay"])
        name = match_case(compose(origin, tuple(bay["mouth"]))[:2])
        if name is not None:
            case, final = CASES[name], true_pose[-1]
            facing = -math.pi/2 if case["row"] == "north" else math.pi/2
            kerb = math.copysign(REF["rules"]["kerb_face_y_m"], case["mouth_y"])
            run.update(parked_case=name, lateral_m=abs(final[0] - case["x"]),
                       heading_deg=math.degrees(abs(wrap(final[2] - facing))),
                       rear_gap_m=abs(kerb - final[1]) - VEHICLE.rear,
                       manoeuvre_s=float(t_log[-1] - parking_times[0]) if len(parking_times) else math.nan)
    rules = REF["rules"]
    parked_valid = run["parked_case"] is not None and CASES[run["parked_case"]]["valid"]
    run["checks"] = {
        "Parked in a valid bay": parked_valid,
        "Within 0.3 m and 5°": (parked_valid and run["lateral_m"] <= rules["final_position_tolerance_m"]
                                and run["heading_deg"] <= rules["final_heading_tolerance_deg"]),
        "On the first pass": parked_valid and run["passes"] <= 1,
        "No contact": run["min_clearance_m"] > 0.0,
        "Never stopped for an invalid bay": not any(v and not CASES[c]["valid"] for c, v in committed.items()),
        "Every blocked entry rejected": not any(v and CASES[c]["checks"] == "entry" for c, v in robot.items()),
    }
    return run


def plot_world(ax):
    ax.scatter(OBSTACLE_POINTS[::4, 0], OBSTACLE_POINTS[::4, 1], s=0.3, c="0.75")
    for c in REF["cases"]:
        ax.annotate(c["name"], (c["x"], c["mouth_y"]*1.22), ha="center", fontsize=8,
                    color="tab:green" if c["valid"] else "0.35")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_aspect("equal")


def plot(runs, out):
    run = next((r for r in runs if r["start"] == REF["starts"][0]["name"]), runs[0])
    truth = run["truth"][1]
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(16, 5.5), gridspec_kw={"width_ratios": [2, 1]})
    plot_world(ax)
    ax.plot(truth[:, 0], truth[:, 1], "k-", lw=2.2, label="Ground truth")
    for key, (colour, label) in ESTIMATORS.items():
        style = "--" if key == "odom" else "-"
        ax.plot(*run["estimates"][key][1][:, :2].T, color=colour, lw=1.2, ls=style, label=label)
        bx.plot(*run["errors"][key][:2], color=colour, ls=style, label=label)
    ax.set_title(f"Estimated and true trajectory ({run['name']})")
    ax.legend(loc="lower left", fontsize=8, ncol=2)
    bx.set_xlabel("Simulation time (s)")
    bx.set_ylabel("Position error (m)")
    bx.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out/"trajectory.png", dpi=150)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(11, 5.5))
    plot_world(ax)
    colours = dict(zip([s["name"] for s in REF["starts"]], plt.cm.tab10.colors))
    for r in runs:
        truth = r["truth"][1]
        ax.plot(truth[:, 0], truth[:, 1], color=colours.get(r["start"], "k"), lw=1.2)
    for s in REF["starts"]:
        ax.plot(s["x"], s["y"], "o", color=colours[s["name"]], label=s["name"])
    ax.set_title("True paths from every start pose")
    ax.legend(loc="lower left", fontsize=8, ncol=3)
    fig.tight_layout()
    fig.savefig(out/"start_poses.png", dpi=150)
    plt.close(fig)


def mean_sd(values, digits=2):
    values = [v for v in values if v is not None and np.isfinite(v)]
    return f"{np.mean(values):.{digits}f} ± {np.std(values):.{digits}f}" if values else "n/a"


def main():
    folder = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT/"results/trials"
    runs = [analyse_run(p) for p in sorted(folder.iterdir()) if (p/"result.json").exists() and (p/"truth.csv").exists()]
    if not runs:
        sys.exit(f"no finished runs in {folder}")
    n, starts = len(runs), sorted({r["start"] for r in runs})
    check_names = list(runs[0]["checks"])
    lines = [f"# Evaluation ({n} runs from {len(starts)} start poses)", "", "## Run checklist", "",
             "| Run | " + " | ".join(check_names) + " |", "|---" * (len(check_names) + 1) + "|"]
    for run in runs:
        marks = ("yes" if run["checks"][c] else "**no**" for c in check_names)
        lines.append(f"| {run['name']} | " + " | ".join(marks) + " |")
    lines.append("| all | " + " | ".join(f"{sum(r['checks'][c] for r in runs)}/{n}" for c in check_names) + " |")

    lines += ["", "## Bay decisions", "",
              "For each bay: in how many runs the robot saw it, and in how many of those it passed our check and "
              "the final-position-only check at least once, and the robot stopped for it.", "",
              "| Bay | Case | Should fail on | Seen | Passed ours | Passed final-pose-only | Stopped for |",
              "|---|---|---|---|---|---|---|"]
    tally = {}
    for c in REF["cases"]:
        seen = [r for r in runs if c["name"] in r["robot"]]
        ours = sum(r["robot"][c["name"]] for r in seen)
        base = sum(r["baseline"][c["name"]] for r in seen)
        stop = sum(r["committed"][c["name"]] for r in seen)
        kind = c["checks"] or "valid"
        lines.append(f"| {c['name']} | {c['description']} | {kind} | {len(seen)}/{n} | {ours} | {base} | {stop} |")
        t = tally.setdefault(kind, [0, 0, 0])
        t[0], t[1], t[2] = t[0] + len(seen), t[1] + ours, t[2] + base

    lines += ["", "Acceptance rate by kind of case (bay checks seen, 95% Wilson interval):", "",
              "| Kind | Ours accepted | Final-pose-only accepted |", "|---|---|---|"]
    for kind in list(KINDS) + ["valid"]:
        if kind in tally:
            seen, ours, base = tally[kind]
            lines.append(f"| {KINDS.get(kind, 'Valid bay')} | {rate(ours, seen)} | {rate(base, seen)} |")
    invalid = [sum(t[i] for k, t in tally.items() if k != "valid") for i in range(3)]
    valid = tally.get("valid", [0, 0, 0])
    lines += ["", "| Policy | Unsafe acceptances | Unnecessary rejections |", "|---|---|---|",
              f"| Final position + reverse path (ours) | {rate(invalid[1], invalid[0])} | "
              f"{rate(valid[0] - valid[1], valid[0])} |",
              f"| Final position only | {rate(invalid[2], invalid[0])} | {rate(valid[0] - valid[2], valid[0])} |"]

    lines += ["", "## Bay measurement (robot's last estimate against the reference, mean ± sd)", "",
              "| Bay | Reference width (m) | Measured width (m) | Width error (m) | Centre error along the row (m) |",
              "|---|---|---|---|---|"]
    errors = []
    for c in REF["cases"]:
        values = [r["measured"][c["name"]] for r in runs if c["name"] in r["measured"]]
        if values:
            width, centre = np.array(values).T
            lines.append(f"| {c['name']} | {c['width_m']:.2f} | {mean_sd(width)} | {mean_sd(width - c['width_m'])} | "
                         f"{mean_sd(centre)} |")
            if not c.get("angled"):
                errors += [(w - c["width_m"], x) for w, x in values]
    if errors:
        width, centre = np.array(errors).T
        lines += ["", f"All bays with straight neighbours: width error {mean_sd(width)} m, mean absolute "
                      f"{np.mean(np.abs(width)):.2f} m; centre error {mean_sd(centre)} m, mean absolute "
                      f"{np.mean(np.abs(centre)):.2f} m."]

    parked = [r for r in runs if r["parked_case"]]
    lines += ["", "## Parking (measured from ground truth)", "",
              f"- Bays parked in: {', '.join(sorted({r['parked_case'] for r in parked})) or 'none'}",
              f"- Lateral error (m): {mean_sd([r['lateral_m'] for r in parked])}",
              f"- Heading error (deg): {mean_sd([r['heading_deg'] for r in parked], 1)}",
              f"- Rear gap to the kerb (m, target 0.30): {mean_sd([r.get('rear_gap_m') for r in parked])}",
              f"- Minimum clearance to any obstacle, whole run (m): {mean_sd([r['min_clearance_m'] for r in runs])}",
              f"- Minimum clearance while parking (m): {mean_sd([r['min_parking_clearance_m'] for r in runs])}",
              f"- Manoeuvre time (s): {mean_sd([r.get('manoeuvre_s') for r in parked], 1)}",
              "", "## Localisation (RMSE against ground truth, mean ± sd over runs)", "",
              "| Estimator | Position (m) | Heading (deg) | Worst position error (m) |", "|---|---|---|---|"]
    for key, (_, label) in ESTIMATORS.items():
        pos = [float(np.sqrt(np.mean(r["errors"][key][1]**2))) for r in runs]
        head = [float(np.sqrt(np.mean(r["errors"][key][2]**2))) for r in runs]
        worst = [float(r["errors"][key][1].max()) for r in runs]
        lines.append(f"| {label} | {mean_sd(pos, 3)} | {mean_sd(head)} | {mean_sd(worst)} |")

    if REF["people"]:
        gaps = [r["person_m"] for r in runs if np.isfinite(r["person_m"])]
        moving = [r["moving_person_m"] for r in runs if np.isfinite(r["moving_person_m"])]
        lines += ["", "## People (true pose recorded from the simulator)", "",
                  f"- Closest approach of the robot's body to a person while the robot moved (m): {mean_sd(moving)}, "
                  f"minimum {min(moving, default=math.nan):.2f}",
                  f"- Closest approach at any time (m): {mean_sd(gaps)}, minimum {min(gaps, default=math.nan):.2f}; "
                  f"a person reached the stopped robot in {sum(g <= 0 for g in gaps)}/{n} runs",
                  f"- Stops for a person: {sum(r['yields'] for r in runs)} in {sum(r['yields'] > 0 for r in runs)}/{n} runs"]
    lines += ["", "## Per run", "", "| Run | Start | Status | Bay | Passes of a valid bay | Lateral (m) | "
              "Heading (°) | Min clearance (m) | Nearest | Re-centred (m) | PF RMSE (m) | Mission (s) | "
              "Guard stops while parking | Person, moving (m) | Person, any (m) |", "|---" * 15 + "|"]
    for r in runs:
        pf = float(np.sqrt(np.mean(r["errors"]["pf"][1]**2)))
        status = f"{r['status']} ({r['reason']})" if r["reason"] else r["status"]
        lines.append(f"| {r['name']} | {r['start']} | {status} | {r['parked_case'] or '-'} | {r['passes']} | "
                     f"{r['lateral_m']:.2f} | {r['heading_deg']:.1f} | {r['min_clearance_m']:.2f} | {r['nearest']} | "
                     f"{r['recentre_m']:+.2f} | {pf:.3f} | {r['mission_s']:.0f} | {r['guard_stops']} | "
                     f"{r['moving_person_m']:.2f} | {r['person_m']:.2f} |".replace("+nan", "-").replace("inf", "-"))
    plot(runs, folder)
    (folder/"summary.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
