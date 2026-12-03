from dataclasses import dataclass, field
import math

import numpy as np

from .geometry import compose, outline, to_local, to_world, wrap


@dataclass
class Bay:
    mouth: tuple
    side: int
    goal: tuple
    decision: str = "pending"
    detail: dict = field(default_factory=dict)
    width: float = math.nan
    depth: float = math.nan
    id: int = 0
    checks: list = field(default_factory=list)
    blocked_until: float = -1.0
    seen: list = field(default_factory=list)


@dataclass
class Plan:
    legs: list
    radius: float


def swept_points(poses, vehicle, margin, rear_margin=None):
    rear = vehicle.rear + (margin if rear_margin is None else rear_margin)
    edge = outline(-rear, vehicle.front + margin, -vehicle.half_width - margin, vehicle.half_width + margin, 0.1)
    return np.vstack([to_world(p, edge) for p in poses])


def row_line(grid, frame, side, x_range=(-4.0, 16.0), reach=9.0):
    hits = []
    for x in np.arange(*x_range, 0.25):
        start = to_world(frame, [(x, 0.0)])[0]
        d = grid.ray(start, frame[2] + side*math.pi/2, reach)
        hits.append(np.nan if d is None else d)
    hits = np.asarray(hits)
    if np.isfinite(hits).mean() < 0.3:
        return None
    return float(np.nanpercentile(hits, 15))


def settled(bay, needed=3, window=4):
    bay.checks = (bay.checks + [bay.decision == "accept"])[-window:]
    return bay.checks[-1] and sum(bay.checks) >= needed


def merge(bay, found, keep=5):
    bay.seen = (bay.seen + [found.mouth[:2]])[-keep:]
    dx, dy = np.median(bay.seen, axis=0) - found.mouth[:2]
    bay.mouth = (found.mouth[0] + dx, found.mouth[1] + dy, found.mouth[2])
    bay.goal = None if found.goal is None else (found.goal[0] + dx, found.goal[1] + dy, found.goal[2])
    bay.decision, bay.detail, bay.width, bay.depth = found.decision, found.detail, found.width, found.depth


def detect(grid, pose, aisle_yaw, vehicle, cfg):
    frame = (pose[0], pose[1], aisle_yaw)
    lo, hi, step = -cfg["search_behind_m"], cfg["search_ahead_m"], 0.05
    xs = np.arange(lo, hi, step)
    found = []
    for side in (-1, 1):
        row = row_line(grid, frame, side)
        if row is None or not cfg["row_distance_m"][0] <= row <= cfg["row_distance_m"][1]:
            continue
        probe = to_world(frame, np.column_stack((xs, np.full_like(xs, side*(row + cfg["probe_depth_m"])))))
        _, free = grid.classify(probe, ground_free=True)
        closed = np.zeros(len(xs), dtype=bool)
        for depth in (0.0, 0.15, 0.3, 0.45):
            line = to_world(frame, np.column_stack((xs, np.full_like(xs, side*(row + depth)))))
            closed |= grid.classify(line)[0]
        walls = xs[closed]
        for run in _runs(xs[free], step*1.5):
            width = run[-1] - run[0] + step
            if width < cfg["min_opening_m"]:
                continue
            if not (np.any((walls < run[0]) & (walls > run[0] - 0.6)) and
                    np.any((walls > run[-1]) & (walls < run[-1] + 0.6))):
                continue
            xc = _centre(grid, frame, side, row, (run[0] + run[-1])/2)
            mouth = _bay_frame(frame, side, row, xc)
            inside = to_world(mouth, [(0.3, 0.0)])[0]
            depth = grid.ray(inside, mouth[2], cfg["max_bay_depth_m"])
            if depth is None:
                continue
            depth += 0.3
            bay = _make_bay(frame, side, row, xc, depth, vehicle, cfg)
            bay.width, bay.depth = float(width), depth
            if depth < vehicle.length + cfg["rear_clearance_m"]:
                bay.goal, bay.decision = None, "reject_obstructed"
                bay.detail = {"final_pose_only": "reject", "free_depth_m": round(depth, 2)}
            found.append(bay)
    return found


def _centre(grid, frame, side, row, xc):
    middles = []
    for depth in (0.6, 1.2, 1.8):
        start = to_world(frame, [(xc, side*(row + depth))])[0]
        ahead, behind = grid.ray(start, frame[2], 3.0), grid.ray(start, frame[2] + math.pi, 3.0)
        if ahead is not None and behind is not None:
            middles.append(xc + (ahead - behind)/2)
    return float(np.median(middles)) if middles else xc


def _runs(values, gap):
    runs, current = [], []
    for v in values:
        if current and v - current[-1] > gap:
            runs.append(current)
            current = []
        current.append(v)
    return runs + ([current] if current else [])


def _bay_frame(frame, side, row, xc):
    mouth = to_world(frame, [(xc, side*row)])[0]
    return (float(mouth[0]), float(mouth[1]), wrap(frame[2] + side*math.pi/2))


def _make_bay(frame, side, row, xc, depth, vehicle, cfg):
    bay = _bay_frame(frame, side, row, xc)
    axle_depth = depth - cfg["rear_clearance_m"] - vehicle.rear
    goal = compose(bay, (axle_depth, 0.0, math.pi))
    return Bay(mouth=(bay[0], bay[1], frame[2]), side=side, goal=goal)


def final_pose_check(grid, bay, vehicle, cfg, margin=0.0):
    m = cfg["side_margin_m"] + margin
    body = grid.rectangle(bay.goal, -vehicle.rear - margin, vehicle.front,
                          -vehicle.half_width - m, vehicle.half_width + m)
    occupied, free = grid.summary(body)
    return occupied == 0 and free >= cfg["min_free_fraction"], occupied, free


def reverse_entry(bay, start, radius, lane_y, vehicle, step=0.1):
    side = bay.side
    frame = bay.mouth
    final = to_local(frame, [bay.goal[:2]])[0]
    straight = side*(final[1] - lane_y) - radius
    if straight < 0.6:
        return None
    alphas = np.linspace(0, math.pi/2, max(2, int(radius*math.pi/2/step)))
    cx, cy = radius, lane_y + side*radius
    arc = [(cx - radius*math.sin(a), cy - side*radius*math.cos(a), -side*a) for a in alphas]
    ys = np.linspace(arc[-1][1], final[1], max(2, int(straight/step) + 1))[1:]
    insertion = [(0.0, y, -side*math.pi/2) for y in ys]
    reverse = arc + insertion
    staging = reverse[0]

    s = to_local(frame, [start[:2]])[0]
    if abs(wrap(start[2] - frame[2])) > 0.35:
        return None
    legs = []
    if staging[0] - s[0] < 2.5:
        back_x = staging[0] - 3.0
        legs.append((-1, _lane_change(s[0], s[1], back_x, s[1], step)))
        s = (back_x, s[1])
    legs.append((1, _lane_change(s[0], s[1], staging[0], staging[1], step)))
    legs.append((-1, reverse))
    world = [(d, [compose(frame, p) for p in pts]) for d, pts in legs]
    return Plan(legs=world, radius=radius)


def _lane_change(x0, y0, x1, y1, step):
    n = max(2, int(abs(x1 - x0)/step) + 1)
    xs = np.linspace(x0, x1, n)
    t = (xs - x0)/(x1 - x0) if x1 != x0 else np.ones(n)
    ys = y0 + (y1 - y0)*(1 - np.cos(math.pi*t))/2
    slope = (y1 - y0)*math.pi/2*np.sin(math.pi*t)/(x1 - x0) if x1 != x0 else np.zeros(n)
    return [(float(x), float(y), float(h)) for x, y, h in zip(xs, ys, np.arctan(slope))]


def sweep_check(grid, plan, vehicle, cfg, margin=0.0):
    *approach, (_, reverse) = plan.legs
    for _, poses in approach:
        if grid.classify(swept_points(poses, vehicle, cfg["sweep_margin_m"] + margin))[0].any():
            return False, "approach_sweep_collides"
    occupied, free = grid.classify(swept_points(reverse, vehicle, cfg["bay_margin_m"] + margin, margin))
    if occupied.any():
        return False, "reverse_sweep_collides"
    if free.mean() < cfg["min_sweep_observed"]:
        return False, "reverse_sweep_unobserved"
    return True, "clear"


def assess(grid, bay, pose, vehicle, cfg, margin=0.0, check_path=True):
    final_ok, occupied, free = final_pose_check(grid, bay, vehicle, cfg, margin)
    report = {"final_pose_only": "accept" if final_ok else "reject", "extra_margin_m": round(margin, 3),
              "final_occupied_cells": occupied, "final_free_fraction": round(free, 3)}
    if not final_ok:
        bay.decision = "reject_final_pose"
        bay.detail = report
        return None
    frame = bay.mouth
    lane = to_local(frame, [pose[:2]])[0][1]
    best, reasons = None, []
    for dy in cfg["lane_offsets_m"]:
        lane_y = lane - bay.side*dy
        for radius in np.arange(vehicle.min_radius + cfg["radius_margin_m"], cfg["max_radius_m"], 0.3):
            plan = reverse_entry(bay, pose, float(radius), lane_y, vehicle)
            if plan is None:
                continue
            ok, reason = sweep_check(grid, plan, vehicle, cfg, margin) if check_path else (True, "not_checked")
            reasons.append(reason)
            if ok:
                best = plan
                break
        if best:
            break
    report["entry_candidates"] = len(reasons)
    if best is None:
        unobserved = reasons and all(r == "reverse_sweep_unobserved" for r in reasons)
        bay.decision = "pending_unobserved" if unobserved else "reject_entry_sweep"
        report["sweep_reasons"] = sorted(set(reasons)) or ["no_geometric_solution"]
    else:
        bay.decision = "accept"
        report["radius_m"] = round(best.radius, 2)
    bay.detail = report
    return best
