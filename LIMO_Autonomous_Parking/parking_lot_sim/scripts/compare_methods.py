#!/usr/bin/env python3
"""Baseline vs proposed comparison table from repeated scenario runs (v0.7.4).

Research question (submitted proposal, section 1): does checking both the
final parking position and the reverse-entry path lead to more reliable
parking-space decisions than checking the final position alone?
Measures (proposal section 4): unsafe acceptance, unnecessary rejection,
parking completion, contacts, minimum clearance, final pose error and
manoeuvre time.

How each method's decision is read from one run
-----------------------------------------------
Both methods are judged on the SAME run, map and pose estimate, as the
proposal specifies. parking_mission.py logs a `comparison` event for every
candidate target whose final footprint fits (`final_pose_only: true`), with
`swept_path` = "accepted" or the reason the full manoeuvre was rejected.

* Baseline (final placement only): ACCEPTS the scenario bay if any
  `comparison` candidate lies inside that scenario's target zone.
* Proposed (swept path), planner level: ACCEPTS if any in-zone candidate has
  `swept_path == "accepted"`.
* Proposed, executed: the car actually finished `parked` inside the target
  zone (evaluate_run.py's `matched_reference_zones`).

Candidate goals are logged in the odom frame. They are moved into the Gazebo
world frame with the start-of-run alignment that evaluate_run.py uses, then
matched to the zone from config/parking_scenarios.json, grown by
--zone-margin metres to absorb odometry drift.

Expected answers come from config/parking_scenarios.json: S1 ACCEPT, S2-S5
REJECT. S6 (pedestrian) is WAIT_WHILE_BLOCKED, so it is reported but left out
of the unsafe / unnecessary counts.

Usage
  python3 compare_methods.py <trials-root> [more roots/run dirs ...] [--out DIR]
Each run directory (the one containing result.json) must be identifiable as a
scenario: run_trials.py writes trial.json next to it; otherwise a path part
such as S5 is used, or pass --scenario.
"""
import argparse
import csv
import json
import math
import re
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from evaluate_run import evaluate, origin, pose  # noqa: E402
from parking_core import inverse  # noqa: E402
from patrol_route import Point, transform  # noqa: E402

PROJECT = HERE.parent
GRADED = ("ACCEPT", "REJECT")


def load_cases():
    data = json.loads((PROJECT/"config/parking_scenarios.json").read_text())
    return {case["id"]: case for case in data["cases"]}


def find_runs(paths):
    runs = []
    for path in paths:
        if (path/"result.json").is_file():
            runs.append(path)
        else:
            runs.extend(sorted(p.parent for p in path.rglob("result.json")))
    return list(dict.fromkeys(runs))


def scenario_of(run, override):
    if override:
        return override, {}
    for folder in (run, *run.parents):
        meta = folder/"trial.json"
        if meta.is_file():
            info = json.loads(meta.read_text())
            return info.get("scenario"), info
    for part in reversed(run.parts):
        match = re.fullmatch(r"(?:case_)?(s[1-6])", part, re.IGNORECASE)
        if match:
            return match.group(1).upper(), {}
    return None, {}


def read_events(run):
    path = run/"decisions.jsonl"
    if not path.is_file():
        return []
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def start_alignment(run):
    """First row with both odom and Gazebo poses: (odom pose, world pose)."""
    path = run/"run.csv"
    if not path.is_file():
        return None
    with path.open(newline="") as file:
        for row in csv.DictReader(file):
            if row.get("world_rear_x") and row.get("odom_x"):
                return (pose(row, "odom_x", "odom_y", "odom_heading"),
                        pose(row, "world_rear_x", "world_rear_y", "world_heading"))
    return None


def to_world(goal, alignment):
    odom, world = alignment
    point = Point(goal[0], goal[1], goal[2] if len(goal) > 2 else 0.0, 0)
    return transform(transform(point, inverse(origin(odom))), origin(world))


def manoeuvre_time(run, result):
    """Sim seconds from the first 'executing_parking' sample to the end of a parked run."""
    if result.get("status") != "parked" or not (run/"run.csv").is_file():
        return None
    with (run/"run.csv").open(newline="") as file:
        start = next((float(r["sim_s"]) for r in csv.DictReader(file) if r.get("phase") == "executing_parking"), None)
    end = result.get("sim_s")
    return round(end-start, 2) if start is not None and isinstance(end, (int, float)) else None


def in_zone(point, zone, margin):
    x0, y0, x1, y1 = zone
    return x0-margin <= point.x <= x1+margin and y0-margin <= point.y <= y1+margin


def analyse(run, case, margin):
    result = json.loads((run/"result.json").read_text())
    events = read_events(run)
    alignment = start_alignment(run)
    comparisons = [e for e in events if e.get("event") == "comparison" and e.get("final_pose_only")]
    zone_hits = []
    if alignment:
        for event in comparisons:
            goal = event.get("goal")
            if isinstance(goal, list) and len(goal) >= 2 and in_zone(to_world(goal, alignment),
                                                                     case["target_zone_xyxy_m"], margin):
                zone_hits.append(event)
    sweep_ok = [e for e in zone_hits if e.get("swept_path") == "accepted"]
    sweep_rejects = sorted({str(e.get("swept_path")) for e in zone_hits if e.get("swept_path") != "accepted"})

    try:
        report = evaluate(run, PROJECT)
        eval_error = ""
    except Exception as error:   # keep going; one bad recording must not hide the rest
        report, eval_error = {}, f"{type(error).__name__}: {error}"
    nav = report.get("navigation_localization") or {}
    complete = result.get("status") in ("parked", "failed")
    gradeable = complete and alignment is not None and (run/"decisions.jsonl").is_file() and not eval_error
    parked = result.get("status") == "parked"
    parked_in_zone = parked and case["id"] in (report.get("matched_reference_zones") or [])

    return {
        "run": str(run),
        "status": result.get("status"),
        "reason": result.get("reason"),
        "complete": complete,
        "gradeable": gradeable,
        "comparison_events": len(comparisons),
        "in_zone_candidates": len(zone_hits),
        "baseline_accepts": bool(zone_hits),
        "proposed_planner_accepts": bool(sweep_ok),
        "proposed_parked_in_zone": parked_in_zone,
        "parked_elsewhere": parked and not parked_in_zone,
        "swept_rejection_reasons": ";".join(sweep_rejects),
        "min_static_clearance_m": report.get("sampled_static_clearance_m"),
        "chassis_contact": report.get("reported_chassis_contact"),
        "final_position_error_m": report.get("world_position_error_m"),
        "final_heading_error_deg": report.get("world_heading_error_deg"),
        "pf_position_rmse_m": nav.get("position_rmse_m"),
        "pf_heading_rmse_deg": nav.get("heading_rmse_deg"),
        "manoeuvre_time_s": manoeuvre_time(run, result),
        "sim_s": result.get("sim_s"),
        "evaluate_error": eval_error,
    }


def mean(values):
    values = [v for v in values if isinstance(v, (int, float)) and math.isfinite(v)]
    return (statistics.mean(values), statistics.stdev(values) if len(values) > 1 else 0.0, len(values)) \
        if values else (None, None, 0)


def fmt(stat, unit="", digits=2):
    m, sd, n = stat
    return "n/a" if m is None else f"{m:.{digits}f} ± {sd:.{digits}f}{unit} (n={n})"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("paths", type=Path, nargs="+", help="trial roots or run directories")
    ap.add_argument("--scenario", choices=["S1", "S2", "S3", "S4", "S5", "S6"],
                    help="force the scenario for every run given")
    ap.add_argument("--zone-margin", type=float, default=0.5,
                    help="metres added around each target zone for odometry drift (default 0.5)")
    ap.add_argument("--out", type=Path, help="folder for per_run.csv, summary.csv, summary.md "
                                             "(default: first path)")
    a = ap.parse_args()

    cases = load_cases()
    runs = find_runs(a.paths)
    if not runs:
        raise SystemExit("No run directories (with result.json) found.")

    rows, skipped = [], []
    for run in runs:
        scenario, meta = scenario_of(run, a.scenario)
        if scenario not in cases:
            skipped.append(f"{run}: unknown scenario (use run_trials.py, an S1..S6 folder, or --scenario)")
            continue
        row = {"scenario": scenario, "expected": cases[scenario]["expected"],
               "trial": meta.get("trial"), "seed": meta.get("seed"), **analyse(run, cases[scenario], a.zone_margin)}
        rows.append(row)

    out = a.out or (a.paths[0] if a.paths[0].is_dir() else Path.cwd())
    out.mkdir(parents=True, exist_ok=True)
    with (out/"per_run.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]) if rows else ["scenario"])
        writer.writeheader()
        writer.writerows(rows)

    def decide(row, method):
        return {"baseline": row["baseline_accepts"],
                "proposed_planner": row["proposed_planner_accepts"],
                "proposed_executed": row["proposed_parked_in_zone"]}[method]

    methods = ("baseline", "proposed_planner", "proposed_executed")
    summary = []
    for scenario in sorted({r["scenario"] for r in rows}):
        group = [r for r in rows if r["scenario"] == scenario]
        done = [r for r in group if r["gradeable"]]
        expected = cases[scenario]["expected"]
        for method in methods:
            accepts = sum(decide(r, method) for r in done)
            unsafe = accepts if expected == "REJECT" else None
            unnecessary = len(done)-accepts if expected == "ACCEPT" else None
            summary.append({"scenario": scenario, "name": cases[scenario]["name"], "expected": expected,
                            "method": method, "runs": len(group), "complete_runs": len(done),
                            "accepted": accepts, "rejected": len(done)-accepts,
                            "unsafe_acceptances": unsafe, "unnecessary_rejections": unnecessary})
    with (out/"summary.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(summary[0]) if summary else ["scenario"])
        writer.writeheader()
        writer.writerows(summary)

    lines = ["# Baseline vs proposed: parking-space assessment", "",
             f"Runs analysed: {len(rows)} ({sum(r['complete'] for r in rows)} complete). "
             f"Zone margin {a.zone_margin} m. Rates use completed runs with decision logs, pose alignment and a successful evaluation.", "",
             "| Scenario | Expected | Method | Graded runs | Accepted | Unsafe acceptances | Unnecessary rejections |",
             "|---|---|---|---|---|---|---|"]
    for s in summary:
        u = "-" if s["unsafe_acceptances"] is None else s["unsafe_acceptances"]
        n = "-" if s["unnecessary_rejections"] is None else s["unnecessary_rejections"]
        lines.append(f"| {s['scenario']} {s['name']} | {s['expected']} | {s['method']} | "
                     f"{s['complete_runs']}/{s['runs']} | {s['accepted']} | {u} | {n} |")

    lines += ["", "## Totals over graded scenarios (S1 ACCEPT, S2-S5 REJECT)", "",
              "| Method | Unsafe acceptance rate | Unnecessary rejection rate |", "|---|---|---|"]
    for method in methods:
        rej = [s for s in summary if s["method"] == method and s["expected"] == "REJECT"]
        acc = [s for s in summary if s["method"] == method and s["expected"] == "ACCEPT"]
        rn, ru = sum(s["complete_runs"] for s in rej), sum(s["unsafe_acceptances"] for s in rej)
        an, au = sum(s["complete_runs"] for s in acc), sum(s["unnecessary_rejections"] for s in acc)
        lines.append(f"| {method} | {ru}/{rn}" + (f" ({100*ru/rn:.0f}%)" if rn else "") +
                     f" | {au}/{an}" + (f" ({100*au/an:.0f}%)" if an else "") + " |")

    lines += ["", "## Proposed system execution (graded runs)", "",
              "| Scenario | Parked in zone | Parked elsewhere | Contact | Min static clearance (m) | "
              "Final position error (m) | Final heading error (deg) | Manoeuvre time (s) | PF position RMSE (m) |",
              "|---|---|---|---|---|---|---|---|---|"]
    for scenario in sorted({r["scenario"] for r in rows}):
        done = [r for r in rows if r["scenario"] == scenario and r["gradeable"]]
        lines.append(f"| {scenario} | {sum(r['proposed_parked_in_zone'] for r in done)} | "
                     f"{sum(r['parked_elsewhere'] for r in done)} | {sum(bool(r['chassis_contact']) for r in done)} | "
                     f"{fmt(mean(r['min_static_clearance_m'] for r in done))} | "
                     f"{fmt(mean(r['final_position_error_m'] for r in done if r['proposed_parked_in_zone']))} | "
                     f"{fmt(mean(r['final_heading_error_deg'] for r in done if r['proposed_parked_in_zone']), digits=1)} | "
                     f"{fmt(mean(r['manoeuvre_time_s'] for r in done), digits=1)} | "
                     f"{fmt(mean(r['pf_position_rmse_m'] for r in done), digits=3)} |")

    problems = [f"{r['run']}: evaluate_run failed ({r['evaluate_error']})" for r in rows if r["evaluate_error"]]
    problems += [f"{r['run']}: missing decision log or Gazebo/odom alignment"
                 for r in rows if r["complete"] and not r["gradeable"] and not r["evaluate_error"]]
    if skipped or problems:
        lines += ["", "## Warnings", ""] + [f"- {p}" for p in skipped+problems]
    lines += ["", "Method definitions are in the header of compare_methods.py. "
              "Check one run by hand against decisions.jsonl before quoting these numbers."]

    (out/"summary.md").write_text("\n".join(lines)+"\n")
    print("\n".join(lines))
    print(f"\nWrote {out/'per_run.csv'}, {out/'summary.csv'}, {out/'summary.md'}")


if __name__ == "__main__":
    main()
