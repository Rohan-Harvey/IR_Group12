#!/usr/bin/env python3
"""Run repeated headless parking trials per scenario, then build the comparison table.

Proposal section 4: compare with a final-placement-only baseline using matched
maps, scenes and starting conditions across repeated trials. Defaults to
S1-S5 x 10 trials; change with --scenarios and --trials. Each trial launches
`run_autonomous.sh scenario:=Sx gui:=false rviz:=false`, waits for the mission
to write result.json (or for --timeout), stops the launch cleanly with Ctrl+C,
and moves on. Every trial gets its own folder with a trial.json describing it:

  <out>/S5/trial_03/trial.json
  <out>/S5/trial_03/<timestamp>/result.json, decisions.jsonl, run.csv, parking_map.pgm ...

"Controlled noise" is an optional start-pose offset given to the localiser
(launch args localization_offset_x/y/yaw), drawn from a seeded normal
distribution so every run is reproducible. Default is no offset.

Run inside Ubuntu 24.04 with ROS 2 Jazzy, from parking_lot_sim:
  python3 scripts/run_trials.py --trials 10
  python3 scripts/run_trials.py --scenarios S1 S5 --trials 3 --offset-sd 0.10 0.10 0.03
  python3 scripts/run_trials.py --dry-run          # print the commands only
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent


def newest_result(folder):
    results = sorted(folder.rglob("result.json"), key=lambda p: p.stat().st_mtime)
    return results[-1] if results else None


def stop(process, grace):
    """Ctrl+C the whole launch group so the mission writes its files, then escalate."""
    for sig, wait in ((signal.SIGINT, grace), (signal.SIGTERM, 10), (signal.SIGKILL, 5)):
        if process.poll() is not None:
            return
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            return
        try:
            process.wait(timeout=wait)
        except subprocess.TimeoutExpired:
            continue


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenarios", nargs="+", default=["S1", "S2", "S3", "S4", "S5"],
                    choices=["S1", "S2", "S3", "S4", "S5", "S6"])
    ap.add_argument("--trials", type=int, default=10, help="trials per scenario (default 10)")
    ap.add_argument("--seed", type=int, default=2026, help="seed for start-pose offsets")
    ap.add_argument("--offset-sd", type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=("X_M", "Y_M", "YAW_RAD"),
                    help="SD of localiser start offset (default 0 0 0 = none)")
    ap.add_argument("--pedestrians", choices=["auto", "true", "false"], default="auto",
                    help="auto = only in S6, static scenes elsewhere (proposal MVP)")
    ap.add_argument("--timeout", type=float, default=900, help="wall-clock seconds per trial (default 900)")
    ap.add_argument("--out", type=Path, help="output root (default results/trials_<time>)")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--no-report", action="store_true", help="skip compare_methods.py at the end")
    a = ap.parse_args()

    out = (a.out or PROJECT/"results"/f"trials_{datetime.now():%Y%m%d_%H%M%S}").resolve()
    rng = np.random.default_rng(a.seed)
    plan = []
    for scenario in a.scenarios:
        for trial in range(1, a.trials+1):
            offset = rng.normal(0.0, a.offset_sd) if any(a.offset_sd) else np.zeros(3)
            plan.append((scenario, trial, [round(float(v), 4) for v in offset]))

    if not a.dry_run and not Path("/opt/ros/jazzy/setup.bash").is_file():
        sys.exit("ROS 2 Jazzy was not found at /opt/ros/jazzy. Trials need Ubuntu 24.04 with ROS 2 Jazzy "
                 "and Gazebo Harmonic. Use --dry-run to check the plan on this machine.")

    print(f"{len(plan)} trials -> {out}")
    for index, (scenario, trial, offset) in enumerate(plan, 1):
        folder = out/scenario/f"trial_{trial:02d}"
        peds = a.pedestrians if a.pedestrians != "auto" else ("true" if scenario == "S6" else "false")
        cmd = ["bash", str(PROJECT/"run_autonomous.sh"), f"scenario:={scenario}", "gui:=false", "rviz:=false",
               f"pedestrians:={peds}", f"output_root:={folder}",
               f"localization_offset_x:={offset[0]}", f"localization_offset_y:={offset[1]}",
               f"localization_offset_yaw:={offset[2]}"]
        print(f"[{index}/{len(plan)}] {scenario} trial {trial}: {' '.join(cmd[2:])}", flush=True)
        if a.dry_run:
            continue
        if newest_result(folder):
            print("  already has a result, skipping (delete the folder to rerun)")
            continue
        folder.mkdir(parents=True, exist_ok=True)
        meta = {"scenario": scenario, "trial": trial, "seed": a.seed, "localization_offset": offset,
                "pedestrians": peds, "command": cmd, "started": datetime.now().isoformat(timespec="seconds")}
        (folder/"trial.json").write_text(json.dumps(meta, indent=2)+"\n")
        log = (folder/"launch.log").open("w")
        start = time.monotonic()
        process = subprocess.Popen(cmd, cwd=PROJECT, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        outcome = "timeout"
        try:
            while time.monotonic()-start < a.timeout:
                if newest_result(folder):
                    outcome = "result_written"
                    time.sleep(3)          # let the last log lines flush
                    break
                if process.poll() is not None:
                    outcome = f"launch_exited_{process.returncode}"
                    break
                time.sleep(2)
        except KeyboardInterrupt:
            stop(process, 20)
            log.close()
            sys.exit("Stopped by user. Completed trials are kept; rerun to continue.")
        stop(process, 20)
        log.close()
        result = newest_result(folder)
        status = json.loads(result.read_text()).get("status") if result else None
        meta.update(outcome=outcome, status=status, wall_s=round(time.monotonic()-start, 1))
        (folder/"trial.json").write_text(json.dumps(meta, indent=2)+"\n")
        print(f"  {outcome}, status={status}, {meta['wall_s']} s", flush=True)

    if a.dry_run or a.no_report:
        return
    if not newest_result(out):
        sys.exit(f"No trial produced result.json, so there is nothing to compare. "
                 f"Check launch.log inside each trial folder under {out}.")
    subprocess.run([sys.executable, str(HERE/"compare_methods.py"), str(out)], cwd=PROJECT)


if __name__ == "__main__":
    main()
