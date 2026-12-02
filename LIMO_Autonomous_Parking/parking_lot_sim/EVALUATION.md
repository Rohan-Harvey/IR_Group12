# Evaluation tools (baseline vs proposed)

Owner: Abdirahman Hirsi (proposal section 6: repeatable trial and metric-logging scripts, reference cases, comparison results).

Research question (proposal section 1): does checking both the final parking position and the reverse-entry path lead to more reliable parking-space decisions than checking the final position alone?

## Files

| File | Purpose | Needs ROS? |
|---|---|---|
| `scripts/run_trials.py` | Runs repeated headless scenario trials (default S1-S5 x 10), one folder per trial with `trial.json`, then builds the comparison table. | Yes |
| `scripts/compare_methods.py` | Turns run folders into the baseline vs proposed table: unsafe acceptances, unnecessary rejections, parking completion, contacts, minimum clearance, final pose error, manoeuvre time, particle-filter RMSE. | No |
| `scripts/map_region.py` | Crops a saved map and reports free / occupied / unknown cells, with a figure. | No |
| `tests/test_evaluation_tools.py` | 23 tests on fake runs with known answers. | No |

## How the two methods are compared

Both methods are judged on the same run, map and pose estimate. For every candidate whose final footprint fits, `parking_mission.py` logs a `comparison` event with `final_pose_only: true` and `swept_path` = `accepted` or the reason the reverse-entry path failed.

- **Baseline (final position only)** accepts a scenario's bay if any such candidate lies in that scenario's target zone. It is never driven: unsafe baseline decisions are assessed offline, as the proposal states.
- **Proposed, planner level** accepts if an in-zone candidate's swept path is `accepted`.
- **Proposed, executed** means the car finished `parked` inside the target zone (from `evaluate_run.py`).

Candidate goals are logged in the odom frame and moved into the Gazebo world frame with the start-of-run alignment used by `evaluate_run.py`. Expected answers come from `config/parking_scenarios.json` (S1 ACCEPT, S2-S5 REJECT; S6 is the dynamic extension and is reported but not graded). Only runs that finished `parked` or `failed` and have decision logs and pose alignment are graded.

## Usage

```bash
cd parking_lot_sim
python3 -m unittest tests/test_evaluation_tools.py          # no ROS needed
python3 scripts/run_trials.py --dry-run --trials 2           # print the plan
python3 scripts/run_trials.py --scenarios S1 S5 --trials 3   # Ubuntu 24.04 + ROS 2 Jazzy
python3 scripts/compare_methods.py results/trials_<time>     # rebuild the table
python3 scripts/map_region.py <run-dir> --x X0 X1 --y Y0 Y1  # map cell check
```

Outputs: `per_run.csv`, `summary.csv`, `summary.md` in the trials folder. Check one run by hand against `decisions.jsonl` before quoting numbers.

## Limitations

- The baseline is a logged counterfactual, not a driven manoeuvre.
- Zone matching uses start-of-run alignment plus a 0.5 m margin, so large odometry drift could misplace a candidate.
- Current scenarios are far from the feasibility boundary (see the reference-case analysis); near-boundary cases would test the research question harder.

AI use: these scripts and tests were drafted with Claude (Anthropic). I specified the requirements, reviewed the code, ran the tests and checked outputs against raw run logs.
