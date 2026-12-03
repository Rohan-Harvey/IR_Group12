# Moving obstacles and stopping: v0.7.4 analysis

Contributor: Yikun Yang (**yikun79**). Testing completed: **3 December 2026**.

Tested source: `LIMO_Autonomous_Parking_v0.7.4.zip` from the group repository.
Archive SHA-256: `18c955f247baf5732373c26ff0b1e782258f9328ffc96e26c8db405b9ec3315f`.
This is new testing of v0.7.4, separate from the v0.7.3 work completed on
1 December 2026. Results from either version must retain their version labels.

## Finding

In the retained single-pass workflow, station 3 was observed from standstill
near world rear-axle position **(14.0372, 8.6452) m**.
The observation lasted **2.578 s**.
There were **2 qualifying entrance-motion updates**,
spanning **0.10 s**, before the vehicle rejected the bay as
`no_feasible_reverse_connection` and resumed searching. Neither the five-update
nor the 0.45 s span condition was satisfied. This run does **not** demonstrate
station 3 being skipped because of a moving obstacle.

The new default exploration workflow did reject **5 survey routes** with
`moving_obstacle_in_sweep`. These are route-rejection events, **not five motion
updates** and not five skipped parking bays. No `confirming_bay` phase or
`moving_obstacle_in_mouth` bay rejection was recorded in that observation window.
The default-mode station-3 entrance observation/count therefore remains
**unverified**, rather than being inferred from the historical-mode test.

## Method and coverage

Environment: Ubuntu 24.04 / WSL2, ROS 2 Jazzy, Gazebo Harmonic. Pedestrians were
enabled by default. Runs were sequential; there were no concurrent simulators.
Two integrated observation runs were performed:

| Run | Command | Recorded endpoint | Coverage |
| --- | --- | --- | --- |
| Default exploration | `bash run_autonomous.sh gui:=false rviz:=false` | 258.313 s | autonomous exploration, stopping/recovery and motion-related route rejections |
| Historical comparison | `bash run_autonomous.sh gui:=false rviz:=false course_mode:=single_pass` | 124.071 s | numbered inspections through station 3 and subsequent departure |

Both launches were intentionally stopped after collecting the observation
evidence. Their `result.json` files correctly say `interrupted` /
`launch_stopped_before_completion`; neither is a completed parking mission or
an overall project pass. Default exploration has no obligation to visit numbered
stations in order. The historical comparison is not a default-mode validation.
The numbered station 3 must not be confused with the launch option `scenario:=S3`.

## Policy changes relevant to this task

| Property | Default `explore` | Historical `single_pass` |
| --- | --- | --- |
| Route selection | live-map observation goals | numbered course inspections |
| Motion test | path footprint expanded by 0.50 m | entrance-local region: x within +/-4 m, y from -8.2 to -2 m |
| Minimum qualifying updates | 3 | 5 |
| Minimum qualifying time span | 0.35 s | 0.45 s |
| Motion history retention | 14 s | 5 s; inspection additionally uses last 4.5 s and updates since observation began |
| Stop/observation logic | speed <=0.035 m/s, at least 2.2 s stopped and fresh scans; localization also gates confirmation | nominal 2.2 s inspection window before decision |

In exploration, motion may have been observed before the stop because recent
history is retained. Its count cannot be described as only updates received
while stationary. A moving cluster must first satisfy the existing tracker
conditions; the above update thresholds are downstream path/entrance criteria.

Code references in the unmodified v0.7.4 archive:
`scripts/parking_mission.py`: `track_motion`, `path_crosses_motion`,
`confirm_exploration_bay`, `inspect_station`;
`scripts/parking_core.py`: `MovingReturns`; `config/parking.json`.

## Station 3 stopping and decision evidence

- Inspection began: **111.722 s** simulation time.
- Stopped CSV sample: **111.800 s**, rear-axle position as above;
  measured forward speed **0.000000 m/s**, requested speed
  **0.0 m/s**, final commanded speed **0.0 m/s**;
  guard status **`commanded_stop`**.
- Decision: **114.300 s**.
- Final pose samples fitting: **50**; straight sweeps clear: **45**.
  These sampling results do not establish a complete, feasible Ackermann reverse
  connection. The recorded rejection reason is authoritative for this run.
- Search resumed at **114.603 s**.

Positions are Gazebo world rear-axle positions. Diagnostic anchors and route
goals in events are in odometry coordinates; they are not interchangeable.
The CSV is sampled, so the stopped sample is not an exact transition timestamp.
The observation interval is measured between logged phase/decision events and
can exceed the configured 2.2 s due to scheduling and decision computation.

Selected log records (shortened only by omitting unrelated fields):

```text
111.722 inspecting: Checking the approach for test scenario 3.
114.300 inspection_motion_diagnostic: station=3, tracking_updates=2, qualifying_span_s=0.10
114.300 inspection: station=3, decision=no_feasible_reverse_connection
114.603 single_pass_search: Mapping and checking bays on the first pass.
```

Exact original records are in `single_pass/Relevant_Events.jsonl`; all run
events are preserved in `single_pass/decisions.jsonl`.

## Default-mode evidence

Motion-related survey route rejections were logged at **197.813, 203.730,
204.199, 208.719 and 245.217 s**, each with `moving_obstacle_in_sweep`.
A nearby sample at **203.800 s** recorded a world rear-axle position of
**(18.7645, 7.7430) m**, measured forward speed approximately zero, and both
requested/final forward commands zero. This is evidence of the planner
holding/rejecting a route, not proof of a dedicated station-3 entrance stop.

The exact qualifying update counts for those survey route rejections were
not logged. The source branch requires at least three qualifying path-history
updates over 0.35 s, but its threshold must not be reported as a measured count.
No pedestrian collision or collision-free overall mission claim is made here.

## Verification and interpretation

- **92 supplied unit tests passed** after restoring the original mission script.
- **6 additional motion-policy boundary tests passed** against the actual
  `path_crosses_motion` implementation: two updates insufficient; three over
  adequate span accepted; insufficient span rejected; four can trigger;
  out-of-path motion ignored; expired history ignored.
- These six tests use synthetic histories. They verify policy behaviour, not
  live sensing, pedestrian identification or full navigation success.
- Only diagnostic event logging was added for the integrated runs; decision
  conditions, world and controller commands were unchanged. The exact patch is
  included. The original mission script was restored afterwards.

Compared with the earlier v0.7.3 single-pass run (4 updates over 1.20 s), this
v0.7.4 single-pass run had 2 updates over 0.10 s and the same rejection reason.
One run per configuration, with differing timing/localization and no controlled
repeatability study, does not establish an improvement or regression rate.

Follow-up: on the agreed final default configuration, obtain a candidate-bay
confirmation near the moving entrance and log the exact path-history count,
span and stopping pose. Check scan delivery/tracking continuity before changing
thresholds. Keep this open coverage item visible in the group report.

## Files

- `Run_Summary.json`: extracted measurements and source run identifiers.
- `explore/` and `single_pass/`: raw CSV, complete events, run result and excerpts.
- `Diagnostic_Logging.patch`: logging-only instrumentation, not applied to main source.
- `test_motion_policy.py`: six supplementary checks; set `LIMO_PROJECT_DIR` to
  the extracted v0.7.4 `parking_lot_sim` folder and run `python3 -B test_motion_policy.py`.
- `Supplied_Tests.txt`, `Motion_Policy_Tests.txt`: verification output.
- `Scenario3_Observation.png`: sampled stopping trajectory and velocity evidence.

The archived source is identified above; the current repository's unpacked
source may differ. Do not apply these version-specific measurements to it
without rechecking the source version.
