# SLAM-Based Autonomous Reverse Parking (Intelligent Robotics, Group 12)

A car-sized Ackermann LIMO robot drives into an unmarked car park it has never seen. It maps the car park as it goes, checks each gap between parked cars, and reverse-parks in the first gap where both the final parked position and the reverse path into it are clear. A person walking back and forth inside one bay makes the scene dynamic: that bay is free of cars but must not be chosen.

Built with ROS 2 Jazzy, Gazebo Harmonic, SLAM Toolbox and RViz2.

## Research question

Does checking the reverse-entry path as well as the final parked position give safer bay decisions than checking the final position alone? Every bay decision is logged twice: the robot's decision, and what a final-position-only check (`final_pose_only`) would have decided.

## Install

Ubuntu 24.04 (native or WSL 2) with ROS 2 Jazzy:

```bash
sudo apt update
sudo apt install ros-jazzy-ros-gz ros-jazzy-slam-toolbox ros-jazzy-rviz2 \
  ros-jazzy-robot-state-publisher python3-numpy python3-scipy python3-matplotlib
```

`bash check_setup.sh` lists any missing package with the line to install it. The run scripts call it first.

## Run

```bash
cd IR_Group12-main
bash run_autonomous.sh
```

This opens Gazebo and RViz and starts the mission. Headless: `bash run_autonomous.sh gui:=false rviz:=false`.
The robot starts outside the entrance. To start somewhere else, give a world pose: `bash run_autonomous.sh x:=18.0 y:=6.647 yaw:=3.1416` (the start poses used in testing are listed in `evaluation/reference.json`).
Each run writes to `results/<date_time>/` (or `log_dir:=<folder>`):

- `run.csv`: the SLAM, particle-filter and odometry poses every 0.2 s, plus the mission state
- `result.json`: the final status, position and heading error, rear gap, number of stops for people, and every bay's decision with the reasons

Other options: `world:=parking_lot_mixed` runs the second car park (valid bays in the middle of the rows, two people crossing the aisles), and `policy:=final_pose` makes the robot act on the final-position-only check instead of ours, to see what that baseline actually does when it drives.

The robot finishes `parked` when its estimated pose is within 0.3 m and 5° of the bay goal, otherwise `failed` with a reason. Press Ctrl+C to close.

## How it works

```
LiDAR + odometry -> SLAM Toolbox (map, pose) -> particle filter (pose)
                 -> bay detection -> bay assessment -> reverse plan -> path tracking
                 -> safety guard + people handling -> /cmd_vel
```

| State | What the robot does |
| --- | --- |
| waiting | Waits for odometry, the first map and the first scan |
| exploring | Follows the aisle centre, detects gaps in the rows on both sides and assesses them every second |
| stopping | Stops at a bay that passed 3 of its last 4 checks (including the latest) and re-checks it at standstill |
| parking | Drives the planned path: forward past the bay, re-measures the bay's centre from there (both neighbours are now in view), then reverses in on one arc and a straight |
| verifying | Compares the final pose with the bay goal |
| parked / failed | Stops and writes `result.json` |

Each bay's position is the median of its last five measurements, so one poor view cannot move it. If a bay becomes occupied while the robot is about to reverse in, it abandons that bay and keeps exploring.

RViz shows each bay the robot has measured as an outline: red when rejected, green when accepted or parked, grey while undecided. Outlines fade 10 s after the last check, so the display shows what the robot is judging now.

## Code map

| File | Contents |
| --- | --- |
| `parking_system/particle_filter.py` | Our particle filter: odometry motion model with noise, likelihood-field LiDAR model, systematic resampling, pose mean and covariance |
| `parking_system/particle_filter_node.py` | Runs the filter on the SLAM map and publishes the pose estimate and particles |
| `parking_system/grid.py` | Our log-odds occupancy grid for the two low LiDARs, and the combined obstacle map used for bay checks |
| `parking_system/bays.py` | Bay detection, final-position check, swept-path check of the reverse entry, the baseline decision, and the option to skip the path check (`policy:=final_pose`) |
| `parking_system/control.py` | Aisle following, pure-pursuit path tracking, stopping-distance guard, clustering of moving returns |
| `parking_system/mission.py` | The state machine, people handling, uncertainty margin, logging |
| `parking_system/geometry.py` | Pose maths (compose, inverse, frame changes) and the vehicle footprint |
| `parking_system/ros_io.py` | Conversions between ROS messages and the plain types above |
| `config/parking.json` | Every tuning value: vehicle size, speeds, margins, filter noise, tolerances |
| `config/slam.yaml` | SLAM Toolbox settings |
| `config/bridge.yaml` | Gazebo to ROS topics |
| `models/parking_lot.sdf` | The main car park: walls, kerbs, parked cars, the test-case objects, and the person in bay N1 (on a spring joint, so it walks back and forth 1.3 m with no extra code) |
| `models/parking_lot_mixed.sdf` | The second car park, with valid bays among invalid ones and two people crossing the aisles |
| `models/car/` | One parked car; the world places it 58 times and only changes its colour |
| `models/limo/` | The robot: `model.sdf` for Gazebo (spawned at the start pose), `robot.urdf` for RViz, meshes |
| `evaluation/layouts/` | The two car parks as lists of bays, objects, people and start poses |
| `evaluation/make_world.py` | Builds a world file and its reference labels from a layout: `python3 evaluation/make_world.py parking_lot_mixed` |
| `evaluation/reference*.json` | Labels, start poses and people of each world (written by `make_world.py`) |
| `evaluation/run_trials.sh`, `record_truth.py`, `analyse.py` | Trial runner, ground-truth recorder (robot and people), analysis |
| `evaluation/sweep.py` | Offline parameter sweep of the bay check, and the check of each label against the true geometry |
| `tests/` | Unit tests |
| `parking.launch.py`, `run_autonomous.sh` | Start everything |
| `check_setup.sh` | Lists missing dependencies |

## What we implemented and what we used

| Part | Ours or existing |
| --- | --- |
| Particle filter localisation (taught algorithm, S4) | Ours |
| Log-odds occupancy mapping of the low LiDARs (S5) | Ours |
| Bay detection and assessment, reverse path planning, swept-path check | Ours |
| Path tracking, safety guard, people detection and response, state machine | Ours |
| SLAM (map and pose) | SLAM Toolbox package |
| Simulation, sensors, Ackermann drive | Gazebo Harmonic plugins |

## Localisation

The particle filter uses wheel odometry to predict and the roof LiDAR to correct, against the latest SLAM map. Motion noise grows with distance and turning (`pf` in `config/parking.json`). LiDAR returns are scored with a likelihood field built from the map. The filter is used for parking only when its spread is small and it agrees with SLAM; otherwise the robot stops.

The decision margins grow with localisation uncertainty: the extra margin is 2σ, where σ combines the filter's spread, the filter–SLAM disagreement and the map resolution, capped at 0.3 m. Behind the parked car only this extra margin is added, not the side or swept-path margins, because the 0.3 m rear clearance is already built into the goal.

## People

People are roof-LiDAR returns in space that the SLAM map says is free and that are at least 0.35 m from any mapped obstacle, grouped into clusters of 3 or more points. The robot:

- slows to 0.3 m/s when a person is within 6 m ahead and 1.5 m to either side of its path
- stops when a person is within its stopping distance plus 1 m and 1.2 m to either side
- stops while parking if anyone is within 1 m of the car
- moves again 1 s after the path clears, ramping speed up at 0.6 m/s²

If the car is held while parking for more than 5 s (the stopping guard or the rear kerb check keeps it at zero speed when no person is in the way, or it is commanded to move but does not), the run ends as `failed` with reason `held` or `stalled`. Our check should never let this happen; the baseline policy (`policy:=final_pose`) does.

Aisle following ignores scan points near detected people, and it turns at the end of an aisle only when what is ahead spans the car's own width, so a person standing in the aisle is not mistaken for the end wall. Pedestrians in the simulation follow a fixed path and do not react to the robot, so one can walk into the robot after it has stopped; the analysis reports the closest approach while the robot was moving separately from the closest approach at any time.

## Ground truth

The robot model in Gazebo publishes its true pose on the Gazebo topic `/evaluation/ground_truth`. The robot's launch does not bridge that topic and no robot code reads it. Only `evaluation/run_trials.sh` bridges it, to score finished runs.

## Test layout

Twelve bays, each a separate case, labelled in `evaluation/reference.json` from the world geometry before testing. The robot drives east past the south row, turns, and drives west past the north row. Two bays are valid, the last one on each row (S6 and N6), so the robot parks in whichever row it meets first and every invalid bay on that row comes before the valid one.

| Bay | Case | Should fail on | Why |
| --- | --- | --- | --- |
| S1 | Bollard at the bay mouth | Entry | Parked position is clear, but the bollard is in the reverse path |
| S2 | Gap 2.1 m | Parked position | Narrower than the 2.12 m car |
| S3 | Both neighbours angled 35° into the gap | Parked position | Neighbours overlap the parked position |
| S4 | Low block (0.45 m) inside the bay | Parked position | Only the low LiDARs can see it |
| S5 | Bay only 2.8 m deep (box at the back) | Depth | Needs 3.3 m: car length plus 0.3 m rear clearance |
| S6 | Clear 3.4 m bay | **Valid** | 3.4 m wide, 3.6 m deep to the kerb, nothing in the way |
| N1 | Person walking inside a clear bay | Person | Occupied |
| N2 | Bin in the middle of the bay | Parked position | Occupied |
| N3 | Pillar beside the bay, 2 m into the aisle | Entry | Parked position is clear, but the reverse arc swings through the pillar |
| N4 | Low block (0.3 m) in the aisle in front of the bay | Entry | Parked position is clear, but the block is in the reverse path; only the low LiDARs see it |
| N5 | Gap 2.3 m | Parked position | Fits, but not with the 0.15 m side margins |
| N6 | Clear 3.4 m bay | **Valid** | 3.4 m wide, 3.6 m deep to the kerb, nothing in the way |

S1, N3 and N4 are the cases that separate the two checks: a final-position-only check passes them, a path check should not.

Six start poses (also in `reference.json`) make the robot meet the cases in different orders and exercise different parts of the code:

| Start | Where | What it exercises |
| --- | --- | --- |
| `entrance` | Outside the car park | Entering from outside; all six south cases, parks in S6 |
| `south_offset` | South aisle, 1 m off centre, turned 11° | Finding the aisle direction and centring from a bad start |
| `south_middle` | Middle of the south aisle | Starting beside parked cars, with S1–S3 behind it; S4–S6 ahead |
| `east_end` | East end, facing north | Starting in the turn area with no aisle to follow yet; all six north cases, parks in N6 |
| `north_east` | East end of the north aisle | Starting beside the person in N1; north cases, parks in N6 |
| `north_middle` | North aisle between N3 and N4, 0.65 m off centre, facing west | Meets N4 (low block in front of the bay) first, then N5 and N6 |

The labels are checked independently of the robot: `evaluation/sweep.py` places the car at each bay's goal and drives the robot's own reverse plans over the true collision geometry of the world file. A bay labelled entry-blocked must have a clear parked position but no entry that keeps the fixed 0.10 m clearance; a valid bay must have one. A unit test runs this check.

### Second car park

`evaluation/layouts/parking_lot_mixed.json` (world `parking_lot_mixed`) puts the valid bays in the middle of each row (S3, S5, N3, N5), with a pillar (S1), a bollard (S4) and a low aisle block (N1) as entry cases, and two people crossing the aisles back and forth (about 1 m/s at the fastest). It tests that the robot stops at the first good bay rather than the last one, and that it waits for people crossing its path. Three start poses: `entrance`, `east_end` and `north_east`.

## Tests

```bash
python3 -m unittest discover -s tests -v
```

58 tests, one file per part of the system, no simulator needed (about a second):

| File | What it checks |
| --- | --- |
| `test_geometry.py` | Pose maths, frame changes, turning radius, footprint measured from the rear axle |
| `test_mapping.py` | Log-odds beam update (free before the hit, hit wins, invalid beams ignored, bounded), obstacle map rays, unknown space, low-LiDAR obstacles, people candidates |
| `test_localisation.py` | Resampling, heading average across ±180°, odometry in the robot frame, particles start in free space, prediction, convergence on a synthetic room |
| `test_bays.py` | Bay decisions on synthetic car parks (clear, bollard, narrow, no side margin, block, shallow), the localisation margin does not push either check into the kerb, a bay is committed after 3 passes in its last 4 checks, a stray estimate does not move a tracked bay, bay detection finds the gap's centre and width and needs cars on both sides, the reverse plan ends at the goal and respects the turning radius |
| `test_control.py` | Stopping guard ahead and behind and when turning, people clustering, reverse path tracking, aisle centring |
| `test_project.py` | Ground truth kept away from the robot; labels and tolerances match the robot's configuration; the world matches the labels (gap widths, which parked positions are blocked, the shallow bay's depth, the reverse entry blocked exactly where the label says when the robot's plans are driven over the true geometry, the person inside N1); every start pose is clear; and the analysis itself (confidence intervals, matching a detected bay to its case, clearance against the world geometry) |
| `test_ros.py` | The mission and particle-filter nodes start, report `waiting`, and shut down cleanly (needs a sourced ROS 2; skipped otherwise) |

`tests/common.py` builds the synthetic car parks the bay tests use. The world tests read the obstacle shapes from the world file through `evaluation/analyse.py`.

## Evaluation

```bash
bash evaluation/run_trials.sh 3
```

Runs the full mission 3 times from each start pose, headless, then writes `results/trials/summary.md`, `trajectory.png` (path and error over time for one run) and `start_poses.png`. Finished runs are kept, so an interrupted batch can be restarted. For each run, `evaluation/record_truth.py` records the robot's true pose from Gazebo; nothing in the robot reads it. `evaluation/analyse.py` then reports:

- **Run checklist:** for every run, whether it parked in the valid bay, within 0.3 m and 5° (ground truth), on the first pass, without contact, never stopped for an invalid bay, and rejected every blocked entry.
- **Bay decisions:** for each bay, in how many runs the robot saw it and in how many it passed our check and the final-position-only check at least once (both are logged on every check), grouped by the kind of case, with 95% Wilson intervals. Unsafe acceptance: an invalid bay passed. Unnecessary rejection: a valid bay seen but never passed.
- **Bay measurement:** each bay's measured width and centre against the reference, which shows how accurately the robot sees the gaps it judges.
- **Parking:** lateral and heading error, rear gap to the kerb, minimum clearance to any obstacle over the run and while parking, manoeuvre time. All from ground truth against the world geometry.
- **Localisation:** position and heading RMSE of SLAM Toolbox, the particle filter and wheel odometry against ground truth.

- **People:** the closest the robot's body came to a person while the robot was moving and at any time (their true pose is recorded from Gazebo too), and how often it stopped for one.

Extra launch arguments after the output folder are passed to every run; `WORLD=` picks the world and `STARTS=` limits the start poses. Every result in the paper comes from these commands:

```bash
bash evaluation/run_trials.sh 3 results/trials
STARTS="entrance east_end north_middle" bash evaluation/run_trials.sh 2 results/baseline policy:=final_pose
WORLD=parking_lot_mixed bash evaluation/run_trials.sh 3 results/mixed
bash evaluation/run_trials.sh 1 results/no_margin max_extra_margin:=0.0
python3 evaluation/sweep.py
```

The last one needs no simulator (about four minutes). It takes the robot's own bay check and runs it on synthetic car parks while changing one thing at a time (gap width, angle of the neighbouring car, how far a pillar sticks into the aisle, aisle width, uncertainty margin), and compares each decision with what the true geometry allows. It writes `results/sweep/sweep.png` and `summary.md`, including the label check of the main car park.

## Results

Every result folder holds the runs, `summary.md` and the plots.

- `results/trials/` (18 runs, 3 from each start): every run parked in a valid bay on its first pass, within tolerance and without contact (9 in S6, 9 in N6; 0.05 ± 0.04 m lateral, 1.3 ± 0.3° heading, 0.30 m rear gap). The final-position-only check accepted the entry-blocked bays 20 of the 21 times they were seen; ours never did (0/71 invalid bay checks) and accepted every valid bay (18/18). Particle filter 0.11 m RMSE, SLAM 0.10 m, wheel odometry 0.31 m.
- `results/baseline/` (6 runs, final-position-only check driving the robot): it committed to an entry-blocked bay in 4 runs (S1 from the entrance, N3 from the east end) and never parked there; the kerb check or the guard held it 0.28 m from the bollard or 0.14 m from the pillar until the 5 s rule ended the run. From `north_middle` it accepted N4 after it had already passed it, and parked in N6.
- `results/mixed/` (9 runs in the second car park): parked in the first valid bay of its row in 7 runs (S3, N3), no invalid bay accepted (0/13), every valid bay seen accepted (7/7), 212 stops for the crossing pedestrians, closest approach while moving 0.33 m. Two runs from the entrance failed: the robot came in 0.6 m off the aisle centre, the guard stopped it about 0.5 m from the pillar of S1 and exploration has no recovery, so it waited until the timeout. A pedestrian walked into the stopped robot in 7 runs; the pedestrians do not react to the robot.
- `results/no_margin/` (6 runs with the uncertainty margin off): parking unchanged and no invalid bay accepted (0/23); on an earlier layout the same ablation once accepted the pillar bay (1/40).
- `results/sweep/`: the final-position-only check accepts pillars and narrow aisles with no contact-free entry; ours follows the true limit with a little caution (rejects 2.5–2.6 m gaps, a 4.5 m aisle and a 1.75 m pillar that are just possible). The angled neighbour never separates the two checks: it blocks the parked position first.

## If the view stutters

The robot software is not affected by how smoothly Gazebo and RViz draw; the simulation clock keeps running. If the windows stutter (common under WSL):

- Run without the Gazebo window and watch in RViz: `bash run_autonomous.sh gui:=false`
- Force CPU rendering: `LIBGL_ALWAYS_SOFTWARE=1 bash run_autonomous.sh`
- Close other heavy programs and keep the laptop plugged in

RViz draws in the `odom` frame, so the car and scans keep moving smoothly even when SLAM is briefly slow to update the map.

## Limitations

- The planner uses a single reverse arc. A bay like N3 might be reachable with a multi-point turn, which it does not attempt.
- The robot does not go back to look again at space it has not seen enough of; it treats it as unsafe.
- Any new object on the floor that SLAM has not yet mapped is treated as a person.
- The simulated people are simple bodies on spring joints, not animated walkers: Gazebo's walking animation made the view stutter on our laptops. They follow a fixed path and do not react to the robot, and the robot does not predict where they will walk.
- Exploration has no recovery when the stopping guard blocks it, and aisle centring looks only 4.5 m ahead, so a pillar sticking far into the aisle just after the entrance can stop it for good.
- Two generated car parks; the offline sweep uses ideal perception. Contact is judged from ground-truth pose against the world geometry, not by a contact sensor.
