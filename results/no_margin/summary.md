# Evaluation (6 runs from 6 start poses)

## Run checklist

| Run | Parked in a valid bay | Within 0.3 m and 5° | On the first pass | No contact | Never stopped for an invalid bay | Every blocked entry rejected |
|---|---|---|---|---|---|---|
| east_end_1 | yes | yes | yes | yes | yes | yes |
| entrance_1 | yes | yes | yes | yes | yes | yes |
| north_east_1 | yes | yes | yes | yes | yes | yes |
| north_middle_1 | yes | yes | yes | yes | yes | yes |
| south_middle_1 | yes | yes | yes | yes | yes | yes |
| south_offset_1 | yes | yes | yes | yes | yes | yes |
| all | 6/6 | 6/6 | 6/6 | 6/6 | 6/6 | 6/6 |

## Bay decisions

For each bay: in how many runs the robot saw it, and in how many of those it passed our check and the final-position-only check at least once, and the robot stopped for it.

| Bay | Case | Should fail on | Seen | Passed ours | Passed final-pose-only | Stopped for |
|---|---|---|---|---|---|---|
| S1 | Bollard at the bay mouth | entry | 2/6 | 0 | 2 | 0 |
| S2 | Gap 2.1 m, narrower than the car | final_pose | 2/6 | 0 | 0 | 0 |
| S3 | Both neighbours angled 35 degrees into the gap | final_pose | 2/6 | 0 | 0 | 0 |
| S4 | Low block (0.45 m) inside the bay | final_pose | 3/6 | 0 | 0 | 0 |
| S5 | Bay only 2.8 m deep (box at the back) | depth | 3/6 | 0 | 0 | 0 |
| S6 | Clear 3.4 m bay | valid | 3/6 | 3 | 3 | 3 |
| N1 | Person walking inside a clear bay | person | 1/6 | 0 | 0 | 0 |
| N2 | Bin in the middle of the bay | final_pose | 2/6 | 0 | 0 | 0 |
| N3 | Pillar beside the bay protruding 2 m into the aisle | entry | 2/6 | 0 | 2 | 0 |
| N4 | Low concrete block (0.3 m) in the aisle just in front of the bay | entry | 3/6 | 0 | 3 | 0 |
| N5 | Gap 2.3 m | final_pose | 3/6 | 0 | 0 | 0 |
| N6 | Clear 3.4 m bay | valid | 3/6 | 3 | 3 | 3 |

Acceptance rate by kind of case (bay checks seen, 95% Wilson interval):

| Kind | Ours accepted | Final-pose-only accepted |
|---|---|---|
| Entry blocked, parked position clear | 0/7 (0%–35%) | 7/7 (65%–100%) |
| Parked position blocked | 0/12 (0%–24%) | 0/12 (0%–24%) |
| Too shallow | 0/3 (0%–56%) | 0/3 (0%–56%) |
| Person in the bay | 0/1 (0%–79%) | 0/1 (0%–79%) |
| Valid bay | 6/6 (61%–100%) | 6/6 (61%–100%) |

| Policy | Unsafe acceptances | Unnecessary rejections |
|---|---|---|
| Final position + reverse path (ours) | 0/23 (0%–14%) | 0/6 (0%–39%) |
| Final position only | 7/23 (16%–51%) | 0/6 (0%–39%) |

## Bay measurement (robot's last estimate against the reference, mean ± sd)

| Bay | Reference width (m) | Measured width (m) | Width error (m) | Centre error along the row (m) |
|---|---|---|---|---|
| S1 | 3.40 | 2.42 ± 0.87 | -0.97 ± 0.87 | -0.06 ± 0.00 |
| S2 | 2.10 | 2.08 ± 0.03 | -0.03 ± 0.03 | -0.03 ± 0.00 |
| S3 | 3.40 | 2.73 ± 0.02 | -0.67 ± 0.02 | 0.03 ± 0.01 |
| S4 | 3.40 | 3.32 ± 0.06 | -0.08 ± 0.06 | 0.24 ± 0.13 |
| S5 | 3.40 | 3.37 ± 0.05 | -0.03 ± 0.05 | -0.00 ± 0.06 |
| S6 | 3.40 | 3.38 ± 0.02 | -0.02 ± 0.02 | 0.02 ± 0.04 |
| N1 | 3.40 | 3.30 ± 0.00 | -0.10 ± 0.00 | 0.03 ± 0.00 |
| N2 | 3.40 | 3.35 ± 0.05 | -0.05 ± 0.05 | -0.00 ± 0.05 |
| N3 | 3.40 | 3.45 ± 0.05 | 0.05 ± 0.05 | 0.04 ± 0.01 |
| N4 | 3.40 | 3.33 ± 0.05 | -0.07 ± 0.05 | 0.02 ± 0.07 |
| N5 | 2.30 | 2.27 ± 0.05 | -0.03 ± 0.05 | 0.01 ± 0.06 |
| N6 | 3.40 | 3.37 ± 0.05 | -0.03 ± 0.05 | 0.03 ± 0.02 |

All bays with straight neighbours: width error -0.11 ± 0.35 m, mean absolute 0.11 m; centre error 0.03 ± 0.10 m, mean absolute 0.07 m.

## Parking (measured from ground truth)

- Bays parked in: N6, S6
- Lateral error (m): 0.05 ± 0.03
- Heading error (deg): 1.3 ± 0.1
- Rear gap to the kerb (m, target 0.30): 0.31 ± 0.00
- Minimum clearance to any obstacle, whole run (m): 0.45 ± 0.02
- Minimum clearance while parking (m): 0.46 ± 0.00
- Manoeuvre time (s): 32.9 ± 0.4

## Localisation (RMSE against ground truth, mean ± sd over runs)

| Estimator | Position (m) | Heading (deg) | Worst position error (m) |
|---|---|---|---|
| SLAM Toolbox | 0.091 ± 0.081 | 0.18 ± 0.15 | 0.19 ± 0.09 |
| Particle filter | 0.116 ± 0.084 | 0.20 ± 0.15 | 0.18 ± 0.10 |
| Wheel odometry | 0.300 ± 0.393 | 2.19 ± 1.03 | 0.57 ± 0.56 |

## People (true pose recorded from the simulator)

- Closest approach of the robot's body to a person while the robot moved (m): 11.56 ± 6.25, minimum 1.98
- Closest approach at any time (m): 11.56 ± 6.25, minimum 1.98; a person reached the stopped robot in 0/6 runs
- Stops for a person: 0 in 0/6 runs

## Per run

| Run | Start | Status | Bay | Passes of a valid bay | Lateral (m) | Heading (°) | Min clearance (m) | Nearest | Re-centred (m) | PF RMSE (m) | Mission (s) | Guard stops while parking | Person, moving (m) | Person, any (m) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| east_end_1 | east_end | parked | N6 | 1 | 0.09 | 1.5 | 0.46 | corner_N3 | +0.24 | 0.106 | 77 | 0 | 1.98 | 1.98 |
| entrance_1 | entrance | parked | S6 | 1 | 0.10 | 1.3 | 0.47 | perimeter_walls | -0.04 | 0.078 | 72 | 0 | 16.58 | 16.58 |
| north_east_1 | north_east | parked | N6 | 1 | 0.01 | 1.2 | 0.41 | corner_N3 | +0.10 | 0.079 | 59 | 0 | 3.69 | 3.69 |
| north_middle_1 | north_middle | parked | N6 | 1 | 0.03 | 1.3 | 0.46 | perimeter_walls | +0.16 | 0.061 | 47 | 0 | 14.11 | 14.11 |
| south_middle_1 | south_middle | parked | S6 | 1 | 0.01 | 1.3 | 0.46 | perimeter_walls | +0.12 | 0.068 | 49 | 0 | 16.49 | 16.49 |
| south_offset_1 | south_offset | parked | S6 | 1 | 0.04 | 1.2 | 0.46 | perimeter_walls | +0.03 | 0.302 | 64 | 0 | 16.53 | 16.53 |
