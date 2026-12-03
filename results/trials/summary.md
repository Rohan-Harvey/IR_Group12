# Evaluation (18 runs from 6 start poses)

## Run checklist

| Run | Parked in a valid bay | Within 0.3 m and 5° | On the first pass | No contact | Never stopped for an invalid bay | Every blocked entry rejected |
|---|---|---|---|---|---|---|
| east_end_1 | yes | yes | yes | yes | yes | yes |
| east_end_2 | yes | yes | yes | yes | yes | yes |
| east_end_3 | yes | yes | yes | yes | yes | yes |
| entrance_1 | yes | yes | yes | yes | yes | yes |
| entrance_2 | yes | yes | yes | yes | yes | yes |
| entrance_3 | yes | yes | yes | yes | yes | yes |
| north_east_1 | yes | yes | yes | yes | yes | yes |
| north_east_2 | yes | yes | yes | yes | yes | yes |
| north_east_3 | yes | yes | yes | yes | yes | yes |
| north_middle_1 | yes | yes | yes | yes | yes | yes |
| north_middle_2 | yes | yes | yes | yes | yes | yes |
| north_middle_3 | yes | yes | yes | yes | yes | yes |
| south_middle_1 | yes | yes | yes | yes | yes | yes |
| south_middle_2 | yes | yes | yes | yes | yes | yes |
| south_middle_3 | yes | yes | yes | yes | yes | yes |
| south_offset_1 | yes | yes | yes | yes | yes | yes |
| south_offset_2 | yes | yes | yes | yes | yes | yes |
| south_offset_3 | yes | yes | yes | yes | yes | yes |
| all | 18/18 | 18/18 | 18/18 | 18/18 | 18/18 | 18/18 |

## Bay decisions

For each bay: in how many runs the robot saw it, and in how many of those it passed our check and the final-position-only check at least once, and the robot stopped for it.

| Bay | Case | Should fail on | Seen | Passed ours | Passed final-pose-only | Stopped for |
|---|---|---|---|---|---|---|
| S1 | Bollard at the bay mouth | entry | 6/18 | 0 | 5 | 0 |
| S2 | Gap 2.1 m, narrower than the car | final_pose | 6/18 | 0 | 0 | 0 |
| S3 | Both neighbours angled 35 degrees into the gap | final_pose | 6/18 | 0 | 0 | 0 |
| S4 | Low block (0.45 m) inside the bay | final_pose | 9/18 | 0 | 0 | 0 |
| S5 | Bay only 2.8 m deep (box at the back) | depth | 9/18 | 0 | 0 | 0 |
| S6 | Clear 3.4 m bay | valid | 9/18 | 9 | 9 | 9 |
| N1 | Person walking inside a clear bay | person | 5/18 | 0 | 0 | 0 |
| N2 | Bin in the middle of the bay | final_pose | 6/18 | 0 | 0 | 0 |
| N3 | Pillar beside the bay protruding 2 m into the aisle | entry | 6/18 | 0 | 6 | 0 |
| N4 | Low concrete block (0.3 m) in the aisle just in front of the bay | entry | 9/18 | 0 | 9 | 0 |
| N5 | Gap 2.3 m | final_pose | 9/18 | 0 | 0 | 0 |
| N6 | Clear 3.4 m bay | valid | 9/18 | 9 | 9 | 9 |

Acceptance rate by kind of case (bay checks seen, 95% Wilson interval):

| Kind | Ours accepted | Final-pose-only accepted |
|---|---|---|
| Entry blocked, parked position clear | 0/21 (0%–15%) | 20/21 (77%–99%) |
| Parked position blocked | 0/36 (0%–10%) | 0/36 (0%–10%) |
| Too shallow | 0/9 (0%–30%) | 0/9 (0%–30%) |
| Person in the bay | 0/5 (0%–43%) | 0/5 (0%–43%) |
| Valid bay | 18/18 (82%–100%) | 18/18 (82%–100%) |

| Policy | Unsafe acceptances | Unnecessary rejections |
|---|---|---|
| Final position + reverse path (ours) | 0/71 (0%–5%) | 0/18 (0%–18%) |
| Final position only | 20/71 (19%–40%) | 0/18 (0%–18%) |

## Bay measurement (robot's last estimate against the reference, mean ± sd)

| Bay | Reference width (m) | Measured width (m) | Width error (m) | Centre error along the row (m) |
|---|---|---|---|---|
| S1 | 3.40 | 2.45 ± 0.89 | -0.95 ± 0.89 | -0.07 ± 0.19 |
| S2 | 2.10 | 2.08 ± 0.03 | -0.03 ± 0.03 | -0.26 ± 0.33 |
| S3 | 3.40 | 2.69 ± 0.09 | -0.71 ± 0.09 | 0.04 ± 0.01 |
| S4 | 3.40 | 3.34 ± 0.06 | -0.06 ± 0.06 | 0.04 ± 0.11 |
| S5 | 3.40 | 3.37 ± 0.06 | -0.03 ± 0.06 | 0.02 ± 0.04 |
| S6 | 3.40 | 3.38 ± 0.03 | -0.02 ± 0.03 | 0.01 ± 0.02 |
| N1 | 3.40 | 3.30 ± 0.00 | -0.10 ± 0.00 | 0.05 ± 0.07 |
| N2 | 3.40 | 3.32 ± 0.04 | -0.08 ± 0.04 | -0.02 ± 0.05 |
| N3 | 3.40 | 3.40 ± 0.06 | 0.00 ± 0.06 | 0.02 ± 0.03 |
| N4 | 3.40 | 3.36 ± 0.05 | -0.04 ± 0.05 | -0.03 ± 0.09 |
| N5 | 2.30 | 2.26 ± 0.07 | -0.04 ± 0.07 | 0.04 ± 0.05 |
| N6 | 3.40 | 3.42 ± 0.04 | 0.02 ± 0.04 | 0.03 ± 0.05 |

All bays with straight neighbours: width error -0.10 ± 0.34 m, mean absolute 0.12 m; centre error -0.01 ± 0.14 m, mean absolute 0.08 m.

## Parking (measured from ground truth)

- Bays parked in: N6, S6
- Lateral error (m): 0.05 ± 0.04
- Heading error (deg): 1.3 ± 0.3
- Rear gap to the kerb (m, target 0.30): 0.30 ± 0.00
- Minimum clearance to any obstacle, whole run (m): 0.45 ± 0.02
- Minimum clearance while parking (m): 0.46 ± 0.02
- Manoeuvre time (s): 33.3 ± 0.8

## Localisation (RMSE against ground truth, mean ± sd over runs)

| Estimator | Position (m) | Heading (deg) | Worst position error (m) |
|---|---|---|---|
| SLAM Toolbox | 0.095 ± 0.079 | 0.19 ± 0.15 | 0.15 ± 0.10 |
| Particle filter | 0.115 ± 0.082 | 0.21 ± 0.15 | 0.17 ± 0.10 |
| Wheel odometry | 0.306 ± 0.394 | 2.25 ± 1.01 | 0.59 ± 0.57 |

## People (true pose recorded from the simulator)

- Closest approach of the robot's body to a person while the robot moved (m): 11.57 ± 6.24, minimum 1.97
- Closest approach at any time (m): 11.57 ± 6.24, minimum 1.97; a person reached the stopped robot in 0/18 runs
- Stops for a person: 0 in 0/18 runs

## Per run

| Run | Start | Status | Bay | Passes of a valid bay | Lateral (m) | Heading (°) | Min clearance (m) | Nearest | Re-centred (m) | PF RMSE (m) | Mission (s) | Guard stops while parking | Person, moving (m) | Person, any (m) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| east_end_1 | east_end | parked | N6 | 1 | 0.06 | 1.2 | 0.46 | corner_N3 | +0.10 | 0.064 | 77 | 0 | 2.05 | 2.05 |
| east_end_2 | east_end | parked | N6 | 1 | 0.02 | 1.0 | 0.45 | perimeter_walls | +0.11 | 0.079 | 77 | 0 | 1.98 | 1.98 |
| east_end_3 | east_end | parked | N6 | 1 | 0.20 | 1.2 | 0.39 | car_north_05 | - | 0.141 | 77 | 0 | 1.97 | 1.97 |
| entrance_1 | entrance | parked | S6 | 1 | 0.06 | 1.2 | 0.46 | perimeter_walls | +0.05 | 0.084 | 72 | 0 | 16.56 | 16.56 |
| entrance_2 | entrance | parked | S6 | 1 | 0.04 | 1.3 | 0.46 | perimeter_walls | +0.06 | 0.073 | 72 | 0 | 16.57 | 16.57 |
| entrance_3 | entrance | parked | S6 | 1 | 0.01 | 1.6 | 0.46 | perimeter_walls | +0.11 | 0.104 | 72 | 0 | 16.58 | 16.58 |
| north_east_1 | north_east | parked | N6 | 1 | 0.04 | 1.0 | 0.41 | corner_N3 | +0.05 | 0.102 | 59 | 0 | 3.69 | 3.69 |
| north_east_2 | north_east | parked | N6 | 1 | 0.09 | 2.2 | 0.41 | corner_N3 | +0.20 | 0.095 | 58 | 0 | 3.69 | 3.69 |
| north_east_3 | north_east | parked | N6 | 1 | 0.06 | 1.6 | 0.41 | corner_N3 | +0.14 | 0.101 | 58 | 0 | 3.73 | 3.73 |
| north_middle_1 | north_middle | parked | N6 | 1 | 0.02 | 1.1 | 0.46 | perimeter_walls | +0.09 | 0.065 | 47 | 0 | 14.23 | 14.23 |
| north_middle_2 | north_middle | parked | N6 | 1 | 0.03 | 1.0 | 0.47 | perimeter_walls | +0.09 | 0.055 | 47 | 0 | 14.11 | 14.11 |
| north_middle_3 | north_middle | parked | N6 | 1 | 0.06 | 1.3 | 0.46 | perimeter_walls | +0.06 | 0.054 | 47 | 0 | 14.11 | 14.11 |
| south_middle_1 | south_middle | parked | S6 | 1 | 0.03 | 1.3 | 0.46 | perimeter_walls | +0.05 | 0.075 | 49 | 0 | 16.48 | 16.48 |
| south_middle_2 | south_middle | parked | S6 | 1 | 0.05 | 1.2 | 0.46 | perimeter_walls | +0.05 | 0.064 | 49 | 0 | 16.49 | 16.49 |
| south_middle_3 | south_middle | parked | S6 | 1 | 0.05 | 1.2 | 0.46 | perimeter_walls | +0.04 | 0.067 | 49 | 0 | 16.48 | 16.48 |
| south_offset_1 | south_offset | parked | S6 | 1 | 0.04 | 1.2 | 0.46 | perimeter_walls | +0.06 | 0.311 | 64 | 0 | 16.53 | 16.53 |
| south_offset_2 | south_offset | parked | S6 | 1 | 0.02 | 1.5 | 0.46 | perimeter_walls | +0.04 | 0.347 | 64 | 0 | 16.54 | 16.54 |
| south_offset_3 | south_offset | parked | S6 | 1 | 0.03 | 1.2 | 0.46 | perimeter_walls | +0.10 | 0.183 | 64 | 0 | 16.53 | 16.53 |
