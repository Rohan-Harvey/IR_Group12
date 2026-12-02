# Reference cases: distance from the feasibility boundary

Owner: Abdirahman Hirsi (proposal section 6: construct reference cases).
Source files: `config/parking_scenarios.json` (scenes), `config/limo.json` (robot), `config/parking.json` (margins). v0.7.4.

## Robot numbers used

| Quantity | Value | Source |
|---|---|---|
| Body width | 2.12 m | `limo.json` |
| Steered envelope width (wheels turned) | 2.56 m | `limo.json` |
| Body length | 3.00 m | `limo.json` |
| Steering limit / minimum turning radius | 0.45 rad, about 3.9 m (wheelbase 1.87 m / tan 0.45) | `limo.json` |
| Planner turning radius | 4.75 m | `parking.json` |
| Parking clearance per side | 0.10 m | `parking.json` |
| **Required straight-entry width** | **2.12 + 2 x 0.10 = 2.32 m** | derived |
| Map cell size | 0.12 m | `parking.json` |
| Allowed heading error | 10 deg | `parking_scenarios.json` |

## Current cases

Margin = available minus required. Positive = feasible, negative = infeasible.

| Case | Expected | Key dimension | Margin to boundary | Cells | Final-pose-only check | Full-path check |
|---|---|---|---|---|---|---|
| S1 clear bay | ACCEPT | opening 6.28 m | +3.96 m | +33 | accept | accept |
| S2 inward-angled | REJECT | tapered, no single width | final footprint collides | n/a | reject | reject |
| S3 too narrow | REJECT | opening 1.70 m | -0.62 m (-0.42 m even with no margin) | -5 | reject | reject |
| S4 steep angle only | REJECT | 35 deg needed vs 10 deg allowed | -25 deg | n/a | reject (perpendicular pose collides) | reject |
| S5 no room to enter | REJECT | pocket 3.40 m, approach throat 1.75 m | pocket +1.08 m, throat -0.57 m | +9 / -5 | **accept (unsafe)** | **reject** |
| S6 pedestrian | WAIT | opening 8.0 m | +5.68 m (static) | +47 | accept | wait while blocked |

**Finding.** Every case is at least 0.57 m (about 5 cells) from the boundary. S5 is the only case where the two methods disagree, and it is decided by a throat 0.57 m too narrow, so it is a clear failure rather than a borderline one. This supports the marker's feedback: the current set shows that the full-path check catches gross failures, but not how it behaves near the limit, where map and pose uncertainty matter most.

## Proposed near-boundary cases (for Abdullah's scene generator)

Margins are set in whole map cells (0.12 m), so they also test whether the grid can resolve the difference.

| New case | Change from existing scene | Key dimension | Margin | Expected | Why it matters |
|---|---|---|---|---|---|
| B1 | S3 gap widened | opening 2.56 m | +2 cells (+0.24 m) | ACCEPT | Just feasible, straight entry |
| B2 | S3 gap widened | opening 2.44 m | +1 cell (+0.12 m) | ACCEPT (marginal) | One cell of slack: does the map resolve it? |
| B3 | S3 gap widened | opening 2.20 m | -1 cell (-0.12 m) | REJECT | Car body fits but not with clearance: a near-miss trap |
| B4 | S5 throat widened | throat 2.56 m, pocket 3.40 m | +2 cells | ACCEPT if entry path clears | Tests the full-path check accepting when it should |
| B5 | S5 throat widened | throat 2.20 m, pocket 3.40 m | -1 cell | REJECT | **Key case**: final pose fits, entry only just fails, so the baseline should accept unsafely |

Expected labels are provisional: `validate_scenarios.py` and an independent geometry check must confirm each one before testing, as the proposal states ("independent geometry and motion checks will establish feasible and infeasible reference cases").

## Consistency issue to fix

The header of `parking_scenarios.json` describes a different robot from the one simulated:

| Field | `parking_scenarios.json` | `limo.json` (actual) |
|---|---|---|
| Footprint | 4.62 x 2.12 m | 3.00 x 2.12 m |
| Wheelbase | 2.75 m | 1.87 m |
| Safety margin | 0.15 m | 0.10 m (`parking_clearance_m`) |

The width matches, so the S1-S6 verdicts above still hold, but the header should be updated (or marked as legacy) so the report quotes one set of numbers.

## Uncertainty note (marker feedback)

The 0.10 m clearance is smaller than one 0.12 m map cell. A one-cell error in where a car's edge is mapped, or a pose error of a similar size, can turn a "just feasible" bay (B2) into a contact. This is why the near-boundary cases and an uncertainty-aware margin are the natural next experiment.
