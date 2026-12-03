# Scenario 3: moving obstacles and stopping

Contributor: Yikun Yang (GitHub: **yikun79**).

**Testing completed: 1 December 2026 (2026-12-01).**

**Code version tested: LIMO Autonomous Parking v0.7.3**, supplied in
`LIMO_Autonomous_Parking_v0.7.3.zip`. These results describe that version;
they are not a validation of v0.7.4 or the current main branch. The evidence
is being added to Git after the testing completion date.

## Assigned check

Check where the vehicle stops to observe the entrance at numbered course
inspection station 3, how many qualifying motion updates are available before
the bay is skipped, and provide stopping/motion log evidence. This is the
numbered course station, not the separate launch argument `scenario:=S3`.

## Results

Two runs were performed on Ubuntu 24.04 / WSL2, ROS 2 Jazzy and Gazebo Harmonic.
The diagnostic repeat used `bash run_autonomous.sh gui:=false rviz:=false`.

- Inspection started at simulation time **119.600 s**. The station decision
  was logged at **121.937 s**, approximately **2.34 s** later.
- A stopped sample at **119.732 s** recorded the world rear-axle position
  **(14.0724, 8.6392) m**, measured forward speed approximately **0 m/s**,
  requested forward speed **0 m/s** and final forward command **0 m/s**.
- At the decision, diagnostic logging recorded **4 qualifying entrance-motion
  updates spanning 1.20 s**. The existing condition requires at least
  **5 updates spanning 0.45 s**: the duration condition was met, but the
  count condition was not.
- The recorded rejection was **`no_feasible_reverse_connection`**, followed
  by `single_pass_search`. The first run recorded the same rejection reason,
  but did not expose a qualifying motion-update count.

The vehicle stopped and skipped this bay, but these runs do **not** confirm
successful rejection because of a moving obstacle. Four qualifying updates
are not a count of pedestrians, raw laser messages, or all tracking callbacks.
This finding should be investigated rather than reported as a passed
moving-obstacle test.

## Evidence and changes

- `Scenario3_Findings.txt`: detailed findings, environment and source run path.
- `Scenario3_Events.jsonl`: inspection, motion diagnostics and decision excerpts.
- `Scenario3_Samples.csv`: samples around the observation and departure.
- `Diagnostic_Logging.patch`: added logging used for the diagnostic repeat.
- `first_run/`: original run's findings and excerpts for comparison.

Only diagnostic event logging was added for the repeat. Decision thresholds,
world configuration and motion commands were unchanged. The original mission
script was restored after collecting the evidence. This contribution adds
test evidence and the diagnostic patch as a reference; it does not apply that
patch to the project's controller.

## Follow-up

Investigate scan delivery, tracking continuity and entrance-region membership.
Repeat on the agreed final version and compare results. A longer observation
interval could be evaluated while retaining the existing five-update criterion;
this submission does not claim that such a change has been implemented or tested.
