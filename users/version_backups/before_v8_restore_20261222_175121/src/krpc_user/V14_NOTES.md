# V14 targeted performance repair

Built from V13. V13 archive and source are preserved in users/version_backups/v13.
Submission: users/kibo_v14.tar.gz. Build marker: v14_momentum_20261222.

## Implemented in order

1. Enabled bounded 10 Hz calibration telemetry. Reanalyzed the official V13 result
   with per-checkpoint overlapping activity durations. Refit prior compatible runs
   with V13 as independent validation; see V14_CALIBRATION_REPORT.json. Reports
   remain diagnostic; unsupported operating parameters are not marked verified.
2. Removed full-attitude geometry from linear HOLD entry/exit. Position and measured
   linear stability now determine positional holding. The separate full qualification
   gate still requires all geometry and motion limits before a judgement request.
3. Replaced fixed 12 cm capture entry with a 7–9 cm candidate handover envelope based
   on current speed, velocity uncertainty, response delay, braking and scoring radius.
   The existing low-speed admission and exit hysteresis remain. These thresholds
   require matched-course simulator validation.
4. Replaced rest-to-rest-plus-braking-time arrival estimates with signed initial-speed
   solutions for triangular, cruising, reverse, overspeed and unavoidable overshoot
   cases. Angular velocity is projected onto the attitude-error axis. Useful momentum
   no longer automatically adds a large braking-time penalty.
5. Compare three lightweight concurrent force/torque sharing candidates using those
   arrival estimates. Allocation uses the preferred weighting; mandatory braking
   remains a hard override. This is measured-state heuristic scheduling, not a claim
   of globally optimal physical control or a rigid trajectory clock.
6. Removed the arbitrary 30 cm downgrade of verified braking capability. Verified
   acceleration is limited by the remaining modeled force budget after current torque
   usage. Confidence/freshness/calibration/map fallbacks remain. Braking still reserves
   its needed capacity by reducing competing torque.
7. Closed the positive-closing-speed gap below 0.005 m/s. Near-zero motion uses bounded
   damping rather than a maximum-force reversal caused solely by uncertainty. Exact
   stationary/noisy measurements do not create an artificial full-force brake.
   Required stopping force, capped reserve and model feasibility remain distinct;
   delivery of the low-speed damping reserve is not proof of complete stopping feasibility.
8. Analysis now reports capture/braking/deceleration duration for each checkpoint,
   independent of the exclusive displayed control state.

## Physical prerequisites

The local ProgrammingManual.md section 5 / /ctl/wrench confirms body-frame force in
N and torque in Nm and warns about command ownership. The inspected interface section
provides no numerical maximum wrench or verified physical boundary map. Existing
0.12 N / 0.006 Nm limits are retained. No stronger operating limit was inferred.

Calibration coverage is still insufficient to enable Balanced/Fast. The numeric
loader is functional, but shipped verification fields remain false. Fitted mass and
delay are not adopted as certified physical values. Additional independent normal
and hard runs with the enabled 10 Hz stream and verified physical geometry are needed.
The conservative physical/reversal delay remains until mode-specific evidence exists.

## Route budgets and finalization

Expected route cost and conservative deadline reserve remain separate. Updated
momentum estimates feed coordination and route cost. Capture/deadline allowances
were not reduced using display-state duration, which can hide overlapping capture.
The finish path was inspected: it polls service readiness/results with 20 ms intervals
and has no fixed 3.74 s sleep. The measured finalization interval cannot responsibly
be removed without attributing simulator/service time. Goal feedback remains active.

## Checks and practical limits

Eight portable C++ suites and two Python checks pass. Added cases cover useful/reverse
momentum, exact braking distance, overspeed, position holding during invalid attitude,
low-speed damping, retention of verified braking near the goal, and torque-limited
acceleration. Existing delayed, disturbance, goal capture and allocation tests pass.
The main node passes syntax checking against declaration-only ROS stubs. The packaged
copy is tested after extraction and XML/YAML are parsed. No real ROS/catkin build or
web simulator run was performed. Some synthetic timings are unchanged or slower;
there is no measured mission-speed improvement yet.

Submit kibo_v14.tar.gz and compare matched normal/hard courses against V13. Check
all eight Level 3 awards, goal, zero retries/margin breaches, actual capture-active
time, physical braking feasibility and overshoot before judging the timing target.
Under 160 seconds remains an unverified objective.
