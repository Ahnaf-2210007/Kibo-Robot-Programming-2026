# Replacement V9 — modular synchronized wrench control

This is the replacement implementation based on the instructions in
`Pasted text(7).txt`. The previous V9 active implementation and upload archive
were removed, V8 was restored as the baseline, and this implementation was
written on that baseline. Existing Git history was not rewritten.

## Upload and preserved baseline

Upload `users/kibo_v9.tar.gz`. It contains `catkin_ws/src`, including the C++
node, modular headers, launch file, configuration, API server, and messages.
The launch entry remains `user_template_node`; no web simulator API or message
schema has been changed. C++14 and the existing ROS/tf dependencies are used.

V8 is preserved in `users/version_backups/v8/catkin_ws/src` and the original
`users/kibo_v8.tar.gz`; its `SHA256.json` manifest remains unchanged. Older
archived versions are historical source, not the active implementation.

## Targets and unchanged command limits

The performance target is 150 simulation seconds for layouts containing up to
eight total checkpoints, and 185 seconds for larger layouts. This is selected
by checkpoint count, not a server-provided Normal/Hard flag. The hard deadline
is 300 seconds, with two seconds reserved for finishing. A missed performance
target logs a warning and does not abort the mission or increase force limits.

Command limits remain 0.12 N force, 0.006 Nm torque, 0.18 m/s reference speed,
and 0.35 rad/s reference angular speed. These are engineering operating limits,
not newly verified physical actuator ratings. Motion profiles, allocation and
feedback do not guarantee that measured speed never overshoots a reference.

## Implemented modules

| Files | Integrated behavior |
|---|---|
| `robot_state.h`, `state_estimator.h` | Unified position, quaternion, world velocity, body angular velocity, acceleration, timestamp, confidence and uncertainty; timestamp/outlier rejection; short-window regression and filtering. |
| `dynamics_estimator.h` | Command-history-aligned estimates of effective mass, forward acceleration, directional braking and angular response; sample/confidence gates and bounded adaptation. |
| `trajectory_generator.h`, `attitude_trajectory.h` | Asymmetric triangular/trapezoidal position and shortest-arc attitude references with acceleration, velocity and position/orientation samples. |
| `synchronized_trajectory.h` | Common arrival time, sampled joint command-budget checks, feedback reserve, bounded duration extension and trajectory clearance checks. |
| `position_controller.h`, `attitude_controller.h` | Acceleration feedforward plus feedback; smooth terminal gains; angular rate tracking with optional verified inertia or calibrated angular response. |
| `wrench_allocator.h` | Weighted normalized force/torque projection, dynamic priorities for tracking lag and independent braking needs, followed by bounded non-emergency slew. |
| `safety_supervisor.h`, `control_state_machine.h` | Separate linear/angular stopping decisions and latches; dwell and hold hysteresis; immediate recovery/emergency transitions. |
| `terminal_controller.h`, `wrench_control.h` | Dynamic approach region, goal-specific terminal speed, hold/judge control and bounded tracking replans. Linear braking does not automatically clear angular tracking. |
| `pose_candidates.h`, `pose_route.h`, `route_time_model.h` | Scoring-safe 3D/neighbor/roll candidates, bounded grouped DP with nominal-DP then greedy fallback, expected-time versus conservative reserves, clean-leg calibration. |
| `flight_envelope.h` | Optional verified room/keep-out map, uncertainty margins, sampled trajectory checks and bounded visibility-graph detours. |
| `judge_geometry.h` | V8's scorer geometry retained byte-for-byte; actual checkpoint API results remain authoritative. |
| `telemetry.h`, mission node | Fixed-rate telemetry, startup milestones, state/trajectory/allocation/dynamics events, service and leg timings. |

The state machine exposes INITIALIZE, ACCELERATE, CRUISE, BRAKE, APPROACH,
HOLD, JUDGE, RECOVER and EMERGENCY. References and safety overrides are computed
at each control update; dwell does not postpone emergency braking.

## Trajectory and dynamics details

Initial measured linear/angular velocity is preserved in the reference using
a bounded braking handoff, followed by an asymmetric rest-to-rest profile.
This is a conservative measured-state connection, not a globally time-optimal
nonzero-velocity trajectory solver. A new checkpoint or recovery regenerates
the trajectory; sustained tracking lag permits at most two additional replans
per target. Failed command-budget/clearance planning first requests bounded
braking and retries; persistent infeasibility stops the mission.

Forward acceleration begins at 0.025 m/s²; braking begins at 0.015 m/s².
Directional braking cannot increase before at least 30 qualified observations.
The bounded mean-minus-uncertainty estimate can decrease braking capability.
Mass and acceleration use qualified samples, and angular response requires
at least 40. These estimates use correlated closed-loop observations and
heuristic uncertainty; they are not calibrated statistical safety guarantees.
Force/torque response delays remain conservative configured priors (0.30 s),
rather than being automatically identified from ambiguous closed-loop data.
No automatic force or torque limit escalation is implemented.

Synchronization checks 49 samples against a normalized joint command budget
with 15% reserve and extends duration if necessary. The allocator enforces
`norm(force)/0.12 + norm(torque)/0.006 <= 1`. This is a conservative command
model, not a verified physical fan allocation model or a continuous-time
feasibility proof. Angular inertia is never fabricated: verified diagonal
inertia is optional, otherwise rate feedback and qualified angular calibration
are used. Position feedforward uses the bounded effective-mass estimate.

## Routing, judgement and deadlines

Candidates include small offsets on all three axes, offsets toward neighboring
poses, and ±2-degree camera-axis rolls. Filtering retains position/attitude
scoring margins and space for tracking uncertainty. The nominal candidate is
always retained. Candidate groups are capped at five, reduced to three for
larger layouts, and to nominal-only above twelve ordinary checkpoints or when
a verified obstacle map is active. Up to sixteen ordinary checkpoints plus
the final goal are supported.

Each DP stage has a 0.35-second wall-time budget. The fallback route is feasible
when returned, but is not promised to be globally optimal. Expected time drives
route selection; uncertainty reserve drives deadline accounting. Recovery,
detour, tracking-replan and judgement-retry legs are excluded from timing
calibration. The final goal remains last and retains its stricter 0.03 m /
1.2-second stability gate. A leg is refused when its available budget is below
its expected duration plus a minimum margin; optimistic targets never relax
scoring gates.

Before judgement, fresh estimated velocity and uncertainty are checked along
with position/centering/roll limits at the current pose and predicted poses
0.5 and 1.0 seconds ahead. Prediction assumes constant measured velocities;
continuous monitoring remains active while awaiting the result. A breached
margin corrects to the nominal pose. Accepted lower-band or unreported-band
results are recorded without attempting an unsupported upgrade/rejudge.
Ambiguous timed-out judgement outcomes halt rather than retrying blindly.

## Configuration and telemetry

The launch file loads `config/controller.yaml`, `dynamics.yaml`,
`trajectory.yaml` and `safety.yaml`. Navigation-twist fusion is disabled by
default: enable it only with verified world/body frames and co-timing with
pose timestamps. Pose derivatives remain available without guessing twist
frames. Boundary protection is disabled until a verified navigation-frame map
is supplied; checkpoint-generator SafeArea coordinates are not treated as a
physical flight map. Detours use up to twelve keep-out boxes and corner
visibility paths; failure to find one is not proof that no geometric path exists.

`V9_INIT_01` through `V9_INIT_12` identify node startup, valid configuration,
clock, controller-ownership configuration, wrench connection, navigation,
estimator readiness, service readiness, mission start, checkpoint parsing,
route readiness and first checkpoint trajectory. Ownership is checked through
`ctl_only=false`, not certified by an independent publisher-exclusivity probe.

`V9_TELEMETRY` runs at approximately 4 Hz in simulation time and records measured
and reference states, force feedforward/feedback, requested/allocated wrench,
allocation fractions, braking state, uncertainty, dynamics, scoring errors,
trajectory timing and navigation freshness. State transitions, trajectory
changes, allocation changes, dynamics updates, services and route/leg timing
have separate log records.

## Verification status

No build, unit test or simulator test was run, as requested. Only source review,
configuration/package structure checks, archive content comparison and V8/API
preservation checks were performed. Completion time, scoring, stability and
platform compatibility still require the user's web-simulator run. Sub-150-second
completion is an experimental target, not a measured or guaranteed result.

## Submission compile repair

Fixed a missing namespace-closing brace in `include/pose_candidates.h`.
The unclosed namespace enclosed subsequent headers and the mission node,
causing compilation failure before execution. This was reproduced in a
C++14 syntax-only compiler check, and the combined headers plus all twenty
standalone headers pass that check after the fix.

These checks use declaration-only TF/geometry message substitutes, not the
actual ROS Melodic dependency stack. A full catkin build was unavailable
because access to the local Docker socket was denied. No simulator run was
performed. The corrected upload is `kibo_v9_fixed.tar.gz`; the canonical
`kibo_v9.tar.gz` is updated to the same bytes. Archive structure, source bytes,
launch configuration references and preserved V8 files were checked again.

## Subsequent failure-handling repair

The latest upload is `kibo_v9_repaired.tar.gz`. Read `V9_FAILURE_ANALYSIS.md`
for the audit, confirmed defects, suspected remote-failure explanation and
verification limits. This revision adds bounded finalization on both success
and abort, a 30-minute configurable wall watchdog, earlier mission-start
notification, slow-simulator startup tolerances, heartbeat logging, individually
bounded allocation requests and zero wrench while the estimator is invalid.
The mission still uses a 300-second simulation deadline and unchanged force,
torque, speed and angular-rate limits. Startup milestone numbers are identifiers;
mission-start acknowledgement now precedes estimator initialization.

The main C++ translation unit was additionally syntax-checked with declaration-only
ROS/TF/message/Boost substitutes. This supersedes the earlier statement that only
headers were checked, but remains short of a genuine catkin build or simulator run.
