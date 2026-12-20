# C++ V9 — package 0.9.0

The default node and launch are V9. See `V9_NOTES.md` in the package root.
The complete original V8 source tree is preserved at
`users/version_backups/v8/catkin_ws/src`, with a SHA-256 manifest in its parent
backup directory. `users/kibo_v8.tar.gz` remains byte-for-byte unchanged.
Use that complete archive for rollback; do not combine V8 code with V9 headers.

---

# C++ V8 — package 0.8.0

The default source and launch are V8. Read `V8_NOTES.md` at the package root.
The complete unchanged V7 workspace source is at
`users/version_backups/v7/catkin_ws/src` in the repository. The original
`users/kibo_v7.tar.gz` is unchanged. Its source hashes and archive hash are recorded
in `users/version_backups/v7/SHA256.json`. Restore/upload that complete package
for V7; do not mix V7 source with V8 headers.

---

# C++ V7 — package 0.7.0

V7 implements direct body-frame `/ctl/wrench` feedback. The launch file disables
`platform_launch/ctl_only`; V7 sends no `/ctl/command` goals. Keep the V7 launch file
with the node: copying only the C++ source into a V6 launch is not sufficient.
The node refuses startup if that launch parameter still enables the built-in controller.
The platform is responsible for honoring its documented node-selection flags;
V7 cannot prove publisher exclusivity from that parameter alone.

The target is 240 simulation seconds; the hard budget is 300. Application work
stops at 298 seconds to reserve two seconds for completion. The 240-second value
is a planning/reporting target, not a premature mission cutoff. No checkpoint is
skipped to meet it, and exceeding it does not increase the configured force limits.

## Motion and scoring

- Dedicated feedback thread publishes up to 50 Hz in simulation time, including
  while route planning, services, settling and checkpoint judgments are running.
- Position-error-to-velocity cascade uses a braking-distance envelope with a
  0.20-second delay allowance. Quaternion control follows the shortest rotation
  and applies angular-rate damping. Both operate concurrently.
- Filtered pose derivatives estimate world linear/angular velocity; force and
  angular velocity are rotated into body coordinates. This avoids assuming the
  undocumented frame of `Navigation.twist`. Existing speed-norm scoring gates
  still use navigation twist, whose norm is rotation-invariant.
- The controller continuously corrects the target pose, including during judgment.
  It does not switch to zero wrench when it reaches a checkpoint.
- Existing scoring geometry, nominal-pose retry behavior and route/pose DP remain.
  Movement completes after the Level-3 margins and velocity gates remain valid
  for 0.4 seconds (ordinary checkpoints) or 1.2 seconds (goal). The judge then
  performs its own hold interval; that interval is not shortened.
- Route edge cost uses acceleration-limited translation/rotation estimates plus
  judgment and settling overhead. Concurrent actuator saturation can make actual
  time longer than this estimate. Deferred checkpoints are not included in the
  current candidate-route estimate, so it is not a full remaining-time guarantee.

## Initial parameters (not web-calibrated limits)

| Parameter | Default |
| --- | --- |
| wrench_mass | 3.216 kg (local simulator configuration) |
| wrench_max_force | 0.12 N |
| wrench_max_torque | 0.006 Nm |
| wrench_max_speed | 0.18 m/s reference limit |
| wrench_max_rate | 0.35 rad/s reference limit |
| wrench_braking_acceleration | 0.025 m/s² |
| wrench_angular_braking | 0.12 rad/s² |
| wrench_position_gain | 0.65 /s |
| wrench_velocity_gain | 1.6 /s |
| wrench_attitude_gain | 1.2 /s |
| wrench_rate_gain | 0.04 Nm/(rad/s) |

These force/torque values and gains are engineering starting values, not official
certified limits. The manual verifies the message and body frames but does not
specify these tuning values. The joint normalized force/torque budget bounds the
commands; it is not an exact eight-fan allocation model. Braking assumptions,
disturbances, derivative filtering and saturation need web-simulator evaluation.
There is no new obstacle-avoidance planner or collision-free-path guarantee.

## Faults and shutdown

Missing/invalid/stale navigation, backward clock jumps, a clock stalled for two
wall seconds during control, or a missing wrench subscriber halt the controller
and publish zero wrench. Zero wrench stops commanded actuation; it does not
physically brake a drifting vehicle. The stop-service success acknowledges stopped
user processing, not a measured physical-rest condition. No undocumented mode
switching or unverified high-level fallback is attempted after a control fault.
Hold remains active at the final pose after a successful mission-finished response
until the platform stops the user node or the work deadline is reached.

## Web handoff

Upload `users/kibo_v7.tar.gz` using the usual web slot workflow. Archive structure
is `catkin_ws/src`, including the unchanged API/message packages. The original V6
source is preserved at `versions/user_template_node_v6.cpp`.

No build, unit test or simulator run was performed for V7, as requested. Neither
8/8 Level-3 results nor a 240-second completion time has been demonstrated.
After the run, save the build output and full results ZIP. Useful lines include
`V7 wrench`, `V7 budget`, `wrench approach`, checkpoint result messages and
`V7 control fault`. They distinguish build/startup, feedback, settling, judgment
and timing failures for the next revision.

---

# C++ V6 — package 0.6.0

The default node chooses the minimum estimated time over eligible checkpoint orders
and discrete command poses, including travel to the fixed final goal. Ordinary
checkpoints offer nominal and small longitudinal displacement/roll alternatives.
Retries use nominal poses. Layouts above 11 ordinary checkpoints use nominal poses
to bound memory. The planner accepts up to 16 ordinary checkpoints.

Ordinary checkpoints can accumulate the required 0.4 simulation seconds of stability
during final approach. A fresh qualifying observation after movement succeeds is
required before judgment. Goal stability starts after arrival and requires 1.2 s.
Verification uses the original scoring geometry. Logs report per-leg movement,
post-arrival settling, judgment/retry duration and measured planning poses.

Default edge overhead is 18 s, provisionally fitted to 14 completed non-initial
legs from V4 and V5. A constant overhead improves the time estimate but cannot
change ordering for a fixed number of checkpoints. The speed parameters estimate
travel time. The motion action exposes target type and pose only.

Validation: the grouped planner matches exhaustive order and pose enumeration on
48 small directed test matrices. Actual mission-time improvement requires a ROS run.

# C++ V5 — package 0.5.0

The default launch runs `user_template_node` from `src/user_template_node.cpp`.
V1, V2, V3 and V4 snapshots are retained. V3 achieved 8/8 Level-3 checkpoints and
117.60 points in the supplied web run. V4 completed 8/8 with CP12 at Level 2. V5 needs a ROS build and web run.

## V5 scoring correction

Before first judgment, V5 evaluates marker centering and roll using the local
judge's geometry. Level-3 limits are read from each checkpoint's score_bands,
centering_bands and roll_bands. Invalid or missing scoring geometry stops setup.
The default angular gate is 70% of each Level-3 threshold (7 degrees for a
10-degree threshold). The position gate is the smaller of 70% of the Level-3
radius and the configured position tolerance.

Ordinary checkpoints require 4 cm position accuracy for 0.6 simulation seconds;
the goal requires 3 cm for 1.2 seconds. Settling allows 6 simulation seconds.
Navigation sample gaps over 0.25 simulation seconds reset the stability interval.
Unsuccessful settling uses the existing bounded correction/recovery mechanism.

New parameters: goal_position_tolerance=0.03, goal_stable_duration=1.2,
level3_margin_factor=0.7. These are engineering margins, not guarantees of Level 3.
Logs every 0.5 simulation seconds during settling and judgment contain distance,
centering, roll and linear/angular speed. Monitoring during judgment is diagnostic;
the judge may sample at different instants. Accepted checkpoints remain completed,
including lower-band passes; the local judge rejects an already-passed checkpoint.

The C++ geometry implementation matched the local Python judge for 500 random
pose/marker cases. Identity, 30-degree roll and invalid-direction tests passed.
The route planner regression tests also passed. Full ROS validation is pending.

## Inherited V4 changes

- Reads measured pose and velocity from `/sensor_fusion/navigation`. Rejects stale,
  NAV_OFF, non-finite and invalid quaternion samples. Controller readiness still
  uses `/ctl/status`.
- Bitmask DP finds the minimum-cost order with a fixed goal last. Replans from
  measured pose after each attempt. Supports up to 16 intermediate checkpoints.
- Edge cost is max(distance / estimated linear speed, quaternion angle / estimated
  angular speed) + overhead. This is a configurable heuristic, not a calibrated
  prediction of actual travel time. DP is optimal for this cost matrix.
- After movement, waits for measured position, attitude and velocities to remain
  within configured tolerances across new navigation samples. Failed settling
  defers the checkpoint; a later absolute move to the same target corrects the
  measured residual error through the existing controller.
- Each checkpoint has at most three movement attempts. Recoverable failures are
  deferred until other eligible checkpoints have been attempted. Each successful
  move can have two judgment attempts. Only official judgment marks a target passed.
- Global deadline applies to service waits, controller waits, movement, settling,
  judgments and retries. Unknown outcomes (timeout, disconnection, LOST) halt the
  mission. Cancellation requests do not prove that the robot has stopped.
- Before a recovery attempt, estimates time for that movement and the final goal.
  This reserve does not predict all remaining checkpoints or guarantee completion.
- The goal and mission-finished call require all intermediate checkpoints passed.
  Exhausted retries or insufficient recovery budget leave the mission incomplete.
- Logs route order, attempts, pose errors, remaining time and action result codes.

## Parameters

All durations below are simulation seconds unless marked wall time. Parameters
are private ROS parameters on the krpc_user node in the launch file.

| Parameter | Default | Meaning |
|---|---:|---|
| mission_time_limit | 300 | Total mission budget |
| finish_margin | 2 | Stops application work this much before budget expires |
| linear_speed_estimate | 0.10 | Route estimate, metres/second |
| angular_speed_estimate | 0.15 | Route estimate, radians/second |
| edge_overhead | 6 | Estimated overhead per edge |
| position_tolerance | 0.04 | Application position gate, metres |
| angle_tolerance | 0.12 | Application quaternion-angle gate, radians |
| linear_velocity_tolerance | 0.02 | Stability gate, metres/second |
| angular_velocity_tolerance | 0.03 | Stability gate, radians/second |
| stable_duration | 0.6 | Continuous stability on fresh samples |
| settle_timeout | 6 | Maximum wait for stable pose |
| move_timeout | 90 | Individual movement timeout |
| judge_timeout | 30 | Individual judgment timeout |
| server_timeout | 15 | Server/navigation availability, wall seconds |
| service_timeout | 15 | Service response, wall seconds |

Pose gates are engineering defaults. V5 checks marker centering and roll as well
as position and total quaternion error.
The official judgment remains authoritative. Navigation freshness is 2 wall
seconds; controller freshness is 5. Controller readiness and stalled-clock
watchdogs are 120 wall seconds. A service that times out cannot be cancelled.

## Validation and scope

The independent C++ route planner was compiled and compared against exhaustive
permutation search for 96 random directed matrices with 1–8 checkpoints. Empty
routes and invalid matrix shape were also checked. Archive contents and package/
launch XML are validated. Full ROS build and runtime checks remain pending.

V4 implements the five priority improvements from the supplied analysis. Obstacle
planning, learned movement-time models, a separate FSM architecture and multi-run
benchmarking remain future work. No collision-free trajectory guarantee is made.
