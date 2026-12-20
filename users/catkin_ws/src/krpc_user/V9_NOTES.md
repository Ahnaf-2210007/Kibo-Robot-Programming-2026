# V9: coordinated trajectories and consistent state estimation

V9 implements the supplied Hard-mode comparison's next-version plan while
preserving the V8 source and submission archive. This is an untested implementation,
not a claim of the proposed 190–205 s Hard-mode performance.

## What changed

| Priority | Implementation |
| --- | --- |
| Unified velocity estimator | Sliding-window least-squares pose derivatives followed by a low-pass filter. Control, braking, recovery, emergency stopping and checkpoint velocity gates now use the same estimate. Samples retain navigation timestamps; gaps/outliers reseed the estimator. |
| Optional navigation fusion | Frame-explicit, innovation-gated blending of documented navigation velocity with pose-derived velocity. Disabled until frame and timestamp association are verified; configuration described below. |
| Hysteresis/state machine | Normal transitions have a 0.45 s minimum residence time; separate entry/exit thresholds for braking and holding; filtered switching speed; angular-braking latch. Emergency/recovery and critical braking bypass dwell. Safety-brake recovery stays in approach instead of returning directly to full-speed transit. |
| Coordinated 6-DOF references | A common trapezoidal scalar progress drives translation and shortest-path quaternion rotation, giving both references the same finish time and zero terminal velocity. Duration respects linear/angular reference speed and acceleration constraints. Significant residual motion is damped before starting a new rest-to-rest reference. |
| Feedforward | Translational acceleration feedforward uses the existing configured mass. Angular-rate reference feedforward is active. Angular acceleration/gyroscopic torque feedforward requires verified principal inertia aligned with body axes and is disabled by default. |
| Smooth commands | Gains blend over 0.30 s. Noncritical force/torque changes are rate-limited in a consistent world frame, then mapped back to body and constrained to the shared wrench budget. Critical stops bypass slew limiting. |
| Terminal/goal control | Hold uses final target pose and zero trajectory velocity/acceleration. Goal approach has a 0.045 m/s reference cap, tighter hold-entry position gate, and goal-specific smoothly blended feedback. Official scoring geometry and the existing 1.2 s goal stability requirement remain. |
| Boundary protection | Retains V8's verified-map box/segment checks and projected-stopping protection. Disabled without a verified navigation-frame map; no fabricated walls or new unverified topics. |
| Dual route-time models | Expected time uses the same reference-profile timing as control, plus overhead and online movement-class correction. A separate uncertainty reserve uses 1.12 times expected time plus measured residual allowance. Removed the blanket 1.345 V8 prior from expected-time routing. |
| Budget consistency | An allocated leg must cover its expected duration plus a margin. Excess uncertainty reserve is relaxed first while retaining the future expected-route reserve. If those minimum budgets cannot fit, execution stops explicitly instead of knowingly giving a leg too little time. |
| Overhead and diagnostics | Fixed-rate 4 Hz telemetry replaces change-triggered telemetry bursts; mode changes have separate event lines. Service and route-planning time are reported separately. Retry-only waits reduced from 1 s to 0.1 s; required judge/stability windows are unchanged. Startup reports subscriber count and which verified-data features are enabled. |

The 240 s optimization target and 300 s hard deadline remain. Ordinary application
work ends at 298 s; controlled stopping is truncated by the hard deadline. Maximum
force 0.12 N, torque 0.006 Nm, linear reference speed 0.18 m/s and angular reference
speed 0.35 rad/s remain unchanged. No claim is made that physical velocities cannot
exceed their reference limits. Movement cap is 75 s, still constrained by the
per-leg and mission budgets; judgment cap remains 8 s.

## Verified-data features

These configuration switches assert knowledge supplied by the operator. They do
not automatically verify the simulator, the map, or any physical parameter.

### Navigation velocity fusion: disabled by default

The local manual lists Navigation.twist but does not define its linear/angular
frames or an independent twist timestamp. Therefore V9 does not silently assume
those frames. Default control remains fully pose-derived, with one shared estimate
for all control and stability decisions.

After verifying both frames and that twist is co-timed with pose.header.stamp, set:

- `navigation_frames_verified=true`
- `navigation_linear_frame=world` or `body`
- `navigation_angular_frame=world` or `body`

`world` means exactly the frame of Navigation.pose. `body` vectors are rotated by
the same sample's quaternion. There is no support for asynchronous twist data.
Verified raw velocity is blended only if both innovations are within 0.06 m/s and
0.15 rad/s. Default navigation weight is 0.65. Rejected measurements fall back to
pose-derived velocity; no automatic frame inference is performed.

### Angular inertia feedforward: disabled by default

After verifying positive principal moments and that principal axes coincide with
the body axes, set `body_principal_inertia_verified=true` and
`body_principal_inertia=[Ixx,Iyy,Izz]` in kg m². Do not use this diagonal interface
for a full inertia tensor with significant off-diagonal terms. Without these data,
angular control still uses quaternion error, rate feedforward and rate damping.

### Flight boundaries: disabled without a map

Supply V8's `boundary_verified`, `boundary_frame`, `boundary_min`, `boundary_max`,
`boundary_clearance`, and optional flattened `keepout_boxes` parameters only with
verified permitted geometry. The generator's DS-coordinate SafeArea is not a
navigation-frame physical flight map. See V8_NOTES.md for the box schema. V9 does
not synthesize obstacle detours or guarantee collision avoidance without valid
map and dynamics information.

## Web-run diagnostics

- `V9_TELEMETRY`: fixed 4 Hz samples, including raw/estimated velocities, estimator
  timestamp, desired position/velocity/acceleration, desired body angular velocity,
  trajectory duration/elapsed time, wrench requests/commands and scaling,
  safety-braking flag, fusion-use flag, navigation age and official scoring errors.
- `V9_MODE`: timestamped state transitions and cumulative transition count. Compare
  these events per simulation second, or compare the fixed-rate samples. V8's
  change-triggered sample distribution is not directly comparable.
- `V9_LEG`: expected duration, minimum allowed allocation, actual budget, future
  expected time, full future reserve and reserve used after any relaxation.
- `V9_CALIBRATION`: measured/expected time, learned scale and residual per motion class.
- `V9_TIMING`: service and route-planning durations, to investigate the overhead
  reported in the supplied V8 analysis.
- `V9_AWARD`, `V9_SCORE_SUMMARY`, `V9_STARTUP`, `V9 control fault`: scoring and lifecycle.

The trajectory references are synchronized; actuator saturation, disturbances,
safety braking and reference limiting can prevent actual movement from finishing
synchronously. Trapezoidal acceleration is piecewise constant, not jerk-limited;
command slew limiting reduces noncritical changes. Physical applied wrench is not
measured by these logs. Uncertainty reserves are engineering estimates, not deadline
proofs. Pose differentiation/filtering still introduces delay and noise.

No local build, unit tests or simulator run was performed, per the existing user
instruction. Source review, XML parsing, source/archive comparison and immutable
V8 backup checks are the only completed validation. All runtime claims require
web testing; retain the V8 package as fallback.

## Files and rollback

Upload `users/kibo_v9.tar.gz` to the web simulator. It preserves the standard
`catkin_ws/src` archive structure and the API/message packages unchanged.

Original V8: `users/kibo_v8.tar.gz` (unchanged).
Complete V8 source: `users/version_backups/v8/catkin_ws/src`.
Backup manifest: `users/version_backups/v8/SHA256.json`.
Restore the complete V8 archive/source tree, including headers and launch files,
rather than copying only its main C++ source into V9.
