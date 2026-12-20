# V8: braking and reliability update

V8 implements the supplied V7 risk-analysis priorities. The 240-second target and
300-second hard deadline remain. Maximum force (0.12 N), torque (0.006 Nm), linear
reference speed (0.18 m/s) and angular reference speed (0.35 rad/s) are unchanged;
configuration above those V7 caps is rejected. These are engineering command caps,
not verified physical actuator or competition limits.

## Implementation

| Priority | V8 behavior |
| --- | --- |
| Predictive braking | Uses estimated actual closing speed, lateral drift, stopping distance, 0.30 s delay and 4 cm margin. More conservative effective linear/angular braking assumptions: 0.015 m/s² and 0.08 rad/s². |
| Control phases | TRANSIT, BRAKE, APPROACH, HOLD, RECOVER and EMERGENCY. Approach reference speed is capped at 0.06 m/s. Brake acts against the full measured velocity vector. |
| Wrench allocation | Linear braking receives 95% of the shared budget, or 80% if angular braking is also needed. Angular overspeed/stop-distance braking otherwise receives priority. The normalized V7 shared budget is retained. |
| Route cost | `k[class]*(Tp+Tq-0.85*min(Tp,Tq))+overhead`. Initial k=1.345 is a conservative prior from the supplied V7 analysis, not a V8 fit. Measured completed legs update translation-dominant, rotation-dominant and mixed classes separately with bounded EMA. |
| Deadlines/retries | Every remaining checkpoint and the goal are included in the reserve. Failed checkpoints receive a first-edge planning penalty instead of disappearing from the estimate. Per-leg budgets depend on prediction and remaining reserve, with a 60 s movement cap and 8 s judgment cap. A 12 s no-progress detector brakes before recovery. |
| Navigation | Duplicate timestamps are ignored. Gaps reseed pose derivatives rather than throwing immediately. Temporary invalid/stale feedback publishes zero and waits up to 1 simulation second of degradation (4 wall seconds); fresh data must recover before movement resumes. Fresh-data recovery uses braking and a 0.4 s qualification window. |
| Emergency | For normal stop requests, deadlines and mission exceptions, attempts bounded velocity damping with fresh navigation, up to 8 simulation seconds/12 wall seconds, always truncated by the 300 s hard deadline. Complete feedback loss or a control-thread exception uses zero commands. Physical stopping is not guaranteed with absent feedback or insufficient time. |
| Checkpoint judging | Pointwise Level-3 margins checked during the action. A breach switches to the nominal target and keeps pose correction active while awaiting the authoritative result. The local API does not guarantee cancellation rolls back a judgment. |
| Award verification | Parses the local API's `band=N` message. Records 1/2/3 explicitly, or 0 for an accepted result without a recognized band. Lower/unknown bands are reported as not all-Level-3; accepted checkpoints are never retried because the local judge forbids upgrades. |
| Pose alternatives | Disabled by default. If enabled, candidates must leave 3 cm position and 3° attitude uncertainty reserves inside the configured gates. |
| Roll geometry | Preserves the exact judge-compatible twist score. Adds projected camera-plane roll and twist-conditioning diagnostics. Ill-conditioned cases require tighter quaternion/projected-roll agreement in addition to passing the original judge gates. |
| Boundaries | Optional verified AABB room and keep-out boxes, inflated by clearance. DP excludes obstructed straight segments; execution checks the selected segment and brakes when the projected stopping segment violates the envelope. No detour waypoints are synthesized. |

## Boundary map limitation

Boundary checks are implemented but **disabled in the supplied launch** because
no verified physical flight map in the navigation frame was supplied. The local
`area_config.json` SafeArea only constrains checkpoint placement in DS coordinates;
using those coordinates directly as navigation-frame walls would be incorrect.
No boundary or collision guarantee is claimed with this feature disabled.

To activate with independently verified permitted map data, set private parameters:

- `boundary_verified: true`
- `boundary_frame`: exact `Navigation.pose.header.frame_id` corresponding to the map
- `boundary_min`, `boundary_max`: three finite navigation-frame physical wall coordinates each
- `boundary_clearance`: robot radius plus additional clearance; default 0.12 m
- `keepout_boxes`: flat numeric list, six values per box: xmin,ymin,zmin,xmax,ymax,zmax

An invalid/empty verified map stops startup. A frame mismatch stops control. If no
checkpoint order has feasible straight transitions, V8 stops rather than bypassing
the restrictions. A stopping envelope depends on the uncalibrated effective braking
model and is not proof of collision avoidance. Boundary exits trigger bounded
fresh-feedback braking.

## Telemetry and web run

Upload `users/kibo_v8.tar.gz`. The archive retains the required `catkin_ws/src`
structure and unchanged API/message packages. V8 is the default executable selected
by the existing launch name; `platform_launch/ctl_only=false` remains required.

`V8_TELEMETRY` emits a JSON object at 4 Hz and on mode changes. It contains time,
checkpoint, mode, pose, raw navigation velocity, estimated world velocity, world
reference velocity, orientation, estimated angular velocity, requested and commanded
body force/torque, separate scaling factors, stopping/remaining distances, closing
and lateral speeds, navigation age, scoring errors, projected roll and conditioning.
Commanded wrench is NOT measured applied wrench. The raw Navigation.twist frame is
not assumed; only its norm is used in the scoring gates. Pose differentiation can
amplify noise; its filter and rejection thresholds need web evaluation.

Additional lines: `V8_LEG`, `V8_AWARD`, `V8_CALIBRATION`, `V8_SCORE_SUMMARY`,
`V8 control fault`, and route budget logs. The planner's correction factors are
learned only within the run; no checkpoint ID, layout or visiting order is hardcoded.

The official judgment remains authoritative. Local monitoring can miss changes
between samples. A reported acceptance without a band never becomes an invented
Level-3 confirmation. Lower-band acceptance completes the checkpoint but is logged
as a scoring shortfall; V8 continues to finish the remaining mission.

## Preserved baseline and validation status

The original `users/kibo_v7.tar.gz` is untouched. A complete source backup lives at
`users/version_backups/v7/catkin_ws/src`, with SHA-256 manifest alongside it.
Restore the full source tree or upload the original V7 archive for rollback.

As requested, no compilation, unit tests or simulator runs were performed.
Only source review, XML parsing, archive inspection and backup-integrity checks
were performed. V8 timing, overshoot reduction, Hard-mode performance and checkpoint
scores are unverified. The supplied V7 analysis is evidence about that V7 run only;
it is not a V8 performance prediction.
