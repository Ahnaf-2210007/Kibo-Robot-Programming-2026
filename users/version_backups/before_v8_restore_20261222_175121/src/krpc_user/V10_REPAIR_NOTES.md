# V10 repaired — 2026-12-21

This is a repair of the active V10 project, not a V11 rewrite. Original V10
source and submission are preserved under `users/version_backups/v10_before_repair/`.
The existing V9 repaired archive is also unchanged.

## 1. Fix terminal translation and attitude control

Confirmed source defects: HOLD selected a state label without selecting a dedicated
controller; the square-root angular velocity envelope was added to a proportional
attitude command; translation used velocity error in both acceleration feedforward
and feedback. These mechanisms could continue generating large commands near target.

Terminal control now uses a fixed target, zero reference velocities and zero
acceleration feedforward. Translation is `mass*(0.10*position_error - 0.65*velocity)`.
Attitude is `0.024*(bounded(0.40*rotation_error, 0.10) - angular_velocity)`.
The quaternion error is the shortest rotation in body coordinates. Transit rotation
uses a single rate command, capped by angle and braking capability, rather than
adding a second attitude command. Transit translation uses one bounded velocity loop.

Terminal entry requires distance <0.12 m and speed <0.04 m/s; exit uses 0.18 m or
0.08 m/s hysteresis. Judge mode always selects terminal feedback. Angular terminal
feedback also activates below 0.25 rad during transit. Near-target feedback bypasses
the additional command slew delay. Terminal allocation prioritizes angular correction;
all outputs retain the existing 0.12 N / 0.006 Nm caps and normalized joint budget.
These gains and that joint budget remain engineering assumptions, not calibrated fan limits.

## 2. Repair state estimation

Keep raw consecutive positions separately from the filtered position for the jump
check. Reset velocities, acceleration history and rotation history after a gap or
reseed. Make alpha-beta coefficients depend continuously on the configured filter
period. Estimate angular rate across at least 60 ms of quaternion history, then
apply a 25 ms low-pass filter. Quaternion sign flips do not produce rate spikes.
Velocity uncertainty uses innovation over the estimator window rather than treating
every innovation as a one-sample velocity error. It remains a heuristic diagnostic,
not a statistically certified error bound. Raw twist fusion stays disabled because
its full frame/timing contract has not been verified for the web simulator.

## 3. Recover locally and preserve judgement time

Movement reserves separate settling and judge windows. An approach timeout no longer
sets the global stop flag just because a three-second braking attempt failed.
Within 12 cm, use fixed-pose local settling rather than restarting the transit path.
A local retry can use its available leg budget up to the reserved judge window.
Existing geometric margins and velocity thresholds are retained; the short forecast
now also checks centering and roll. Communication loss and ambiguous judge results
still halt rather than risk replaying an uncertain action.

## 4. Replace the three-attempt mission abort

A failed checkpoint is excluded as the *next* route destination while other
non-deferred checkpoints remain. It stays in the planned route and is revisited.
When every remaining checkpoint has been deferred, begin another retry round.
Goal retries are also deadline-limited rather than fixed at three.
Route estimates remain advisory; an inaccurate remaining-route estimate no longer
throws an immediate mission-abort exception. Actual time and judge reserve still
bound each attempt. The planner remains a full-completion planner, not a proven
optimal partial-score scheduler.

The local judge's `handle_evaluate_checkpoint` imposes no checkpoint ordering.
Its `judge_finish` requires every checkpoint, including the goal checkpoint, to
have passed for goal success. This implementation does not skip that requirement.

## 5. Fix stopping and finalization

Recovery/emergency calls no longer increment the trajectory-generation counter on
every control tick. They publish damping commands with zero motion references.
Terminal stopping telemetry reports the low-speed kinetic/delay distance; conservative
uncertainty and clearance margins remain in physical boundary projection.

A separate source defect affected success finalization: the old node disabled feedback
before requesting mission finish, but the judge samples the goal again during finish.
The repaired node keeps the goal controller active through the finish call. It can
use the finish margin up to the hard mission limit, but never beyond it. The once-only
finish guard and bounded service wait remain in place.

## 6. Freeze uncalibrated adaptation

`adaptive_braking: false` now disables all learned dynamics overrides, not just one
braking branch. Use fixed configured mass/acceleration priors while establishing
reliability. No force, torque, speed or rate caps were raised. Unknown physical
boundaries remain disabled; checkpoint generator ranges are not treated as a flight
safety map. Physical fan calibration, a verified obstacle map and a sub-150-second
course result remain open work requiring simulator evidence.

## Verification completed

- Four executable C++ suites pass: judge geometry, route planner, grouped pose route,
  and control regression.
- Control regression covers noisy constant velocity/rate estimation, alternating
  quaternion signs, duplicate timestamps, gap resets, fixed terminal references,
  low terminal force, deferred first-route selection, actuator budget, and emergency
  generation stability.
- Twelve simplified closed-loop cases pass: three hypothetical inertias (0.01,
  0.02, 0.03 kg m²), two command delays (0.10, 0.30 s), near-target recovery with
  initial angular motion or 0.7 m transit with a compound rotation. Measurement
  noise is included. These are numerical regression cases, not Gazebo runs or
  evidence of an 8/8 score. The model omits real fan allocation, airflow, obstacles,
  transport, navigation bias, and the actual scoring geometry.
- The same regression suite fails against the preserved original V10 at the
  velocity-uncertainty check, and passes against the repaired source.
- Main translation unit syntax-check passes with declaration-only ROS substitutes.
  That checks C++ structure, not actual ROS APIs, linking or runtime behavior.
- Launch/package XML, configured parameter loading, archive paths, and archive
  source equality checked. Tests also run from a fresh extraction of the archive.

Run portable checks from `krpc_user` with `python3 tests/run_standalone.py`.
The small `tests/standalone` math adapter is only for non-ROS tests. Production and
catkin test targets use real ROS tf; the adapter is not on their include path.

## Required next simulator validation

Docker socket access was denied in this session, so no full catkin build or
ROS/Gazebo/web run was possible. Submit `users/kibo_v10_repaired.tar.gz` on the same
course/difficulty as the failing V10 run where possible. Check:

1. Startup log identifies `build=v10_repaired_20261221`.
2. CP8 angular rate settles instead of repeatedly reversing; qualification reaches
   `ok`, and the authoritative judge returns band 3.
3. Failures defer the checkpoint and allow other work, rather than aborting after
   the third attempt.
4. Goal feedback remains active until the finish service responds.
5. Confirm all checkpoint bands and final goal result in result.json. Only then
   tune travel speed and route-time estimates toward the 150-second target.
