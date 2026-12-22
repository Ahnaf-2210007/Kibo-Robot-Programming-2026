# V11.2 — predictive braking only

Implements the final recommendation in Pasted text(20261221-143518).txt.
V11.1 remains the reliability baseline; its submission and full source are saved
in users/version_backups/v11_1_reliability/. Submit users/kibo_v11_2.tar.gz.
Startup marker: build=v11_2_braking_20261221.

## Changes, in order

1. Compute measured closing velocity and a local stopping envelope, including
   position/velocity uncertainty, navigation age, physical response delay and normal
   force-reversal slew time. Braking can activate below the global speed limit.
2. Calculate necessary braking force from remaining distance after delay. If that
   distance is nonpositive or force exceeds 0.12 N, mark the stop physically
   uncertified and command bounded braking. Do not claim a guaranteed stop.
3. Reserve closing-axis braking force after weighted allocation. Reduce competing
   torque within |F|/0.12 + |torque|/0.006 <= 1. Lateral force may damp motion but
   cannot add kinetic energy during mandatory braking.
4. Restore and verify the reservation after slew and shared-budget scaling.
   Mandatory braking may bypass software slew, never physical force limits. The
   envelope conservatively includes the normal software reversal duration.
5. Audit the exact body-frame WrenchStamped values immediately before publishing
   /ctl/wrench. This verifies submitted commands, not actual actuator response.
6. Log required/reserved/delivered braking force, effective delay, safe speed,
   physical feasibility and command verification. Signed leg-plane error plus
   lateral position error distinguish plane crossing from total target error.
   The analyzer counts command shortfalls, uncertified stops and positive power.

The guard applies throughout transit/approach until the existing low-speed terminal
latch engages. CAPTURE/HOLD/JUDGE remain unchanged. Recovery and emergency control
retain priority. BRAKE with reason mandatory_predictive_braking means a force
reservation is active; velocity_envelope still only indicates a reduced reference.

## Preserved

Estimator, quaternion math, terminal capture/integral, angular controller,
qualification thresholds, mission budgets, commitment, retries, goal handling,
route model and all four configuration files are unchanged. Force=0.12 N,
torque=0.006 Nm, speed=0.18 m/s, acceleration=0.025 m/s², braking=0.015 m/s².
No calibration or boundary-verification flag was enabled. Capture tuning and
faster profiles remain later stages, as directed by the attachment.

## Validation and limitations

Six portable C++ suites and one Python analyzer suite pass. New coverage includes:

- Local closing speed of 0.08 m/s triggering braking below the global speed cap.
- Competing torque, rotated body frames, lateral damping and force-slew corruption.
- Impossible stopping distances, moving away, zero distance and stale navigation.
- Twelve simplified coupled translation/rotation cases: 0.777, 2.928 and 4.769 m,
  0.10/0.30 s command delay and two inertia values. All reach qualification, with
  maximum signed overshoot about 1.52 cm in these synthetic cases.
- Existing ten disturbance/deadband capture cases and twelve noisy controller
  regressions remain passing. Terminal-only results are unchanged.

The conservative guard slows the existing synthetic 0.7 m transit cases from
roughly 13.1–13.8 s to 15.7–16.5 s. This does not demonstrate a mission speedup.
The new tests do not reproduce the real CP3 navigation/actuator history. Actual
overshoot, eight-checkpoint reliability and under-160-second completion need a
matched-course simulator run.

The main node is syntax-checked with declaration-only ROS substitutes. XML/YAML,
launch references, archive contents and extracted-package tests are checked.
No genuine ROS/catkin build or web-simulator run was performed.

## Next run

Submit on the V11.1 course where possible. Check eight Level 3 awards, goal success,
signed overshoot below 5 cm, mission duration and per-leg capture/braking times.
Confirm zero braking command shortfalls. Physically uncertified braking samples
require investigation even if command reservation passes. Keep the result ZIP.
Do not enable faster profiles based on portable tests alone.

Run from catkin_ws/src/krpc_user:

```bash
python3 tests/run_standalone.py
python3 scripts/analyze_run.py /path/to/results.zip --output /path/to/analysis.json
```
