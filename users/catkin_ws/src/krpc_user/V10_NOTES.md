# Current status

The active source now includes the 2026-12-21 repair. See `V10_REPAIR_NOTES.md`
for changes, validation limits and the next simulator checks. The text below
describes the original V10 implementation, before this repair.

# V10 implementation and V9 flaw analysis

V10 starts from the repaired V9 source. The V9 upload remains preserved as
`users/kibo_v9_repaired.tar.gz`; no V8 or simulator API files were edited.

The observed V9 result was 7/8 Level 3 checkpoints in 299.46 simulation
seconds. CP12 reached about 3 mm position error but did not trigger judgement.
The exact failed predicate for each sample was not logged, but V9's one-second
uncertainty prediction alone could exceed the 30 mm goal tolerance. V10 removes
that impossible gate and reports every rejection class at most once per second.

| V9 flaw | V10 approach |
|---|---|
| Goal not judged despite accurate measured pose | Check measured Level 3 position, centering and roll margins, attitude, filtered velocity, and a 0.20-second drift forecast. Do not add uncalibrated velocity uncertainty to the pass/fail threshold. Keep strict goal position and dwell settings. |
| Twelve-second progress watchdog rejected holding | While inside scoring region, keep the qualification window running. Only transit outside that region can trigger the no-progress watchdog. On near-target movement timeout, try local qualification and judgement without starting another full leg. |
| Brake override opposed time-based trajectory | One state-feedback velocity envelope produces acceleration and normal braking continuously. Safety overrides remain for genuine overspeed and emergency recovery. Rotation follows an independent angular stopping envelope. |
| Conservative measured-velocity handoff and synchronized stretching | The live controller no longer schedules a fixed-time profile; translation and rotation run concurrently to their own measured-error envelopes. Legacy trajectory modules remain packaged for reference but do not drive live control. |
| Noisy short-window velocity | Replace short-history regression with a bounded alpha-beta position/velocity update and smoothed quaternion angular rate. Raw navigation twist remains disabled until frames and timing are verified. |
| Position force request saturated and suppressed torque | Preserve individually bounded requests and weighted shared allocation. The shared force/torque budget remains an engineering constraint until physical actuator limits are verified. |
| Optimistic routing | Start route-time scale at 1.15 with wider variance; learn class-specific clean-leg time as before. This may be imperfect because the motion model changed. |
| Opaque qualification failures | Log `V10_QUALIFY` with the rejection reason and actual pose error. Existing periodic wrench and state telemetry remains. |
| Mission abort could leave process running | Preserve repaired V9's bounded finalization, wall watchdog and finish notification. |

No increased force, torque, velocity, or assumed physical boundary map was
introduced. The configured nominal acceleration/braking remain priors, not
identified physical guarantees. The 150/185-second targets remain experimental;
V10 first aims to complete 8/8. The Level 3 margin and actual judge response
stay authoritative. A failed or ambiguous judge action still cannot be blindly
replayed.

Verification: the main C++ translation unit and headers were syntax-checked
with declaration-only local ROS/TF substitutes; XML/configuration and archive
contents were checked. The full ROS/catkin build and web simulation were not
run here. Performance, physical response, and the true judgement dwell need
confirmation from the next web result.
