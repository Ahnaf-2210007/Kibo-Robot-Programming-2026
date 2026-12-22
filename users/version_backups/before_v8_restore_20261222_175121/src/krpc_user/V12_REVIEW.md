# V12 implementation review

The original V12 was not a complete implementation of the supplied plan.
The earlier completion summary overstated readiness of calibrated performance.

Fixed in this review:
- Stall boost could renew on every tick. It now lasts at most 2.5 seconds followed
  by a 1.5 second cooldown; reset clears its timers.
- Reference speed omitted the velocity uncertainty used by the mandatory guard.
  Both now use the same conservative envelope allowance.
- The full software reversal allowance had been removed without physical delay
  calibration. Restored the conservative allowance pending measured evidence.
- Fast terminal capture had no final braking reservation. Added a terminal-specific
  stopping margin and the existing post-allocation/publish verification.
- Calibration boolean plus arbitrary evidence string could unlock higher speed.
  Higher profiles now fail closed until a validated numeric calibration loader exists.

Remaining plan gaps:
- calibrate_dynamics.py is a rough diagnostic, not robust delayed regression. It
  does not establish directional/torque-conditioned guaranteed braking bounds.
- No validated calibration loader or continuous high-speed profile selection exists.
- Independent angular terminal transitions exist, but the proposed duration-based
  rotation scheduler and allocation policy are incomplete.
- Capture stages are implicit; oscillation-triggered baseline fallback is incomplete.
- Existing boundary checks are present, but a verified physical map is unavailable.
- Existing qualification telemetry exists; full judgement-interval minimum tracking
  and capture-specific integral saturation diagnostics remain incomplete.

Tests: six portable C++ suites and Python report test pass, including new bounded
stall recovery coverage. Main node syntax check uses ROS stubs, not a real catkin
build. The tighter stopping guards slow some synthetic cases; the 0.7 m regression
now qualifies around 17.1–17.6 seconds. No simulator performance claim is made.

Use kibo_v12_reviewed.tar.gz for the corrected review build. The prior submission
is retained as kibo_v12_before_review.tar.gz. Under 160 seconds is not established.
