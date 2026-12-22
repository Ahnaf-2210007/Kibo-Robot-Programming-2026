# V12 fixes and V13 implementation

Build: v13_integrated_20261222. The two deliverables are kibo_v12_fixed.tar.gz
and kibo_v13.tar.gz. V13 is the active source; V12 Reviewed is preserved under
users/version_backups/v12_reviewed. Older notes describe their named releases only.

## Step 1: V12 repair

One stopping-envelope calculation now supplies both terminal capture's safe reference
and the terminal mandatory braking requirement. Transit uses that same calculation.
This fixes the forward-reference/braking disagreement identified in the analysis.
The conservative response and reversal delay allowances are retained. The fixed V12
archive was built before adding V13's profiles and coordination.

## Step 2: Physical identification

calibrate_dynamics.py replaces the single-force-sample estimator with integrated
velocity-change regression, a delay grid, Huber-weighted regression, and a chronological
held-out partition. Separate run validation is supported. It retains independent
runs rather than merging their clocks. Repeated mirrored telemetry is deduplicated.
Diagnostics include direction and torque-conditioned observed braking statistics.
These statistics are evidence for review, not guaranteed safe braking bounds.

CALIBRATION_REPORT.json uses V12 and V11.2 for fitting and V11.1 for independent
validation. V12_CALIBRATION_REPORT.json is the single-run comparison. Coverage is
insufficient to establish twelve direction/torque braking bounds. Neither report
certifies higher speed, changes physical mass, or supplies a physical boundary map.
Enable enable_calibration_stream for 10 Hz telemetry instead of 4 Hz when collecting
additional evidence. This uses the existing bounded-rate ROS log stream; it is not
an unbounded per-control-tick logger. Publication and navigation times remain distinct.

## Step 3: Numeric calibration and profile integration

The node loads calibration fields from dynamics.yaml. Schema, finite numbers,
physical consistency, sample counts, distinct source/validation run identifiers,
validation residual, command-limit and wrench-model confirmation, twelve directional
braking bounds and verified boundary geometry gate higher profiles. A boolean or
arbitrary evidence label alone cannot pass. External review is still responsible for
the truth of supplied evidence; software cannot prove an uploaded record authentic.

Supported limits clip the requested Balanced/Fast profile to intermediate values.
Runtime selection falls back on low confidence, old navigation or terminal proximity.
The resulting Config reaches dynamics, the reference, braking and allocation; actual
numeric limits and the active profile are logged. The route estimator uses the loaded
capability, while its separate deadline reserve remains conservative. No calibration
means conservative operation; there is no unconditional permanent profile disable.

## Step 4: Stopping and capture

Shared stopping-envelope output distinguishes required force, capped reserve and
physical feasibility. Final allocation/publish checks still verify the actual command.
Capture retains V12 gains and bounded integral. Three substantial target-crossing
reversals activate conservative capture for the remainder of that target. Stall boost
retains its bounded duration/cooldown. Current-motion boundary projection is retained;
verified map clearance also limits the transit speed reference through the shared
stopping law. Unverified physical boxes are not invented.

## Step 5: Motion coordination and route costs

Arrival estimates include triangular/trapezoidal motion, measured linear/angular
momentum allowance and response delay. Allocation weights favor the longer component
outside terminal/JUDGE, with mandatory braking retaining its hard reservation.
Future-edge route estimates use the same duration model at rest. Grouped pose routing
and its existing robust qualification filtering remain in use. These are feedback
heuristics, not a proof of time optimality or a nonlinear optimizer.

## Step 6: Diagnostics and fallbacks

Telemetry reports actual profile, speed/acceleration/braking limits, linear/angular
arrival estimates, capture activity, braking reservation, physical deceleration and
commanded power. analyze_run.py reports overlapping activity durations separately
from the legacy exclusive display state. This avoids interpreting every BRAKE sample
as physical deceleration or hiding capture time behind BRAKE.

## Validation

Seven portable C++ suites plus analyzer and synthetic delayed-fit tests pass. Tests
include malformed/unsupported calibration, missing direction coverage, runtime
confidence/age fallback, activation with synthetic complete evidence, command limits,
terminal stalls, delayed rotation/translation and final braking reservations.
The main node passes a syntax check against declaration-only ROS stubs. XML/YAML,
launch/package content and fresh extraction are checked. No real catkin/Gazebo or web
simulator run was performed. Synthetic evidence in tests is never shipped as verified
calibration. Physical map verification and additional calibration runs remain external
prerequisites. The package is not a demonstrated sub-160-second controller.

## Run order

1. Keep the supplied V12 Reviewed result as baseline.
2. Submit kibo_v12_fixed.tar.gz if isolating the shared-envelope repair.
3. Submit kibo_v13.tar.gz for the integrated controller, initially conservative.
4. Compare matched normal/hard courses: eight Level 3 awards, goal, retries, margins,
   feasibility failures, overshoot and true overlapping capture/braking time.
5. Collect denser independent calibration runs and verify physical geometry/limits
   before populating verified numeric calibration fields.
