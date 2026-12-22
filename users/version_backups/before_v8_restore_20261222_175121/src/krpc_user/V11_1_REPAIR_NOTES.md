# V11.1 stabilization — repair of the V11 failure

This release follows Phase 1 of the supplied V11 failure analysis. It restores
V10 Repaired as the active movement/planning baseline and adds targeted reliability
repairs. It does not activate the integrated V11 performance roadmap again.

The failed V11 submission and complete source snapshot are preserved in
`users/version_backups/v11_integrated/`. The original `users/kibo_v11.tar.gz` and
`users/kibo_v10_repaired.tar.gz` are unchanged. The new submission is
`users/kibo_v11_1.tar.gz`, with startup marker `build=v11_1_stabilized_20261221`.

## Fixes applied in order

### 1. Restore the successful baseline

Restored V10 Repaired's estimator, transit control, angular controller, allocator,
route-time model, route planner and pose candidates. Force/torque/speed limits and
qualification thresholds are unchanged. The failed V11's predictive-braking,
rotation-coordination and faster-profile modules are archived, not active.
The performance target remains 160 seconds; the hard limit remains 300 seconds.
The objective for this release is reliable completion, not a promised speed record.

### 2. Separate CAPTURE from HOLD

Entering the 12 cm terminal vicinity no longer necessarily means zero reference
velocity. A new CAPTURE phase drives a bounded velocity toward the target while
keeping the baseline angular feedback. The capture velocity is limited by remaining
distance, the conservative stopping envelope and a 0.025 m/s cap. Capture force is
limited to 0.060 N, still inside the existing total wrench envelope.

HOLD entry requires distance below 75% of the effective position tolerance, valid
current scoring geometry, and low linear speed. Its exit uses 95% of that tolerance
or invalid geometry/motion. The effective tolerance accounts for the checkpoint's
actual Level 3 radius, configured margin, goal tolerance and command-pose offset.
Judgement uses zero reference velocity and the original angular controller.

A bounded translation integral (maximum 0.025 N) supplies disturbance rejection.
It freezes during judgement/high-speed motion, resets on a new target or invalid
state, and rolls back an update if allocator clipping prevents its realization.
The existing HOLD PD is retained with this bounded correction added. This is a
functional change to terminal translation, not a claim that the old low-force law
was sufficient.

### 3. Implement real position recovery

A near-target stall requires less than 1 mm progress for over two seconds, low
speed, and position outside the capture-entry region. It enables a bounded capture
boost (at most 0.035 m/s and 0.065 N). A local recovery explicitly requests CAPTURE;
it does not just reset the target and repeat the same weak HOLD behavior.

The capture integral and stable orientation are preserved during a local recovery
of the same target. Position rejection during ordinary transit no longer activates
a recovery classifier. The baseline linear and angular damping loops still handle
motion errors independently.

### 4. Replace infeasible leg budgeting

The new budget separates expected motion, existing-momentum redirect time,
expected capture, expected judgement latency and a margin. The 8 s judgement hard
timeout is not subtracted from every leg as if it were normal judgement duration.

A leg is rejected before issuing a target when its estimated required time exceeds
available time or its motion cannot fit the motion timeout. An accepted motion
window is at least the estimated motion plus redirect time. A reserve for the
*entire remaining route* can no longer collapse every movement to eight seconds.

Example regression: 40 s predicted motion with 22 s total available is rejected.
With enough time, it receives at least 40 s of motion allowance, plus separate
capture/judge allowance. Negative and expired windows are also rejected.

Expected capture is initially 8 s for ordinary checkpoints and 10 s for the goal.
Expected judgement is the bounded observed mean plus margin; actual action waits
still obey the hard action timeout and remaining committed leg/global deadlines.
These estimates require tuning from simulator results; they are not physical
minimum-time certificates.

### 5. Commit to feasible legs and stop retry cycling

No whole-set `deferred.clear()` retry rounds remain. A failed checkpoint is eligible
for one reconsideration only after another checkpoint is scored and its new approach
is at least 25% shorter. This per-checkpoint rule does not abort other feasible work.

Once a target is accepted, it remains active through its motion/capture allowance.
A 15 s no-progress watchdog applies outside the terminal vicinity; terminal stalls
use active capture instead. Navigation/safety faults and real deadlines can still
interrupt a leg. Before a different target is selected, the measured linear and
angular momentum contribute a conservative redirect-time allowance.

If the full route is estimated infeasible, select the shortest affordable next leg
while preserving a goal reserve. This is a legal partial-completion heuristic, not
an optimal score solver. If no affordable objective remains, do not set new targets
and spin through impossible attempts.

### 6. Enforce goal reserve without misreporting completion

The reserve for travel/capture/judgement at the goal now reduces available time for
an ordinary leg. It is no longer only a log message. When ordinary work is no longer
feasible, attempt the goal checkpoint if that leg fits.

The inspected local judge allows checkpoint evaluation in arbitrary order, but
full goal success at finish requires every checkpoint, including the goal CP, to
have passed. Thus reaching the goal with missing checkpoints is explicitly reported
as incomplete. Feedback remains active during finish evaluation even for a scored
partial-goal attempt; no missing checkpoints are counted as complete.

### 7. Retain useful diagnostics

Transferred normalized qualification margins and the offline result-analysis tool.
Telemetry includes signed path error, signed force/power, capture/stall state,
learned correction, requested/allocated/published wrench, measured/model acceleration,
leg time and explicit feasible/infeasible budget records. Logs use `V11_1_` prefixes.

## Validation

Five C++ suites and one Python report test pass locally. New tests cover:

- Stationary starts at 4.5 and 5 cm with a constant 0.016 N opposing disturbance.
- The same starts with a hypothetical 0.018 N actuator deadband.
- Command delays of 0.10 and 0.30 s; ordinary 4 cm and goal 3 cm limits.
- Capture/stall transitions, integral bounds, reset, allocator anti-windup and
  holding position throughout a simulated one-second judgement window.
- Position-correct/high-angular-rate behavior without translation commands.
- A 40 s leg with only 22 s available, negative/expired windows, momentum costs,
  feasible partial selection, no feasible partial selection, and bounded retry eligibility.
- The retained 12 simplified transit/angular-control regression scenarios.

All ten capture scenarios reached the robust test qualification region in about
2.8–4.1 s. These disturbances are hypothetical reproductions of plausible plateau
mechanisms, not an identification of the actual simulator's low-speed behavior.
Some deadband scenarios continue making small corrections inside the allowed region;
the tests do not prove perfect station keeping.

The main C++ translation unit passes a syntax check using declaration-only ROS
substitutes. XML/YAML, archive paths and extracted-package tests are checked.
Docker socket access is denied, so a real ROS/catkin build and web-simulator run
were not performed. Passing these tests is not evidence of an 8/8 mission result.

## Next simulator check

Submit `users/kibo_v11_1.tar.gz`, preferably on the failed V11 course. Verify:

1. CP6/CP10-like 4.5–5 cm plateaus enter CAPTURE and continue moving inward.
2. Accepted legs log realistic `motion_window` values; there are no repeated 8 s
   windows for 25–50 s predictions and no negative movement windows.
3. A failed checkpoint does not trigger repeated automatic retry rounds.
4. All eight awards are Level 3, goal success is true, and judgement holds stay valid.

Keep higher-speed tuning and predictive-braking integration deferred until this
stabilization release demonstrates reliable completion. The physical boundary map
remains unverified/disabled rather than being invented.

Portable checks and analysis from `catkin_ws/src/krpc_user`:

```bash
python3 tests/run_standalone.py
python3 scripts/analyze_run.py /path/to/results.zip --output /path/to/analysis.json
```
