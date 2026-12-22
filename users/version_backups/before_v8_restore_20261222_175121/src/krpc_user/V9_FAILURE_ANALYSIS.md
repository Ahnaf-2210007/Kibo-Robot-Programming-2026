# V9 failure audit and repair

## What can be concluded

The website provided no log or result file, so the exact trigger of the latest
remote failure cannot be established. This audit found concrete source defects
and failure-handling gaps. The strongest explanation for the long-running job
is an aborted mission that never sent its finish event. It remains a hypothesis
for the remote run, not a recovered execution trace.

The repository runner's `rootfs/run.sh:watch_dog` waits for `FINISH_REPORT` or
`START_ABORT_FLAG`, otherwise it waits until its configured platform play time.
This is separate from the participant node's 300-second simulation deadline.
Stopping the control loop alone does not produce a finish report. The hosted
runner may differ from this checked-in implementation.

## Findings and changes

| Finding | Evidence and effect | Repair |
|---|---|---|
| Missing namespace brace in the original V9 | `pose_candidates.h` did not close its namespace. Subsequent headers and the node were compiled inside it. This was already fixed in the previous archive. | Retained the brace fix; included in the rebuilt package. |
| No finish event on failed missions | `mission_finished` was called only after every checkpoint and goal succeeded. Exceptions, timeouts, service failures and control faults skipped it. | Added a single finalization path that attempts the finish event on both success and failure, with explicit `mission_complete=0/1` logging. A finish event ends an attempt; it does not award checkpoints. |
| Process lifetime not bounded by mission completion | `run()` waited indefinitely for external ROS shutdown. A stopped controller could leave the process idle. | Replaced this wait with a supervisor that observes mission completion and faults, performs bounded braking, disables wrench output and shuts down the node. |
| No independent overall wall deadline | Mission time limits used ROS simulation time, which can progress very slowly. | Added a configurable 1,800-second wall-time watchdog, independent of the unchanged 300-second simulation limit. Cleanup adds at most the configured braking/service wait windows, excluding external ROS/OS failures. |
| Fragile startup timing | Mission start was delayed until estimator readiness. The estimator wait was only 15 wall seconds, and the controller treated a two-second clock pause as fatal. | Mission start is now requested before estimator warm-up; discovery allows 60 wall seconds, estimator readiness 120, and clock-stall detection 30. These avoid imposing a two-second pause limit on a slow simulator. |
| Wall-clock freshness could reject a slow simulator | Navigation was rejected after two real seconds even when simulation timestamps remained fresh. | Wall freshness is configurable at 10 seconds. Simulation-age checks remain unchanged, so old simulation-time feedback is still rejected. |
| Oversized translation requests could starve torque | With equal weights and normalized demands force=10, torque=1, the old weighted projection produced force=1, torque=0. Large position error could therefore suppress attitude correction. | Cap each requested block to its individual limit before joint allocation. The same example now requests 1 and 1, receiving 0.5 each at equal weights. Braking priorities and the joint normalized budget remain active. |
| Invalid estimator state could command braking from old derivatives | Recovery could compute wrench from stored velocity while the estimator was invalid after warm-up/reset. | Invalid-state output is zero and command slew history resets. Fresh valid recovery feedback still permits bounded braking. |
| Limited visibility while waiting | Detailed telemetry was tied to active control and simulation time. | Added a ten-second wall-clock heartbeat and explicit finalization/finish outcome logs; enabled line-buffered output. |

## Review of the remaining V9 components

| Area | Review outcome |
|---|---|
| Packaging and launch | Correct `catkin_ws/src` root; launch keeps the required package/node names and includes all four configuration files. No local compile-check substitutes are packaged. |
| State estimation | Timestamp ordering, derivative outlier checks, pose regression and optional verified-frame fusion remain. Covariance/confidence values are heuristics, not calibrated guarantees. |
| Dynamics estimation | Qualified-sample adaptation remains bounded. Response delay remains configured, not measured. No force/torque cap was raised. |
| Linear and angular trajectories | Measured-velocity handoffs, asymmetric profiles and synchronized timing remain. Feasibility is sampled and model-based, not a proof for physical fan dynamics. |
| Feedback, terminal control and allocation | Reviewed along with independent braking decisions; request bounding and invalid-estimate output were corrected as above. Physical stability still requires simulator results. |
| Planning and geometry | Grouped DP has compute budgets and fallback paths. Goal remains last. Verified-map checks are optional; no map is invented. |
| Checkpoint judging | Official geometry is unchanged. Velocity and predictive hold checks remain. Accepted lower bands are not retried for an unsupported upgrade. |
| Services and threading | Ordinary service calls and finish notification use bounded wall waits. An unknown service outcome is not blindly retried. A blocking ROS service transport may outlive the local wait in its detached worker; process shutdown closes the attempt. |
| Cleanup | Finalization is independent of `running()` so expiry/abort cannot suppress the finish attempt. Wrench is disabled before finish notification. The node does not claim physical rest without feedback. |

## Timeouts in the repaired launch

- Simulation mission limit: 300 seconds; ordinary work reserves two seconds for finishing.
- Performance targets: 150 seconds for up to eight total checkpoints; 185 for larger layouts.
- Overall mission wall limit: 1,800 seconds from receipt of the start command.
- Waiting for the start command / estimator initialization: 120 wall seconds each.
- Service discovery: 60 wall seconds; service response/finalization budget: 15 wall seconds.
- Clock stall: 30 wall seconds; navigation wall freshness: 10 seconds.

The wall limit can terminate a valid but extremely slow simulation before it
reaches 300 simulation seconds. It is configurable in `config/trajectory.yaml`.
These safeguards cannot stop a hosted job that never launches this node, cannot
connect to the finish service, or ignores its finish event.

## Validation and limitations

The entire C++ node passed `clang++ -std=c++14 -fsyntax-only -Wall -Wextra`
using local declaration-only substitutes for ROS/TF/messages/Boost. The twenty
headers also passed syntax checks. This catches C++ syntax, scope and many
internal interface mistakes, but does not validate the real ROS ABI, generated
message definitions, linking, or runtime behavior. Those temporary substitutes
are outside the repository and are not included in the upload.

Launch/package XML, configuration paths, archive bytes and V8 preservation were
checked. The simulator API and message packages remain byte-for-byte unchanged.
A full ROS/catkin build remains unavailable because local Docker socket access
was denied. No simulator or mission-performance test was run. The repaired
archive addresses identified defects; it is not a guarantee that all checkpoints
will pass or that the target time will be achieved.
