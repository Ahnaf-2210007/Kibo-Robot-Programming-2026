# V12 combined implementation

V11.2 source and submission are preserved in users/version_backups/v11_2_braking.
Submit users/kibo_v12.tar.gz. Build marker: v12_combined_20261221.

The default mode combines fast capture with a shared reference/braking stopping
calculation. Capture gains, velocity and force limits are configured in controller.yaml;
the bounded integral and qualification thresholds are unchanged. Stall recovery has
a distinct distance gain and a time-limited boost. The controller uses an interior
holding region with uncertainty allowance, so it continues to drive inside the
scoring limit. Translation and angular terminal transitions are independent.

The mandatory braking reservation and final published-wrench audit remain active.
The shared envelope removes the ordinary software reversal delay from its model
because mandatory braking bypasses that slew. Physical response delay and navigation
age remain included. The actual actuator response still requires simulator testing.

Conservative, Balanced and Fast profiles are selectable. The latter two require
explicit calibration_verified, calibration_evidence, and a verified boundary map;
otherwise the package logs a fallback and uses conservative parameters. The offline
calibrate_dynamics.py script produces diagnostic estimates and never certifies a
profile. No boundary box or verification flag was invented. The V12 default therefore
runs at 0.18 m/s, 0.025 m/s² acceleration and 0.015 m/s² braking, with the new capture
and stopping logic. The 0.12 N and 0.006 Nm wrench limits remain.

Local checks cover six C++ suites, the Python report test, syntax using ROS stubs,
configuration parsing, package contents and fresh extraction. Synthetic cases are
not the web simulator. The <160 second target and eight Level 3 awards need an actual
matched-course submission. Keep V11.2 as fallback if V12 regresses.
