# Environment/PX4 evidence — 19 November 2026

Native host observed Ubuntu26.04.1, kernel7.0.0-43, GCC15.2, CMake4.2.3,
Python3.14.4, ROSLyrical. GPU RTX2050 + AMD integrated HawkPoint1, Wayland.
Full package/source/submodule/Python pins retained beside this report and infra/.
No host apt install, distro replacement, firmware flashing or physical motor access.

PX4 v1.17.0 d6f12ad1c4f70ad3230afd7d86e971421e02fef4 was built from source
with two compile jobs. Initial build completed but mixed system Jetty10.6 headers
and ROS-vendor10.5 runtime failed on a missing transport15 symbol at launch.
The bounded local correction rebuilt against only `/opt/ros/lyrical/opt/*_vendor`
CMake prefixes. All gz/sdformat cache paths now vendor. `native-build-vendor.log`
contains1141 successful steps; native-runtime-libraries.txt records loaded transport
and messages library paths. No system ROS/Gazebo package mutation.

Actual negative probes, retained:
- stock01: loader rejected mixed libraries (exit127).
- stock02: external launcher omitted PX4's server.config; physics clock ran,
  IMU/baro/mag had no publishers; PX4 health failed; flight refused no local state.
  Corrected launcher sources upstream sensor-system configuration.
- stock03 initial flight: forwarded QGC heartbeat incorrectly overwrote test state;
  corrected MAVLink source-system/component filter. INT32 parameter writes now
  use PX4's specified bytewise encoding.
- stock03/04 actual flight attempts: mode/arming accepted, no physical lift in
 10-second acquisition. Independent evaluator correctly reported static geometry.
  ULog diagnosis: initial absolute yaw caused saturated differential commands;
  use initial estimated heading. With balanced motors, deliberately capped .3m/s
  climb plus takeoff ramp needed longer to acquire thrust. A measured25-second
  bounded acquisition replaced the premature10-second test; no random tuning.

stock05/stock-flight05 then completed actual PX4 arm/takeoff/1.2m target/XY/yaw/land
and disarmed at73.96seconds wall. PX4 estimate peak horizontal speed .3061m/s,
translation approximately .4m, yaw approximately +.5rad. summaries are telemetry
only; no independent stock05 evaluator attached, so stock05 alone does not pass physics.
Stock06 is the explicit observer-coordinated repeat with an added5-second hover dwell;
its independent evaluator output is evidence/evaluator/stock-flight-06.
The native test is development GNSS-assisted x500, not GPS-denied mapping.
No Phase2 SLAM/estimator subsystem or autonomy implemented.

Lead-reviewed fidelity correction: upstream image optical-flow plugin published
quality−1 rate-limiter sentinel. infra/patches/0001 rejects invalid quality, zero
integration period and nonfinite flow before publication. Rebuild2/2 succeeded;
standalone simulator owner validates outputs. This patch is not physical firmware.

Fallback not selected after successful native state and flight integration.
Unprivileged user namespaces and bubblewrap probes succeeded; no isolated Ubuntu24
runtime is claimed built/tested merely from those probes. PX4's lack of documented
native26.04 host support remains an operational maintenance risk.

## Continued Phase1 integration

The earlier custom01 attempt had no magnetometer/barometer noise; repeated values
triggered PX4's stuck-data checks. It also enabled non-GPS fusion prematurely as
a test default. The lead constrained the final Phase1 custom flight baseline to
GNSS-assisted development physics, with actual simulated noisy GNSS observations;
GPS-denied EKF2 integration/mapping remains Phase2. No pose or external-vision
injection was introduced. Generic collider geometry/guards remain unchanged.

The generic bridge's default sensor temperature was288.15 while the message unit
is Celsius. Patch0002 sets15.0 Celsius; exact source diff and final binary hashes
are retained. This is a simulation source correction, not a hardware flash.

Custom02 was deliberately stopped before arming while the world magnetic field
was corrected from an unrealistic placeholder to SI Earth-field values. Installed
Gazebo10.5's magnetometer system still publishes legacy Gauss-valued numbers in
`field_tesla`; actual stock/custom samples verified this. Its native noise is
explicitly labelled Gauss, and PX4's matching legacy adapter was retained. No
speculative new magnetometer conversion patch was applied.

Custom03 readiness correctly rejected invalid/constant-position state. Raw NavSat
samples revealed that the installed Gazebo sensor applies horizontal noise in
degrees despite metre-oriented profile assumptions, causing kilometre jumps.
The simulation owner corrected the profile to an explicit9e-7degree deviation;
actual samples showed a sub-metre span. All negative observations are retained.

Custom04 was healthy and PX4 reported Ready for takeoff, but the test initially
misinterpreted legacy ESTIMATOR_CONST_POS_MODE. Pinned firmware source also sets
that bit for vehicle_at_rest, even when GNSS fusion is active. The lead-reviewed
probe predicate now requires63(valid attitude/velocity/position),256(active
horizontal aiding),512(active GNSS/auxiliary aiding), and rejects1024(GNSS glitch)
and2048(accelerometer error). Unit tests include true-at-rest and fake-only cases.
This corrects a test interpretation; no firmware health check is bypassed.

Custom05 completed normal arm/takeoff/5-second hover/0.4m bounded XY/0.5rad yaw/
land/disarm in79.07s wall. The independent evaluator owns physics proof; the
MAVLink summary is evidence/environment/custom-flight-05/summary.json. The final
custom06 repeat adds continuous freshness/state/fault gating and uses the same
recorded seed71 and exact world/model hashes. Runtime directories now must be
fresh: an actual attempt to reuse custom03 was rejected and its logs preserved.

Final native CMake Gazebo paths all resolve under ROS Lyrical vendor prefixes:
see native-cmake-gz-prefixes.txt. Updated native-binary-pins.sha256,
px4-source-status.txt and px4-source-patches.diff identify the final two-patch
source/binaries. Earlier stock06 had unrecorded default Gazebo seed and cannot
prove deterministic seeded replay. No Ubuntu24 isolated stack is claimed tested;
the already functioning native runtime does not require firmware substitution.

## Final custom flight and interrupt outcomes

- Custom05: complete normal sequence PASS79.0728s; generic guarded aircraft,
  explicitly GNSS-assisted development only. Independent physics is in
  evidence/evaluator/custom-flight-05; MAVLink estimate summary is adjacent to
  the flight log. Its hover NED altitude includes the initial estimated launch
  offset; the commanded rise is1.2m relative to that launch estimate.
- Custom06: final continuous-health guard regression PASS78.9415s, complete normal
  arm/takeoff/5s hover/bounded translation/yaw/landing and disarm. It used a fresh
  PX4 working directory, the same seed71 and byte-identical world/model hashes
  as05. Independent evaluator observed physical rise1.252m and final model z
  essentially equal to the initial0.075m, with translation about0.430m. The full
  aligned reviewer report owns the exact physical measures and sign conventions.
- Custom07: actual SIGINT at airborne hover exercised the repaired interrupt path.
  The probe continued heartbeat/telemetry, requested normal PX4 landing, and
  verified fresh on-ground state plus disarmed heartbeat within the20s bound
  (~14.6s after signal). Typed result ABORT_LANDED at66.7732s, expected child exit130.
  This is a successful safety regression, not a completed normal flight sequence.
  Result/command/PID evidence: custom-abort-07/result.json. Independent physics
  and an actual airborne forward-camera image are owned by validation.
- 39 static/unit checks passed (final-abort-static-regression.log), including
  per-bit valid/fake-only/glitch/accelerometer predicate cases. Runtime preflight
  rejected a reused evidence directory rather than inheriting parameters.
-05,06,07 launchers were stopped intentionally only after landed/disarmed ground
  records. Each parent recorded exit130 and child process exits0,0. The final
  read-only preflight proved lock and UDP14540/14550/8888 available; lead then owns
  the separate offline full-stack probe. A process-start or preflight result alone
  is never counted as flight acceptance.

No more functional changes were made after the07 safety regression. Sensor
fusion for GPS-denied mapping, TF, SLAM, autonomous navigation and mission logic
remain unimplemented and unauthorised. Real hardware, motor power and flashing
were never accessed. Native success is measured on this pinned experimental
host and does not change upstream host-support policy or establish hardware
flight readiness. QGC/DDS/offline combined results are recorded by lead.
