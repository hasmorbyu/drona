# DRONA Decision Register — v1.0

The following summarizes the owner's approved planning choices and clear provisional engineering defaults. Do not reinterpret a provisional implementation assumption as actual physical hardware.

## CONFIRMED
D01 DRONA name; D02 NIDAR digital-twin full mission; D03 owner responsible for all programming; D04 Gazebo; D05 generic configurable quadrotor first; D06 competition-like indoor maze; D07 modular complete autonomous platform; D08 physical-hardware-level digital twin later, competition realism first; D09 existing world first, then configurable NIDAR arena; D10 PX4 primary flight firmware; D11 ROS 2 as middleware; D12 native target Gazebo Jetty with compatibility-gated override; D13 SLAM Toolbox 2D map; D14 Frontier exploration baseline; D15 shared clearance-aware A* global planner; D16 existing GCS plus development debugging; D17 progressive realism; D18 replaceable interfaces; D19 phased approval; D20 Pixhawk 6C Mini; D21 Raspberry Pi 5; D22 Holybro PMW3901; D25 downward rangefinder requirement; D26 DRONA-FRONTIER; D27 faithful engineering completion of original V7; D28 paired controlled comparison; D29 six phases; D31 original V7 hierarchy preserved; D32 local Control Center; D33 separate development/competition modes; D34 deterministic seed; D35 mission state machine; D36 fixed algorithm per mission; D37 concurrent mapping/perception; D38 return reserve; D39 automated paired benchmarking; D40 recordings/events; D41 history; D42 truth isolation; D43 desktop-first UI; D44 multiple distinct maze worlds; D45 random competition-compliant mazes; D46 novel holdout testing.

## PROVISIONAL DEFAULTS (approved freedom to improvise)
YDLIDAR X4 Pro + generic Pi Camera retained from original electronics draft; exact model and mounting open. Downward generic rangefinder (model open). Guarded width 0.35 m, mass 1.5 kg, cruise 0.3 m/s, test max 0.5 m/s, altitude 1.2m, occupancy 0.05m, extra clearance 0.15m, forward 720p/15FPS, velocity-setpoint guidance, EKF2 local odom, map/odom separation, QGC custom layer, SQLite results+ROS bags, V7 node match initial 0.30m/20°. Actual flight constraints require measurement. Native host versions preferred but PX4 native 26.04 support not established.

## COMPATIBILITY RESOLUTION (2026-11-19)
Documentation review demonstrates official PX4 Pixhawk 6C Mini support, PX4 Gazebo Harmonic/Ionic/Jetty support on Ubuntu 24.04 and official PX4 ROS2 Jazzy recommendation; does NOT demonstrate native PX4 on Ubuntu 26.04. ArduPilot supports Pixhawk board but Gazebo docs focus Garden/Harmonic, so switching does not solve the Jetty/26.04 issue. Owner requested shift to ArduPilot if PX4 incompatible. **Current verdict: retain PX4, attempt native bounded probe, fall back to cohesive Ubuntu 24.04/Jazzy/Harmonic/PX4 runtime.** This runtime fallback is a documented version-target exception, not firmware change. Only if BOTH PX4 paths fail is ArduPilot evaluated in equivalent supported stack, with user approval before production firmware switch. No local execution was performed during planning.

## OPEN / HARDWARE DEPENDENCIES
Exact camera, downward rangefinder, ESC, motor, frame, battery, power module, connector pinout, communication/video link performance, final Pi 5 image/thermal budget, V7 thresholds tuned from tests, collision and estimator acceptance safety thresholds. They must not block provisional simulation design, but cannot be claimed validated.

## DEFERRED
Real physical drone build, hardware flight testing, high fidelity 3D sensors, multicopter fleet/swarm, advanced learned exploration, external cloud integrations, HIL until separately approved.

## NO SILENT CHANGES
Prior confirmed PX4, SLAM Toolbox, A*, dual exploration, V7 preservation, multi-maze testing are protected. To change one: document reason, user-visible impact, alternatives, evidence and owner approval. Routine dependencies and simulation-only provisional params can be chosen by agent if logged.

## Phase 1 implementation decisions — 2026-11-19 (in progress)
- D47: Initialized local Git because directory had no repository; preserved original source bytes and recorded reference SHA256s. Parallel owners have disjoint directories; lead additionally owns infra/provision_dds.sh, infra/provision_qgc.py and infra/qgc_sim.py by coordination. No shared file concurrent edits.
- D48: Native provisional pins: PX4 v1.17.0 d6f12ad1c4f70ad3230afd7d86e971421e02fef4; ROS Lyrical vendor Gazebo10.5.0. Host also has newer system Gazebo packages. Initial stock launch failed from system transport15.1 headers/library vs vendor15.0 runtime. One clean vendor-prefix rebuild selected; no host package replacement or PX4 source patch. Native acceptance still pending.
- D49: PX4 sensor plugin requires scoped Gazebo flow/down-range topics. Explicit ROS observation remapping preserves /drona public API; no truth bridge. See interfaces/phase1.md amendment. Down-range transport is one-ray LaserScan, not a falsely claimed ROS Range conversion. Camera images use Gazebo +X convention; optical-frame TF remains unimplemented and must be validated before mapping.
- D50: Stock QGroundControl v5.1.5 provisioned locally from official release; SHA256 verified against release asset digest. Separate simulator configuration disables serial/USB/RTK/ZeroConf autoconnect. This is Phase1 telemetry connectivity only; custom competition GCS deferred.
- D51: DDS side uses Micro XRCE Agent2.4.3 in private prefix and px4_msgs release/1.17 revision86d8239e962f6939e05c3737784f60c02fa884db. Eight used state/control/sensor message files byte-match firmware source. Runtime exchange not yet proven. Agent dependency libraries remain scoped to its process, never exported into ROS/Gazebo.

- D52 (Phase 1 integration review): custom aircraft flight uses an explicitly labelled GNSS-assisted DEVELOPMENT sensor baseline, matching the mandated stock smoke test. GPS-denied EKF2 integration is Phase 2; unvalidated non-GPS fusion settings used during a rejected custom readiness attempt are not the operational default. Simulated GNSS is a noisy sensor, never a Gazebo pose bridge. No competition/GPS-denied claim follows from development flights.
- D53: native camera rendering was ~15Hz but initial ROS transport dropped 720p frames. Process-local 64MiB shared-memory transport profile `interfaces/fastdds-local.xml` fixes the measured bottleneck without host sysctl changes. Strict all-five-stream tests passed independently on both production worlds. Config is scoped to local simulator use.
- D54: small recorded PX4 simulation patch initializes barometer/magnetometer temperature in Celsius (15.0), matching PX4 message units; upstream 288.15 was Kelvin. Generic sensor models also require nonzero measurement noise so PX4 stuck-data checks remain enabled. No health-validator bypass is permitted.
- D55: magnetic units were checked against actual installed runtime, not inferred from a protobuf field name. The world magnetic field is SI Tesla, matching the stock reference. Installed Jetty10.5 magnetometer system emits legacy Earth-field-scale Gauss despite `field_tesla`; recorded raw samples establish this. Preserve the pinned PX4 legacy adapter and label configurable noise in native Gauss. Re-probe on any Gazebo version change; no unmeasured adapter patch was applied.
- D56: actual NavSat probe found horizontal noise applied in degrees. Replaced ambiguous metre-labelled horizontal config with 9e-7deg, independent0.1m vertical and0.05m/s velocity defaults. Thirty measured samples show ~0.33m latitude/longitude spans and0.113m vertical standard deviation. This is a provisional development sensor profile, not a hardware accuracy guarantee. Rejected high-noise readiness attempts remain recorded; no aircraft was armed with invalid estimates.
- D57: corrected the development probe's estimator flag interpretation against pinned PX4 source. At-rest bit128 alone is not proof of fake position; this firmware sets it for a stationary aircraft even with GNSS aiding. Tests require all state-valid bits63, active horizontal aiding256 and GNSS/external-position aiding512, and reject glitch/inconsistency flags. No auxiliary-position publisher exists in this stack. Continuous freshness/finite-state checks inhibit flight on stale or invalid telemetry; this is test-only safety, not a Phase3 mission controller.
- D58: Phase1 test-pilot interruption must request controlled PX4 landing and verify fresh ground/disarm telemetry before closing the link. Airborne SIGINT was actually tested; successful abort returns130/ABORT_LANDED rather than falsely counting a completed normal flight. SIGTERM uses the same implementation. This is simulator development-test behavior, not certification of physical emergency-stop/recall semantics.
- D59: selected native runtime passes Phase1 gates and is retained experimentally. Full stack offline02 verifies sensors, PX4 DDS state and QGC receipt with only loopback/no external route. Offline01's missing saved unarmed log remains failed evidence; recording capture now ties the actual temporary file to the owned QGC PID. Dependency provisioning may use the internet, runtime verification does not require it.
- D60: Phase1 acceptance passed within documented development limits. Stop for owner review/Phase2 approval. GNSS-denied mapping, algorithm work, custom competition GCS and hardware operation remain unauthorised.

Phase 1 implementation checkpoint: `471307f432ae768546710b72ff300001d4e0e519`. Subsequent report-only commit records the identifier; no functional changes follow acceptance.

## Phase 2 authorisation — 22 November 2026
D61: Owner authorised Phase2 localisation/mapping only. Explicit owner permission is required for every future Git commit/push/GitHub write; no automatic checkpoint is allowed. D62: Preserve GNSS-assisted Phase1 baseline and introduce distinct no-NavSat, no-GNSS-aiding Phase2 profile. No simulator truth or SLAM correction is injected into flight estimation. Contracts and ownership in interfaces/phase2.md.
D63: Measured native DDS source time was converted to epoch time by XRCE. Phase2 disables its optional timesynchronisation via UXRCE_DDS_SYNCT=0 and verifies raw source stamps against simulation clock. No receipt-time substitution.
D64: Measured Gazebo magnetic world system requires the fixed public geodetic environmental reference. Permitted for magnetic synthesis only; no NavSat sensor/plugin or GNSS/external-pose aiding. This refines the initial no-geodetic-metadata assumption, not the no-GNSS requirement.
D65: Phase2 measured source-cadence/units corrections are recorded in interfaces/phase2.md. DDS source flags rate_limit5Hz is only ceiling; pinned EKF2 sends~1Hz/onchange, so flagsmaxage1.25sim/2wall (high-rate state remainsstrict). Photometric texture uses realfloorplaneUVs and physical0.20m landinggear clearance. Rangeorientation follows testedupstream splitmount.
D66: Image-only regression proved zero-variance inlier comparison bug; patch0003 changesstrictcomparisontoinclusive, acceptsactualstationarytracks butstillrejectsblankimages andpreservestranslatedflow. OpticalFlow source8758bd5567aadf2f8ab5deee97701d2c495d0756 pinned. Probe06 physicallyflew/landed but retainedFAILbecausewallclockstall exceededboundedlandingverification; recoveredcleanupverifieddisarm. Do not relabel aspassednormalflight.
D67: First labelled calibration measured~0.18m short-return drift and showed static landinggear occlusion in flow images. Before freezing formalcriteria, test a physically lower flowcamera(-.23m bodyZ), wider(.09m) skids at-.31m and groundcontactheight.32m; actual flowworkingheight.09m. Rangefinder groundclearance.275m is supplied as EKF2_MIN_RNG, matching actualgeometry rather than old.03m. Phase1 model unchanged. This is provisionalsimulationgeometry, not confirmedhardwaredesign. Formal5-scenario validation has not begun; preserve both calibrationprofiles/evidence.
D68: Calibration02 correctly latched an EKF reset during final descent/ground contact, stopped odometry/TF and required clean map restart. Root orchestration must distinguish this from continued XY navigation: once the development pilot is already in PX4LAND, preserve the fault evidence and allow independent bounded ground/disarm verification; do not relabel localisation healthy or resume XY. Any loss while progressing still aborts. Calibration03 was deliberately interrupted before flight after a launcher-edit syntax error; retained as interrupted, not accepted.
D69: Wide inherited80degree optics and weak near-ground features produced takeoff drift. Phase2 now uses pinned upstream flow-camera42degree field of view and physical multiscale textured-floor albedo (2.5mm–20cm marks); no flow scale adjustment, quality fabrication or true velocity input. Calibration05/06 refused arming with insufficient flow; calibration07 measured0.075m odometryRMSE and0.053m mapped-wallp95. This favourable floor condition requires a separate uniform-floor negative test; actual PMW3901 hardware fidelity remains unverified. Freeze tests/phase2_acceptance.json before formal five-scenario runs; thresholds are provisional simulation data quality, not navigation safety certification.
D70: Independent review requires explicit fresh map/TF health and passed ROS sensor validation before development XY progression; stop movement via controlled LAND on failure. Bounded valid-PX4 bootstrap takeoff/hover is permitted. Verify actual test flight-limit parameter values before arming. Evaluator must cover the complete flight and prescribed physical maneuver endpoints, not a short stationary subset. Preserve per-run resources/hashes and reject reused evaluator basenames. These are Phase2 test-infrastructure safeguards, not a Phase3 mission controller.
D71 (in progress): Offline180degree turn testing exposed substantial false optical translation from upstream mean tracked-feature displacement. Actual-library image-only pure-rotation fixtures reproduce it even at low yaw rates, with falsely reassuring high tracking quality. Replace the measurement with robust projective flow evaluated at the calibrated focal point, deriving quality from actual geometrically consistent image tracks. This is an explicitly labelled simulation-sensor engineering correction, not an estimator bypass or claim about proprietary PMW3901 internals. No truth, altitude or known-maze data enters the measurement. Preserve failed offline01 and pre-correction maze results; repeat common-stack five-world/negative/offline tests without relaxing frozen criteria before acceptance.
D72: Corrected-flow suite passed M01/M02/M03/M06 but M08 failed after nearing a wall. The manual route was authored relative to public initial forward/left axes while its old conversion assumed raw odometry ENU. Measured initial sensor-heading offset accounts for0.214m lateral target difference at4.8m, not all remaining drift. Add explicit launch_aligned_enu test-plan frame, freeze initial SENSOR yaw/origin, rotate manual offsets only, and retain legacy behavior/bytes for reproducibility. No SLAM navigation feedback or truth enters the pilot. Independently adjust evaluator endpoint-frame interpretation. Preserve failed run; repeat all five and offline checks with unchanged accuracy/goal-error limits. This is development fixture calibration, not Phase3 navigation.
D73: Measured early ground flow loss/reset occurred after122 odometry samples had already been published and13.54s before a later arm command. Withhold FIRST odometry/TF until simulation clock≥5s and≥2continuous source seconds of validated, reset-stable data; invalid input/gaps reset only the unpublished candidate. Any post-publication estimator reset still permanently latches and requires clean-map restart. Current ground-flow profile requires a fresh healthy map and passed ROS sensor check BEFORE arming, throughout prestream and immediately beforeARM. Freeze manual launch origin/yaw after convergence. Track arm requests so a delayed heartbeat cannot cause cleanup to omit LAND. Actual ROS replay and pilot regression tests verify these changes; no fake state or published-frame reset is allowed.
D74 (under physical verification): A failed ring run returned within0.021m but accumulated0.404m odometry error after touchdown. Raw logs show two4ms~14g contact samples, subsequent optical-flow innovation rejection and velocity reset, while physical pose had settled. EKF2_MIN_RNG=.275 was not clamping and matches documented ground range reading; leave it unchanged. Source+ULog also confirm LAND_ALT3=1.0m/CRWL=.3m/s; do not tune from assumed defaults. Probe Phase2-only physical IMU sampling1000Hz matching1ms physics, keep250Hz PX4 integration and preserve Gaussian white-noise PSD by doubling per-sample gyro/accel sigma. No clipping/filtering/truth injection or accuracy-limit changes. Initial actual ring probe passes all frozen gates with finalXYerror0.00283m; full five-world/offline/fault repetition remains required. Phase1 model is unchanged.

### Phase 2 verification resolution (current candidate)
D70 bootstrap wording is superseded by D73: with the validated ground-flow
profile, failed mapping never permits arming. A later loss allows only controlled
LAND/ground-disarm verification, preserving degraded evidence.

D71 correction is implemented, actual-library tested and rebuilt with its
dependent plugin. D74 physical IMU candidate passes the same frozen five-world
matrix (`phase2-acceptance-01`), with ring finalXYerror0.008764m and nine actual
loop closures. No numeric criterion, range-minimum or landing parameter was
relaxed. This supports the tested profile; it is not unique-cause proof of every
old contact failure or exact hardware fidelity. Low-texture and DDS-loss repeats
on the same profile both pass their expected-negative checks while the runtime
results correctly remain FAIL. Final offline/release status is recorded in
docs/phases/PHASE2_REPORT.md. Earlier failed runs and decisions remain unchanged history.

D75 (Phase2 verification boundary): The final current-profile offline mapping/yaw
run passes full frozen accuracy, all ten goals, all four physical turn endpoints
and loopback-only/no-route evidence. Five-world runtime/accuracy, current
low-texture/DDS-loss expected negatives, Phase1 regression and provenance/cleanup
also pass. Retain the experimental native PX4 stack for this verified simulation
envelope. Do not infer navigation/hardware safety or official Ubuntu support.
Phase2 implementation is verified within documented limits; STOP for explicit
owner review/Phase3 approval. No Git checkpoint/publication is authorised.


D76 (23 November 2026, checkpoint sequencing): Owner explicitly requested a local
Phase2-only commit before starting Phase3. Stage verified Phase2 source, tests,
docs and retained evidence, excluding initial Phase3 work. This is a one-time
checkpoint permission, not permission to push or automatically commit later work.

D77 (23 November 2026): Owner explicitly authorised Phase3 shared safe navigation.
Earlier Phase3-stop wording is historical. Phases4–6 remain unauthorised and all
Git writes still need separate explicit permission. Keep tested native PX4/SLAM
stack and separate Phase1/2 baselines; add one shared live-map planner/guidance/
safety path with explicit development goal tests, not exploration or mission code.
Contract and controlled file ownership are in interfaces/phase3.md.

The requested Phase2-only local checkpoint is `2906110c11933df23b4aa74764298ed857b65c51`; verified no Phase3 files in its3705 paths. No push performed.

D78 (Phase3 measured telemetry): Calibration02 returnedFAIL and verified LAND on
a1.786s wall heartbeat gap spanning1.007s actualPX4 source time; high-rate local
state resumed before the fixed1Hz heartbeat. Keep the1.5wallsecond watchdog and
all source/quality limits. PinnedPX4 explicitly rejects HEARTBEAT interval
changes; use supported MAV_CMD_REQUEST_MESSAGE for real heartbeat responses at
bounded.4s requests in the Phase3 adapter. This changes observation frequency,
not state, aiding, firmware or safety limits. Actual response/cadence verification
remains required; no mock heartbeat is permitted.

D79 (owner-requested Phase2 visual demo): The delayed-viewer demo also triggered
the same fixed1Hz heartbeat wall-age limit while opening GUI windows. Apply
supported MAV_CMD_REQUEST_MESSAGE heartbeat observations to the shared developer
adapter at its existing.5s outgoing heartbeat cadence. All actual heartbeat,
estimator, source and sensor limits remain unchanged; requests never fabricate
received state. Original failures remain FAIL. Verify a fresh actual ring demo
and unchanged frozen accuracy after this common telemetry-observation change.

D80 (25 November 2026, navigation live-state planar tolerance): During flight in
calibration03, translation and attitude tilt reached ~0.98 deg (ry = 0.00856),
causing lookup of map->odom to trigger an overly tight planar tolerance of 0.001
(0.057 deg) in navigation/observe.py. In ROS 2 tf, SLAM Toolbox derives map->odom
as map->base_link * inv(odom->base_link); as the drone tilts to accelerate or brake,
small out-of-plane components appear. Update the planar tolerance from 0.001 to 0.1
(~11.48 deg), matching the quadrotor's documented 10-degree tilt envelope with a
small margin, while strictly rejecting any non-planar corruption or tumbling.
Re-verified with all 264 unit tests and ROS observer fixtures (run-04, 10/10 PASS).

D81 (9 December 2026, Phase 3 source-time frame projection): D80's tolerance
allowed tilted transforms while the pilot used yaw alone. Compose the full
map←odom rotation with odometry position, body forward axis and velocity at the
odometry stamp, then project onto map XY. Solve the horizontal projection for
odom XY commands with fixed odom Z. Keep the continuous-odom command limits and
the existing freshness and tilt checks. The evaluator uses the logged initial
transform and fixed-altitude plane for endpoint alignment. Prior planar traces
remain readable. The focused tilted-transform fixtures and the 266-test
regression pass. The Phase 3 numeric acceptance limits remain proposed.

D82 (9 December 2026, M01 terminal approach and evaluator agreement):
Calibration 04 recorded delayed deceleration and about 0.07 m of physical
overshoot past the return target. Use a provisional 1.5 s terminal approach
horizon alongside the reaction-aware stopping-travel bound, to begin tapering
earlier. Keep route geometry, tolerance, speed, acceleration and protected
margin unchanged. Align the independent geometry digest with the live grid
snapshot contract, compare TF publication stamps to the existing bounded
positive-offset allowance, and accept the runtime's recorded odom/TF stop
labels for their corresponding loss trials. The failed flight and original
evaluation remain in evidence alongside the corrected recheck.

D83 (9 December 2026, Phase 3 preflight ordering): Calibrations 06 and 07
remained unarmed after the pilot's bounded initial heartbeat wait expired
while the stack was starting. Start the Phase 3 pilot only after the existing
mapping/TF readiness check and sensor check succeed, within the supervisor's
existing 90 s startup budget. Keep the pilot's heartbeat wait, watchdog and
prearm checks. A requested flight can only pass after its pilot has run and
exited successfully. Phase 2 retains its existing launch order.

D84 (9 December 2026, unreachable-goal evaluator clock): Measure the reaction
from dispatch of the explicit unreachable goal and require independent evidence
of a typed planner rejection. The asynchronous planner may report its result
after guidance has already entered HOLD. Preserve the original verdict and
save the corrected analysis separately. The frozen reaction-time limit remains
0.5 s.

D85 (9 December 2026, TF source time and delivery time): The observer snapshot
from the second obstacle run had a valid TF timestamp and an expired
timestamp-advancement timer. SLAM ToolBox publishes at 20 Hz and timestamps
from a slower source scan. Measure wall freshness from actual dynamic
map←odom message delivery, with the existing 0.2 s deadline. Independently
require the scan underlying the latest transform to be at most 0.2 s old in
simulation time after subtracting the pinned 0.2 s publication offset.
Continued transmission of an old sample cannot satisfy the source-age check.
Retain the stopped-publisher fixture and verify both duplicate delivery and
source expiry in the isolated ROS fixture.

D86 (12 December 2026, AirMouse source update): Use the locally archived
NIDAR 26–27 v2.2 rulebook and Annexure 5 as the current competition source.
Treat its sample route as a layout reference. Use independent authored and
seeded layouts for development and evaluation, with one-metre scoring cells.
Retain Phase 3 flight safety and frozen criteria during later component work.

D87 (12 December 2026, navigation SITL heading calibration): The retained
L-bend and T-junction PX4 logs had active magnetic heading fusion, a 0.30 rad
configured measurement noise and less than 0.001 rad sample variation on the
stationary simulated ground. The yaw variance remained about 0.035 rad² and
lateral position uncertainty grew with distance. Test a conservative 0.15 rad
noise setting for navigation SITL, with firmware readback and the same
position-uncertainty, motion and guard clearance limits. Phase 2 mapping-only
launches retain their original parameter profile.

D88 (12 December 2026, obstacle timing and early hold): Check the active
segment against fresh LiDAR before map reclassification. Keep the physical
braking slew limit. For a witnessed injected collider, anchor the 0.5 s
reaction/command stop limit to the evaluator's last absent sample, checking
both source time and wall receipt. Reject malformed or wide arrival brackets.
Keep original run outcomes and command histories in their own artifacts.

D89 (12 December 2026, navigation startup and near-goal braking): The L-bend
startup had a real PX4 reset at 9.55 s after odometry first published at 8.59 s.
Require at least 12 s on the source clock and 4 s of continuous valid samples
before the first navigation odometry publication. Resets after publication
still latch. Verify progressing Gazebo statistics before starting PX4 and cap
software-renderer threads for navigation runs. Start navigation after measured
stable hover rather than holding the takeoff target for a fixed 25 seconds.
Within 0.35 m of the active stopping point, reserve 0.20 s of the 0.50 s
obstacle-stop budget for detection and control and cap the approach speed at
0.09 m/s under the existing 0.30 m/s² braking limit. The wall fixture triggers
on measured motion inside that approach envelope; other fault triggers retain
their original speeds.

D90 (12 December 2026, second navigation calibration candidate): T junction
still exceeded 0.25 m² after eight goals with 0.15 rad heading measurement
noise. The earlier same-profile run had 0.012 rad independent heading error
at the 95th percentile. Test 0.10 rad in the simulated magnetic environment
and retain the covariance gate. The wall run at 0.09 m/s achieved zero command
in 0.407 source seconds and 0.574 wall seconds. Reserve 0.30 s for observed
delivery delays, yielding a 0.06 m/s near-waypoint approach cap. The separate
wall fixture still requires motion verified by the independent evaluator.

D91 (12 December 2026, simulator optical-flow calibration): The 0.10 rad
heading profile completed nine T-junction goals before the 0.25 m² gate.
The saved PX4 optical-flow innovations were below 0.017 rad/s at the 99th
percentile on both axes; the high-quality measurement floor was 0.15 rad/s.
Test a 0.08 rad/s floor with actual parameter readback. Retain the low-quality
noise of 0.50 rad/s, quality gates and position variance gate. Widen the
near-goal speed-cap zone to 0.50 m. The wall fixture must observe the
measured steady approach speed before injecting.

## D92 — 14 December 2026, serial navigation trials
The owner authorised continued work through Phase 6 and GitHub checkpoints for
completed phases. Preserve independent acceptance before declaring a pass.
The D91 approach cap makes the previous 0.25 m goal incapable of triggering
the odometry and TF loss fixtures above 0.10 m/s. Use a 0.85 m approach for
these two tests. Keep speed, measured motion and deadline checks unchanged.
The obstacle test remains a low-speed exposure. Keep raw flight files local.

## D93 — Local obstacles during a SLAM hold

In d91-1214-wall the scan triggered HOLD and met both stopping deadlines.
The SLAM motion filter had no new keyframe while stationary. There was no
post-injection planning snapshot, so blocked-plan and observed-wall checks
failed. Preserve that failure. After braking, retain a fresh centred planar
scan as an additive obstacle layer for the current goal. Replan with the
same A* clearance. Archive both the raw scan and the derived grid, keeping
the original SLAM data intact. No world or fault coordinates enter the layer.
The map uses the latest aligned pose within the sensor freshness window.

### 14 December 2026, live rescue integration

The rescue profile samples SLAM at a 0.15 s minimum interval with 0.024 m
cells. Retain raw scan braking, blocked unknowns, and the original planning
radius. A two-slot publication protocol pairs each state with its validated
map revision. The public map.json alias remains available to the GCS.
Exploration drains at most 64 queued MAVLink records within an additional
8 ms window. Source freshness checks are unchanged. Mission hover must
settle for 1.5 seconds on both clocks within 25 simulated and 40 wall
seconds. The search reserves 250 ms of its original decision budget for
checked local steps when distant routes fail.

### 15 December 2026, launch scan support and simulation timing

Keep v2 observations intact. Use v3 for new trials. Add two short return
walls outside the one-metre entrance to connect the staging side panels
to the corridor. Tests check simulated collision geometry independently
of navigation. Neither occupancy values nor plan clearance are overridden.

Source pin d6f12ad1c4f70ad3230afd7d86e971421e02fef4, patch 0005.
On the loaded workstation, PX4 estimator status intervals reached 2.61
wall seconds. Request current estimator flags at 4 Hz from the SITL build
instead of 1 Hz. Retain the watchdog and immediate source/fault publication.
The GCS test operator may retry an explicitly rejected Start only after a
fresh ready observation, and still requires rejection of duplicate Start.

## 15 December 2026 — Rescue doorway traversal

Suite19f stopped near a doorway. Its 94.1 s scan produced 480 local hits,
none intersecting the remaining direct sweep at the reserved radius. Rescue
flights now confirm the blockage after braking before persisting hits in
the per-goal overlay. Raw scan safety runs every tick. SLAM cells remain
unchanged. Missions can choose up to 1.6 m on a fully checked segment.
V7 prefers 8 cm additional hover room within each branch when available.
This preference does not authorize motion or replace the planner.

## 15 December 2026 — Large rescue maps and graph timing

The M10 source map exceeded 250,000 cells. Rescue navigation now keeps
a whole-cell window around the map origin. The exterior stays blocked.
The GCS reads the full mapping snapshot when available. The independent
planner limit is unchanged. Raw SLAM input is bounded to twice that limit.

In M11 and M14, long straight passages produced positive-infinity LiDAR
misses. Karto ignores samples at or above its maximum. The rescue adapter
encodes a positive-infinity miss at 11.99 m on a partially valid 12 m scan
and uses an 11.95 m hit threshold. The resulting ray is traced without
claiming a wall. The raw safety topic is unchanged.

Trials vary in graph cadence. M03 Frontier s30m3f confirmed the lateral tag
but landed inside on a 201 ms transform source age. Subsequent trials test
a 450 ms graph insertion interval and 900 ms map publication interval,
without restamping transforms or relaxing freshness. Use each run's
source and mapping/scan-turns.yaml to identify its configuration.
