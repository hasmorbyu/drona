# Phase 1 — Simulation Foundation

Report date: 19 November 2026. **Phase 1 acceptance passed. STOP: Phase 2 requires owner approval.**

Implementation checkpoint: `471307f432ae768546710b72ff300001d4e0e519`. The following report-only checkpoint records this identifier; tested code/configuration and evidence are in the implementation checkpoint.

## Delivered

- Read all approved requirements and three immutable references, including embedded electronics drawings. Initialized Git in the original specification-only directory; preserved source hashes.
- Used real environment/PX4, simulation, and validation subagents with disjoint ownership; lead owns contracts, integration, documentation and checkpoints. Work stayed inside Phase 1.
- Audited host, packages, graphics and source dependencies. Built native PX4 SITL and matching ROS messages without host package changes. Chose one coherent ROS-vendor Gazebo prefix after an evidenced loader failure from mixing system/vendor libraries.
- Generated a configurable 1.5 kg, 0.35 m guarded quadrotor with real colliders/rotor dynamics, 4×4 m chamber and 6×1 m corridor, both 2.4384 m clear height. Mass/size are provisional simulation values.
- Added actual LiDAR, RGB camera/calibration, downward ray and image-based optical-flow interfaces; explicit frames/clock; observations-only ROS bridge. Evaluator truth is separate.
- Added bounded owned startup/shutdown, fresh-run/port/lock checks, simulator-only GCS provisioning, development flight checks, independent physics evaluation and strict observation health tools.

## Selected versions

| Component | Tested version |
|---|---|
| Host | Ubuntu 26.04.1, kernel 7.0.0-43 x86_64 |
| ROS | Lyrical; exact package inventory in evidence/environment/host-packages.tsv |
| Gazebo | ROS-vendor Sim 10.5.0; system 10.6 exists but excluded from this build |
| Toolchain | GCC 15.2.0, CMake 4.2.3, Python 3.14.4; local Python dependency pins in infra/native-python-pins.txt |
| PX4 | v1.17.0, d6f12ad1c4f70ad3230afd7d86e971421e02fef4, plus two preserved simulation patches |
| px4_msgs | release/1.17, 86d8239e962f6939e05c3737784f60c02fa884db; eight relevant files byte-match firmware schemas |
| Micro XRCE Agent | v2.4.3, 73622810d984349b80bbac0ef55fc0b694d62222; dependency revisions recorded in evidence/lead/dds-source-pins.json |
| QGroundControl | v5.1.5, official x86_64 release digest verified; separate simulator settings |

Native Ubuntu 26.04 is experimentally tested here, not a new claim of upstream PX4 host support. The isolated 24.04/Jazzy/Harmonic path was not selected after native integration worked; namespaces alone are not claimed to validate that fallback. No firmware switch occurred.

## Actual verification and evidence

| Gate | Evidence / current outcome |
|---|---|
| ENV-01 | Host/GPU/package audit; before/after package inventories byte-identical; immutable reference hashes unchanged |
| ENV-02 | Full PX4 build: 1141 steps, coherent runtime libraries, ROS message build, actual DDS state: 13 status/512 odometry/255 local-position observations in8 s, fresh/finite/valid |
| SIM-01 | Independent collider-derived size, launch fit, inertia/rotors, deterministic generator, native SDF parser; actual production worlds load |
| SIM-02 stock | Stock05 and06 flight sequences completed; stock06 separately timestamp-aligned to physics:1.237 m maximum rise,0.459 m XY displacement, turn and final ground return. Five-second hover physical XYZ excursion about2–3 cm. See evidence/evaluator/stock-flight-06/aligned-review.json and trajectory.png |
| SIM-02 generic | Custom05 and06 completed normal takeoff/hover/translation/yaw/landing in about79 s each; independent timestamp/trajectory reviews and final abort verification retained |
| SNS-01 | LiDAR calibration-panel0.50 m displacement measured0.47975 m change; actual10 Hz ROS observations |
| SNS-02 | Real1280×720 RGB image inspected. Both production worlds passed strict camera/calibration/frame/timestamp checks at~15 Hz after transport correction |
| SNS-03 | Actual image flow verified on moving-texture bench and real custom flight: custom06 has 2310 records,805 positive-quality samples up to230, zero invalid samples,40 ms integration. In flight, 2799 downward range/pose pairs give9.7 mm residual RMSE (nearest≤75 ms pairing, not hardware calibration). Bench target raised0.325 m gave0.32045 m range change. No GPS-denied fusion claim |
| NET-01 | Actual QGC saved telemetry includes25 PX4 heartbeats,26 SYS_STATUS and 997 parameters. Full loopback-only stack PASS:29 fresh PX4 heartbeats/29 status messages/1014 parameters in actual QGC recording, plus fresh DDS state and all five ROS sensor streams; evidence/lead/offline-final-02/ |
| OPS-01 | Missing sensor/state, missing executable, occupied port and reused runtime directory rejected; two normal custom restarts and airborne SIGINT land/disarm pass; final owned processes and ports cleaned up |
| REG-01 | Final `make check`:39 tests PASS plus Python/shell syntax checks; runtime restarts and normal/abort/offline probes pass |

Raw commands, process IDs, timestamps, source/world hashes, actual exit codes and failures are retained under evidence/. Trials ran in the working tree based on initial specification commit 1c05ea6; the final implementation checkpoint captures that tree. Earlier stock runs used the simulator default seed; final custom repeats explicitly use 71, so earlier deterministic-seed control is not retroactively claimed. Large ULogs remain on disk and ignored by Git; text telemetry, summaries, recordings, images and plots are checkpointed. Failed loader, missing sensor systems, unit mistakes, premature acquisition and transport-drop checks remain visible.

## Deviations and limits

- Phase 1 flights are explicitly **GNSS-assisted development tests**, never competition or GPS-denied flight. Implementing GPS-denied EKF2/TF/SLAM remains Phase 2. No simulator pose was fed into flight controls.
- Generic vehicle parameters, noise, guards and sensor mounts are simulation assumptions, not measured hardware. The ceiling is a solid collision proxy for a net; a physical calibration panel occupies part of each component world, so these are not certified competition layouts. No physical wiring, firmware flashing, motors or hardware flight were tested.
- Two pinned PX4 simulation patches reject invalid optical-flow rate-limit samples and correct default sensor temperature to Celsius. They do not implement navigation or alter competition algorithms.
- Downrange uses a narrow two-ray LaserScan because a single ray produced invalid angular metadata. Optical camera frames retain Gazebo conventions; calibrated ROS optical transforms remain outstanding.
- Magnetic and GNSS noise units were verified against actual installed runtime. Upgrade requires re-probing; do not infer units solely from protobuf names.
- Process-local64 MiB DDS shared memory fixes measured720p drops; no host sysctl change. Local development network isolation is required for stronger exposure control; stock QGC/telemetry services are not a hardened competition control plane.
- QGC's XWayland window grab was black and is not counted as visual verification. Actual camera/fixture images and flight plots were reviewed. No collision-contact logger exists; flight trajectories are not a collision certification.
- Optical-flow quality degrades to zero on poor texture; this is preserved as unusable data, never promoted to perfect odometry. No PMW3901 hardware fidelity, mapping accuracy, Pi5 performance or rescue-mission readiness is claimed.

## Phase 2 dependencies

Owner approval; validated GPS-denied PX4 estimator using IMU/flow/range; correct ENU/FLU↔NED/FRD conversion tests; calibrated optical and sensor transforms; continuous odom and distinct map frame; no-GNSS/no-truth audit; SLAM Toolbox with varied-maze, low-texture and ambiguous-environment validation. No Phase 2 code has been implemented.

## Final verdict and remaining work

All Phase 1 gates above pass for the stated development scope. Normal custom flights05/06 and the controlled airborne abort07 are independently supported by physical trajectories and fresh PX4 state. Final offline02 passes all observation checks in a namespace containing only loopback and no external routes. The first offline run correctly remained failed because its evidence collector looked only for saved armed-session logs; offline02 instead captures the temporary telemetry file opened by the owned QGC PID, without arming.

Final static verification: `make check`,39 tests plus Python/shell syntax checks. Additional actual negative probes reject an existing host network for an offline claim and reject live-link strings passed to the recording inspector. No host package inventory changes and no reference-source changes occurred. Standalone Gazebo physics RTF measured about 0.99965; full combined-stack RTF was not separately profiled. Reported sensor frequencies are simulation-time frequencies with wall-time freshness/gap checks, not an unmeasured laptop performance guarantee.

Remaining work is the explicitly listed Phase 2 dependencies and later-phase scope, plus unresolved physical hardware/safety certification and QGC visual-capture limitation. There is no known blocking Phase 1 defect at this checkpoint. **Stop and request approval before any Phase 2 implementation.**

## Visual evidence

![Independent custom-vehicle physics trajectory](../../evidence/evaluator/custom-flight-06/trajectory.png)

![Actual forward camera during the airborne abort test](../../evidence/validation/custom-abort-07-camera/flight-camera.png)

The trajectory is evaluator-only. The camera is a real rendered sensor frame, not a synthetic demonstration or a pose-control input.
