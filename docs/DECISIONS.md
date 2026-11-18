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
