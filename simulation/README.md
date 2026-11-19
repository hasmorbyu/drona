# Phase 1 simulation assets

These are development component-test worlds, not complete competition mazes.
No SLAM, navigation, mission algorithm, survivor detector or hardware interface is present.
All vehicle parameters are provisional simulation assumptions.

Generate deterministically:

```sh
python3 simulation/generate.py
```

To vary geometry/mass/sensors, copy `simulation/config/default.json`, adjust its
values, and run `python3 simulation/generate.py --config <profile> --output <directory>`.
The generator rejects nonfinite values, invalid dimensions, a rotor sweep outside
its guard, and insufficient theoretical lift. Generated models/worlds are checked
in so a build tool is not required merely to inspect the geometry.

The default model is 1.5 kg including four rotor links and two sensor links.
Its guarded design envelope is 0.35 m across, centered inside the 0.6096 m launch
square. Four peripheral cages have physical segmented ring colliders and top/bottom
bars. The cage is a simplified protective-guard proxy, not a structural strength
or finger-penetration certification. Rotors use physical Gazebo motor forces and
revolute joints; there is no kinematic pose controller. Nominal spawn z=0.075 m
places the skid bottoms on the ground. PX4 rotor allocation must use the actual
positions in `manifest.json`/model rather than assume stock x500 arm dimensions.

Both worlds contain real colliders: floor top z=0, walls, and a solid ceiling
proxy for a net (no compliant-net model). Chamber interior: 4×4×2.4384 m; corridor:
6×1×2.4384 m. Floor checker tiles and green launch marks are visual only. A red
`sensor_target` is a movable, static calibration panel, not a flight goal.
Its position is evaluator-only. Worlds and simulator truth must not be fed to autonomy.

Observation topics:

| Sensor | Gazebo topic | Frame / configured rate |
|---|---|---|
| Horizontal LiDAR | `/drona/sensors/lidar` | `lidar_link`, 10 Hz, 720 rays, 360°, 0.12–12 m, σ=0.02 m |
| Forward camera | `/drona/sensors/camera` | `camera_link`, RGB8 1280×720, 15 Hz, 80° horizontal FOV |
| Camera calibration | `/drona/sensors/camera_info` | `camera_link` |
| Downward narrow cone | `/world/<world>/model/drona_quad_0/link/lidar_sensor_link/sensor/lidar/scan` | `rangefinder_link`, 30 Hz, two rays ±0.0001 rad, 0.02–6 m, σ=0.01 m |
| Downward image | `/world/<world>/model/drona_quad_0/link/flow_link/sensor/flow_camera/image` | `optical_flow_link`, RGB8 64×64, 50 Hz |
| Optical flow | `/world/<world>/model/drona_quad_0/link/flow_link/sensor/optical_flow/optical_flow` | PX4 custom protobuf, image-derived integrated angles/quality |

The final two scoped paths are required by PX4 v1.17's upstream image-processing
plugin and native bridge. ROS bridging remaps observations to stable public
`/drona/sensors/*` names. No simulator pose/odometry topic is bridged.
Images have Gazebo's camera +X-forward convention; a future ROS optical-frame
TF requires explicit calibrated rotation, not an identity assumption.

Optical flow requires `libOpticalFlowSystem.so` built from pinned PX4 v1.17.0.
It processes rendered downward images with OpenCV; it does not calculate flow
from simulator velocity or pose. Mere images or zero-quality flow do not pass
SNS-03; motion response and quality must be verified. Its 64×64 camera and noise
models are provisional and do not establish PMW3901 hardware fidelity.

The sensor `gz_frame_id` extension is used for Harmonic compatibility; Jetty
accepts it and reports deprecation warnings recommending newer `frame_id`.

Run with the **coherent** Gazebo/PX4 library paths selected by infra tooling:

```sh
export GZ_PARTITION=drona_phase1_development
export GZ_SIM_RESOURCE_PATH="$PWD/simulation/models"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD/.cache/PX4-Autopilot/build/px4_sitl_default/src/modules/simulation/gz_plugins"
gz sim -s -r --seed 71 --headless-rendering simulation/worlds/test_chamber.sdf
```

Do not copy plugin libraries between a native Jetty and fallback Harmonic build.
Do not claim flight acceptance until real PX4 controls takeoff, hover, bounded
translation, yaw and landing with state and physics evidence.

The downward range uses a two-ray narrow cone because Gazebo produces NaN angular
metadata for one horizontal ray. PX4 reads the first return; the ROS LaserScan
retains finite angular bounds and increment. This is a generic range surrogate,
not a claim about an unspecified hardware rangefinder.

Live sensor calibration can be repeated without arming an aircraft:

```sh
python3 simulation/probe_sensor_fixture.py --evidence evidence/simulation/new-bench
```

This creates a **static, bolted aircraft** at 1.2 m, reads actual rendered image
flow, moves a static floor texture and a static range calibration plate, saves
raw messages plus overview/sensor PNGs, then cleans up its owned simulator group.
It cannot satisfy flight acceptance. The generated evaluator camera stays in
`/evaluation/` and is never included in the operational ROS bridge.

Actual bench-01 evidence: range1.15190→0.83145 m after raising a physical target
surface0.325 m (measured difference0.32045 m). Moving the rendered floor texture
produced16 positive flow samples/100 with quality up to217, whereas stationary
and featureless-floor observations had quality0. The output rate after dropping
upstream rate-limit sentinels is25 Hz (40 ms integration); camera input remains
50 Hz. These are sensor-fixture checks, not aircraft-motion or estimator-fusion
validation. The original upstream v1.17 optical plugin incorrectly published
quality-1 rate-limit sentinels; use the reviewed safety patch under `infra/patches/`
before enabling its flow output. A missing or zero-quality observation must not
be promoted to valid position data.

ROS720p forwarding initially dropped frames (~1.75 Hz) even while Gazebo rendered
~14.5 Hz and physics RTF~1.0. The validation owner verified a shared64 MiB Fast DDS
SHM transport profile for both bridge and checker: all five streams passed12 s
health tests, including172 camera frames at~15.15 Hz simulation time with max
wall arrival gap0.082 s. Recheck on the selected operational world; a static
calibration fixture result alone does not pass its flight gate.

## Development flight sensor baseline (native vendor Gazebo 10.5)

The generic aircraft includes an explicitly **development-only GNSS NavSat
sensor** at 30 Hz, in addition to the required optical-flow/downward-range
interfaces. It enables the Phase 1 PX4 physics flight baseline without claiming
GPS-denied estimator or mapping completion. No Gazebo pose/odometry topic feeds
the aircraft. GNSS is forbidden for competition/GPS-denied operation; Phase 2
must separately validate the optical-flow/IMU/range state estimate and remove
this development dependency.

The provisional noise profile is configurable: barometric pressure sigma 3 Pa;
magnetometer sigma 0.0001 in the empirically observed native Gauss units;
GNSS horizontal angular sigma 9e-7 degrees, vertical sigma 0.1 m, and velocity
sigma 0.05 m/s. Horizontal latitude/longitude angular noise is not an isotropic
metric covariance: at the public 47.4° reference it corresponds approximately
to 0.10 m latitude and 0.068 m longitude sigma. These are simulation assumptions,
not measured sensors or certified uncertainty.

Two native unit pitfalls were measured before arming the custom aircraft:

- Gazebo's NavSat sensor applies horizontal position noise to latitude/longitude
  **degrees**, despite SDFormat's metre description. A 0.1 value yielded kilometre
  jumps and was rejected by the PX4 readiness gate. The profile now states
  angular units explicitly. Actual corrected 30-message samples had latitude
  span ~0.331 m, longitude span ~0.337 m and vertical standard deviation ~0.113 m.
- The installed Gazebo 10.5 magnetometer **system** still emits legacy Gauss-like
  values in a protobuf field named `fieldTesla` and computes its field using the
  geodetic reference. The sensor library source alone does not establish the
  system's runtime units. Actual raw messages were approximately
  (0.21616, 0.00968, 0.42930) with native standard deviations ~0.0001. PX4's
  existing legacy adapter is retained; no speculative units/frame patch was made.
  The world's declarative magnetic field is nevertheless set to a physically
  plausible Earth field in SI units, matching the upstream stock reference.

Raw native evidence is under `evidence/simulation/noisy-dev-native-probe/`;
`noisy-dev-mag-probe/` preserves the preceding unit diagnostic. Constant noiseless
barometer/magnetometer readings had caused PX4's stuck-data validation to fail.
The correction uses actual stochastic sensor models; no health check is disabled,
no timestamp is fabricated, and no invalid optical-flow sample is upgraded to a
valid observation. Revalidate these implementation-specific conventions when
changing Gazebo release or moving to hardware.
