# Phase 1 runtime operations

Development SITL only. No flight controller flashing or physical motors.

Run from repository root in the ROS Lyrical environment. Provisioning writes only
`.cache/`; it never executes PX4's host Ubuntu setup script:

```sh
python3 infra/audit_host.py --output evidence/environment
bash infra/provision_native.sh
python3 infra/run_sim.py --world stock --check --evidence evidence/environment/preflight
python3 infra/run_sim.py --world stock --headless --duration 180 --evidence evidence/environment/stock-new
```

`--world test_chamber` and `--world straight_corridor` attach PX4 to the custom
`drona_quad_0` entity. Their launch overrides rotor geometry (FLU→FRD), uses
a genuine noisy simulated GNSS sensor with the stock PX4 estimator baseline.
These are provisional simulation parameters, not measured physical-airframe tuning.
Both stock and custom flight tests are explicitly GNSS-assisted development
physics checks; they do not demonstrate competition or GPS-denied flight.
These Phase1 commands retain their GNSS-assisted development profile. The separately authorised Phase2 GPS-denied profile is described at the end of this document.
The earlier custom01 non-GPS readiness attempt is retained as a failed probe; it
is not the operational default. Optical-flow/down-range observation fidelity is
tested separately using the sensor calibration fixture.

A launcher owns a process-group tree and serializing lock; Ctrl-C gracefully
terminates only its groups, with bounded escalation. Logs, commands, PIDs and
partition are in the chosen evidence directory. A duration ending without process
failure is NOT a sensor/flight pass. Use a fresh evidence path for each trial.
Only one launch at a time, and do not launch QGC/agent before the launcher preflight
(ports 14550/14540/8888 must be unoccupied). After launch attach QGC and DDS as
needed. ROS domain 71; Gazebo partition is in launch.json. Stop those attached
processes separately using their own PIDs. No `pkill` or unrelated-process cleanup.

The explicit development flight test, in a second terminal while owned SITL is
running, is:

```sh
.cache/px4-venv/bin/python infra/flight_probe.py --execute-sitl-flight --launch evidence/environment/stock-new/launch.json --output evidence/environment/flight-new
```

It binds loopback UDP14540, refuses an already-armed vehicle, requires a launch-manifest-matched local
source-built SITL PID and executable, requests real PX4 local-position telemetry, streams
bounded offboard setpoints and commands landing on failure. It never consumes
Gazebo pose. Review the active world before running; stock and chamber tests only,
not confined-corridor operation until bounded flight is validated. An explicit
flight test is development operator control and does not demonstrate autonomous
competition behavior. Missing/stale PX4 local state fails the test.

Version selection: PX4 v1.17.0 d6f12ad1c4f70ad3230afd7d86e971421e02fef4;
all native Gazebo CMake dependencies must resolve to `/opt/ros/lyrical/opt/*_vendor`
to match sourced ROS runtime libraries. Do not combine system Jetty 10.6.0 headers
with ROS vendor Jetty 10.5.0 runtime: this was observed to fail with an unresolved
transport15 symbol. Package inventory and precise source/submodule/python pins
are retained in evidence/environment and infra/native-python-pins.txt.

Native is unsupported by PX4's documented Ubuntu host matrix. If a further hard
native incompatibility remains after the recorded local prefix correction, stop
native and use only an isolated Ubuntu24/Jazzy/Harmonic/PX4 environment. User
namespaces (`unshare -Ur true`) and bubblewrap were observed available, but a
24.04 rootfs and its full toolchain must be independently provisioned and tested;
no fallback runtime has passed merely because namespaces work. Do not switch
firmware on infrastructure failure.

PX4 source carries the lead-reviewed simulation-fidelity patch
`patches/0001-reject-invalid-optical-flow.patch`. The upstream OpenCV optical-flow
rate limiter returns quality −1 to mean no result; publishing it into an unsigned
PX4 quality field would misrepresent invalid data. The patch drops negative or
out-of-range quality, zero integration period, and nonfinite angular flow before
publication. Zero quality remains a legitimate low-confidence measurement; this
does not invent valid flow on textureless floors. The provision script applies
exactly this patch against the pinned source, verifies an already-applied patch,
and refuses unmatched source. No physical firmware is flashed.

Flight preflight now also requests PX4 `ESTIMATOR_STATUS` and requires valid
attitude, local position, horizontal/vertical velocity, and height. The pinned v1.17 legacy constant-position bit also marks vehicle-at-rest, so
it alone cannot reject a healthy ground vehicle. The gate requires all six
valid state bits, active horizontal aiding, and active GNSS/auxiliary-position
aiding, and rejects GNSS glitches and accelerometer inconsistency. No auxiliary
position publisher exists in this Phase1 stack. Fake-only position is rejected. To inspect these gates without arming:

```sh
.cache/px4-venv/bin/python infra/flight_probe.py --check-only --launch evidence/environment/stock-new/launch.json --output evidence/environment/readiness-new
```

The later flight sequence allows a bounded25-second takeoff acquisition with
an explicit5-second hover dwell, then translation/yaw/landing. This is necessary
for the deliberately slow .3m/s vertical limit and observed takeoff thrust ramp.
No force arming, disabled health checks, or simulator-pose control is used.
SIGTERM and Ctrl-C both execute owned-process cleanup and record child exit codes.
Native launch requires ROS Lyrical and rejects explicit Jazzy library paths.

A second small source correction initializes the bridge sensor temperature to
15°C rather than288.15°C. The upstream value was Kelvin while `SensorBaro.msg`
and `SensorMag.msg` require Celsius; x500's airspeed callback had hidden the error
by replacing the initial value. `patches/0002-default-sensor-temperature-celsius.patch`
corrects the generic model's no-airspeed case, without adding an unnecessary sensor.
The simulator's provisional pressure/magnetic noise is separate: ideal repeated
values trigger PX4's stuck-data validator even with fresh timestamps. Never disable
that validator to accommodate a noiseless model.

Runtime launches require a fresh empty evidence directory and refuse reuse; this
prevents a new trial from inheriting PX4 parameters/dataman state or overwriting
logs. Read-only `--check` may reuse a directory, but use a different fresh path
for the subsequent runtime. Existing run directories are never auto-deleted.

During every offboard test step, local position, estimator status and attitude
must arrive within0.75s; the same state/aiding/fault predicate is rechecked and
nonfinite position/velocity/yaw is rejected. Failure requests normal PX4 landing;
it never forces arming or substitutes simulator state. The initial heading must
be observed rather than silently replaced.

All new runtime launches record an explicit Gazebo seed (default profile71),
world/model SHA256 and the development-baseline label. Earlier stock06 used the
simulator default seed without recording it; its observed physics evidence is
valid but does not establish identical seeded replay.

## Operator interrupt regression

Both SIGINT and SIGTERM use the probe's controlled operator-abort path. If the
vehicle is armed, it requests PX4 landing while continuing telemetry and GCS
heartbeat, then requires fresh disarmed heartbeat and on-ground state within20s.
The result is typed `ABORT_LANDED` or `ABORT_LANDING_UNCONFIRMED`, never normal
flight PASS. An expected SIGINT abort exits130; expected SIGTERM exits143.
The actual airborne SIGINT regression passed on custom07; SIGTERM shares the
handler but is not claimed as a separately flown regression.

To repeat that development-only test on a fresh active owned launch:

```sh
.cache/px4-venv/bin/python infra/abort_test.py \
  --launch evidence/environment/NEW-RUN/launch.json \
  --output evidence/environment/NEW-ABORT
```

This command explicitly runs the bounded flight probe, waits for aircraft-estimated
airborne hover, and signals its own child. It preserves control through the normal
PX4 landing path; independent evaluator physics must confirm rise and return to
ground. It is not a mission manager, competition abort interface, or physical
flight procedure. Its output path must be fresh.

Final Phase1 control regression:39 static/unit checks passed; stock06 and custom05/
custom06 have independent flight trajectories. Custom07 interruption returned
`ABORT_LANDED`, verified disarm, and expected exit130. See evidence/environment/
and evidence/evaluator/ for exact timestamps and raw failures as well as passes.
# Phase 2 GPS-denied profile

Use the root `run_phase2.py` orchestrator and `mapping/README.md` instructions for
GPS-denied mapping. It owns separate no-NavSat assets, raw simulation timestamps,
PX4 range/flow fusion, source-health checks, ROS TF and SLAM. The Phase1 commands
below retain their GNSS-assisted development meaning.

`bash infra/provision_phase2_flow.sh` verifies the pinned image-flow dependency,
applies reviewed patches0003/0004 idempotently and rebuilds both its private
library and the dependent Gazebo plugin. This corrects stationary-track rejection
and feature-centroid rotation bias using image measurements. It invalidates
degenerate data rather than replacing sensor values or bypassing EKF checks.
The shared launch lock forbids rebuilding during a simulator run. No host package
replacement is required; mismatched dependency revisions fail explicitly.
