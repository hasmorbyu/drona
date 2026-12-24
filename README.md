# DRONA indoor search and rescue simulator

DRONA is a development testbench for navigating an unfamiliar building
without GPS. It runs a simulated guarded quadrotor in Gazebo with PX4
software in the loop (SITL). The normal controller sees sensor observations.
A separate evaluator compares the result against simulated motion.

Start with the [operator guide and capabilities](docs/getting-started/OPERATIONS.md),
[verification plan](docs/experiments/TESTING.md) and [navigation report](docs/phases/PHASE3_REPORT.md).
Real aircraft operation is outside the verified scope.

## Run rescue tests on the provisioned workstation

Open a terminal in this checkout and choose one command.

| Test | Command |
|---|---|
| All 15 maps with both policies | `./rescue` |
| Selected maps with both policies | `./rescue 3 7 12` |
| Just V7 on M03 | `./rescue 3 --policy v7` |
| Five random maps with both policies | `./rescue --random 5` |
| Repeat a map selection | `./rescue --random 5 --seed 42` |
| Pairs without any accepted local flight | `./rescue --remaining` |
| Three new mazes with virtual scans | `./rescue --new 3 --seed 42` |

Gazebo opens alongside a DRONA GCS window with live camera, map,
vehicle position and confirmed cells. Flights start automatically once
sensors are ready. Abort stops the batch. Use `./rescue --headless` for
unattended runs. Desktop mode requires PyQt6 and a graphical session.
The launcher uses Bubblewrap for loopback-only networking on Ubuntu,
falling back to unshare where Bubblewrap is absent. Run as your usual
desktop user. The launcher runs one flight at a time with independent
checks. Keep the computer awake. Each flight takes several minutes. Add
`--list` to preview a flight selection. Seeds repeat map selection. Flight
timing and outcomes can vary. The launcher prints each result and exits
with a nonzero status if any flight failed. Interrupted flights without a
verdict stop the queue. Evidence stays under `evidence/evaluator/phase6`.
Run `python3 tests/rescue_scorecard.py` for cumulative results across builds.
Use the full suite for verification on a single build.

The `--new` option runs both navigation algorithms on newly generated
layouts with simulated range scans and a 12-goal limit. Read coverage
and stopping reasons in `evidence/replays`. This mode omits flight dynamics,
camera rescue and landing. Only the fixed rescue maps count toward 30.

## Phase 1 reference commands

## Local provisioning

The audited host is Ubuntu26.04.1 / ROS2Lyrical. Native PX4 is an experimentally
validated path only to the extent recorded in evidence, not an upstream Ubuntu
support claim. Both system and ROS-vendor Gazebo are installed; use the coherent
vendor environment from infra tooling. Never copy these plugins into Harmonic.
No sudo or host package changes are used by these commands.

```sh
source /opt/ros/lyrical/setup.bash
bash infra/provision_native.sh
bash infra/provision_dds.sh
python3 infra/provision_qgc.py
python3 -m unittest discover -s tests -v
```

Dependencies are downloaded on provisioning. Flight runs must work locally after
provisioning; an internet-disconnected full-stack run still needs acceptance evidence.
Source/package pins and raw build results are in evidence/environment/ and evidence/lead/.

## Development operation

```sh
python3 infra/run_sim.py --world test_chamber --headless --duration 180 \
  --evidence evidence/operator/chamber-01
```

Run the launcher from a sourced Lyrical shell. It records the actual unique
`GZ_PARTITION` in the run's launch.json. In a second terminal, copy that partition
exactly and launch the observations allowlist:

```sh
export GZ_PARTITION=drona_phase1_REPLACE_FROM_LAUNCH_JSON
export GZ_IP=127.0.0.1 ROS_DOMAIN_ID=71 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export FASTDDS_DEFAULT_PROFILES_FILE="$PWD/interfaces/fastdds-local.xml"
ros2 run ros_gz_bridge parameter_bridge --ros-args \
  -p config_file:="$PWD/interfaces/ros_gz_bridge.yaml" -p use_sim_time:=true
```

For `straight_corridor`, render a matching configuration with
`python3 interfaces/bridge_config.py --world straight_corridor --output .cache/corridor-bridge.yaml`.
For stock testing use launcher `--world stock`; custom sensor allowlist does not
apply to stock models. Apply the FastDDS profile to both sensor bridge and consumers.

Read-only observation tests:

```sh
ROS_DOMAIN_ID=71 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  FASTDDS_DEFAULT_PROFILES_FILE="$PWD/interfaces/fastdds-local.xml" \
  python3 tests/sensor_health.py --duration 8 --output evidence/operator/sensors.json

# Start DDS agent AFTER launcher preflight, in its own terminal:
ROS_DOMAIN_ID=71 .cache/dds/agent-build/MicroXRCEAgent udp4 -p 8888
# Then in a sourced ROS terminal (no DDS agent library paths exported):
source .cache/ros_ws/install/local_setup.bash
ROS_DOMAIN_ID=71 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  python3 interfaces/observe_px4.py --duration 8 --output evidence/operator/px4.json

# Stock QGC with simulator-specific USB/serial autoconnect disabled:
python3 infra/qgc_sim.py --duration 90 --log evidence/operator/qgc.log
```

Read infra/README.md before using the explicit SITL flight probe. The probe is
operator-authorised development testing, not mission navigation. It must never
be used on physical hardware. Evaluator pose collection is separate from flight
logic and must stay under evidence/evaluator/; no simulator state enters ROS
observation topics.

Ctrl-C stops each owned foreground tool; the launcher cleans only its process
groups. Stop observation bridge, QGC and DDS agent before the next launch, since
preflight rejects occupied ports. No global pkill or cleanup of unrelated programs.
Sensor files/generated models alone never constitute runtime readiness.

A complete no-external-network observation smoke can be run in an unprivileged
network namespace after provisioning and stopping other DRONA launches:

```sh
unshare --user --map-current-user --net --keep-caps bash -c \
  'ip link set lo up; exec python3 infra/offline_probe.py --output evidence/operator/offline-new'
```

The probe refuses any namespace with an external interface or route, starts the
native components together, checks actual sensor/PX4 observations, and cleans
its owned processes. It never arms. This isolates the test network without
changing the host network. Use `make check` for static/syntax verification.
