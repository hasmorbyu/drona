# Your first DRONA run

DRONA connects a simulated aircraft to an autopilot, a mapping system and a navigation controller. You do not need a physical drone.

## What you will see

- **Gazebo** simulates the aircraft, sensors and indoor world.
- **PX4 SITL** runs the autopilot in software.
- **ROS 2** transports sensor and position information between processes.
- **RViz** visualizes the estimated map and position. SLAM Toolbox builds the occupancy map as the aircraft moves.
- The rescue ground station shows the camera, mapped space and estimated target cells. A separate evaluator decides whether the simulated mission passed.

## Before launching

The documented target is a provisioned Ubuntu 26.04 workstation with ROS 2 Lyrical, Gazebo Jetty, pinned PX4 v1.17 SITL and the dependencies in the [infrastructure guide](../../infra/README.md). The desktop rescue view additionally needs PyQt6 and a graphical session. The rescue launcher uses Bubblewrap or unshare to isolate its network.

The tested workstation ran Ubuntu 26.04.1 on x86-64. A complete clean-host build
remains unverified. Set up ROS 2 Lyrical and its Gazebo Jetty vendor packages
using the [Gazebo ROS installation guide](https://gazebosim.org/docs/jetty/ros_installation/).
The [PX4 v1.17 host support guide](https://docs.px4.io/v1.17/en/dev_setup/dev_env_linux_ubuntu)
lists Ubuntu 22.04 and 24.04 for its own installer. DRONA builds pinned PX4 v1.17
against the Lyrical vendor libraries on the tested workstation.

Check for ROS desktop tools, `ros_gz_bridge`, SLAM Toolbox, Git, CMake, Make,
C/C++ build tools, colcon and Python venv support. The system Python needs ROS
bindings, NumPy and Pillow. Desktop rescue also uses PyQt6. Use one Gazebo
library stack throughout. The [infrastructure guide](../../infra/README.md)
details the native build and compatibility constraints.

The provisioning commands in [Quick Start](../../README.md#quick-start) build
PX4 SITL, the XRCE-DDS agent and pinned ROS messages in `.cache/`. The flow
step rebuilds the pinned optical-flow library and its Gazebo plugin together.

## Start with mapping

From the repository root, in Bash after provisioning:

```bash
source /opt/ros/lyrical/setup.bash
python3 infra/demo_phase2.py --world m06_ring --check
python3 infra/demo_phase2.py --world m06_ring
```

The check prints `Demo prerequisites available`. The second command starts the
scripted mapping demonstration. Gazebo and RViz open after hover. Ctrl+C requests
landing before shutdown.

## Move on to rescue

```bash
python3 simulation/rescue_suite.py evidence/arenas/rescue-v3  # first setup only
./rescue 1 --policy frontier --list
./rescue 1 --policy frontier
```

The list command previews the selected run. The final command executes one M01 Frontier mission. Use `--headless` if a desktop is unavailable, and check the logged evaluator matrix at `evidence/evaluator/phase6/<label>/matrix.json`. The reported verdict matters more than an animation that looks successful.

## If something does not work

If the check cannot find ROS, source Lyrical in the current Bash shell. If a
flight stops before arming, inspect `result.json` and `flight/mavlink.jsonl`
for the reported sensor or estimator failure before starting a fresh run.
If desktop rescue cannot open its views, verify PyQt6 and the display or use
`--headless`. For more checks, see the [operator guide](OPERATIONS.md#verify-without-a-desktop).

Continue reading the [documentation index](../README.md) or return to the [project overview](../../README.md).
