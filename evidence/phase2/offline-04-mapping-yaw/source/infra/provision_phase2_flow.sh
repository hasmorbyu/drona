#!/usr/bin/env bash
# Reviewed measurement-only optical-flow correction. No firmware health changes.
set -euo pipefail
cd "$(dirname "$0")/.."
[[ ${ROS_DISTRO:-} == lyrical ]] || { echo 'Source the native ROS Lyrical environment first' >&2; exit 2; }
mkdir -p .cache
exec {flow_build_lock}>.cache/phase1-launch.lock
flock -n "$flow_build_lock" || { echo 'Stop the owned simulator before rebuilding its flow library' >&2; exit 2; }
flow_source=.cache/PX4-Autopilot/build/px4_sitl_default/OpticalFlow/src/OpticalFlow
[[ $(git -C "$flow_source" rev-parse HEAD) == 8758bd5567aadf2f8ab5deee97701d2c495d0756 ]] || { echo 'OpticalFlow dependency pin mismatch' >&2; exit 2; }
for patch_name in 0003-optical-flow-zero-variance-inliers.patch 0004-optical-flow-focal-point.patch; do
 patch_path="$PWD/infra/patches/$patch_name"
 if git -C "$flow_source" apply --check "$patch_path" >/dev/null 2>&1; then
  git -C "$flow_source" apply "$patch_path"
 elif ! git -C "$flow_source" apply --reverse --check "$patch_path" >/dev/null 2>&1; then
  echo "OpticalFlow source does not match reviewed correction: $patch_name" >&2; exit 2
 fi
done
cmake --build "${flow_source}-build" --parallel 2
cmake --install "${flow_source}-build"
# OpticalFlowSensor allocates this C++ class. Its private layout changed, so
# rebuilding only libOpticalFlow would leave a dangerous allocation ABI mismatch.
cmake --build .cache/PX4-Autopilot/build/px4_sitl_default --target OpticalFlowSystem --parallel 2
