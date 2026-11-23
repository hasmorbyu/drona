#!/usr/bin/env bash
# Reviewed measurement-only optical-flow correction. No firmware health changes.
set -euo pipefail
cd "$(dirname "$0")/.."
flow_source=.cache/PX4-Autopilot/build/px4_sitl_default/OpticalFlow/src/OpticalFlow
[[ $(git -C "$flow_source" rev-parse HEAD) == 8758bd5567aadf2f8ab5deee97701d2c495d0756 ]] || { echo 'OpticalFlow dependency pin mismatch' >&2; exit 2; }
patch_path="$PWD/infra/patches/0003-optical-flow-zero-variance-inliers.patch"
if git -C "$flow_source" apply --check "$patch_path"; then
 git -C "$flow_source" apply "$patch_path"
elif ! git -C "$flow_source" apply --reverse --check "$patch_path"; then
 echo 'OpticalFlow source does not match reviewed correction' >&2; exit 2
fi
cmake --build "${flow_source}-build" --parallel 2
cmake --install "${flow_source}-build"
