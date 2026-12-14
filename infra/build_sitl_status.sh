#!/usr/bin/env bash
# Incremental update for a previously provisioned source-built PX4 simulator.
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source_dir="$root/.cache/PX4-Autopilot"
patch_file="$root/infra/patches/0005-sitl-estimator-status.patch"
exec 9>>"$root/.cache/phase1-launch.lock"
flock -n 9 || { echo 'Stop the current simulator before rebuilding.' >&2; exit 1; }
[[ $(git -C "$source_dir" rev-parse HEAD) == d6f12ad1c4f70ad3230afd7d86e971421e02fef4 ]] || { echo 'PX4 source pin mismatch' >&2; exit 2; }
if ! git -C "$source_dir" apply --reverse --check "$patch_file" 2>/dev/null; then
    git -C "$source_dir" apply --check "$patch_file"
    git -C "$source_dir" apply "$patch_file"
fi
export PATH="$root/.cache/px4-venv/bin:$PATH"
export CMAKE_PREFIX_PATH="$(find /opt/ros/lyrical/opt -maxdepth 1 -mindepth 1 -type d | paste -sd:):/opt/ros/lyrical"
ninja -C "$source_dir/build/px4_sitl_default" -j2 bin/px4
sha256sum "$source_dir/build/px4_sitl_default/bin/px4"
