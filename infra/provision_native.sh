#!/usr/bin/env bash
# User-local provision only. Do not run PX4's host installer on Ubuntu 26.04.
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
mkdir -p "$root/.cache"
source_dir="$root/.cache/PX4-Autopilot"
if [[ ! -d "$source_dir/.git" ]]; then
 git clone --depth 1 --branch v1.17.0 https://github.com/PX4/PX4-Autopilot.git "$source_dir"
fi
[[ $(git -C "$source_dir" rev-parse HEAD) == d6f12ad1c4f70ad3230afd7d86e971421e02fef4 ]] || { echo 'PX4 source pin mismatch' >&2; exit 2; }
git -C "$source_dir" submodule update --init --recursive --depth 1
for patch_name in 0001-reject-invalid-optical-flow.patch 0002-default-sensor-temperature-celsius.patch 0005-sitl-estimator-status.patch; do
 patch_file="$root/infra/patches/$patch_name"
 if git -C "$source_dir" apply --check "$patch_file"; then
  git -C "$source_dir" apply "$patch_file"
 elif ! git -C "$source_dir" apply --reverse --check "$patch_file"; then
  echo "Source patch does not match pin: $patch_name" >&2; exit 2
 fi
done
python3 -m venv "$root/.cache/px4-venv"
"$root/.cache/px4-venv/bin/pip" install -r "$root/infra/native-python-pins.txt"
export PATH="$root/.cache/px4-venv/bin:$PATH"
export CMAKE_PREFIX_PATH="$(find /opt/ros/lyrical/opt -maxdepth 1 -mindepth 1 -type d | paste -sd:):/opt/ros/lyrical"
cd "$source_dir"
make px4_sitl_default -j2
