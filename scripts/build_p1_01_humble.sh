#!/usr/bin/env bash
set -eo pipefail

source_package_root="${1:-}"
if [[ ! -d "$source_package_root" || "$(basename "$source_package_root")" != "src" ]]; then
  echo "invalid P1-01 source root: $source_package_root" >&2
  exit 2
fi

source /opt/ros/humble/setup.bash
if [[ "${ROS_DISTRO:-}" != "humble" ]]; then
  echo "expected ROS 2 Humble, got: ${ROS_DISTRO:-unset}" >&2
  exit 3
fi

build_root="$(cd "$source_package_root/.." && pwd)"
cd "$build_root"
colcon build \
  --base-paths src \
  --packages-select dg202604_interfaces dg202604_runtime \
  --symlink-install \
  --cmake-args -DBUILD_TESTING=OFF
