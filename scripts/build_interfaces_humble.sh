#!/usr/bin/env bash
set -eo pipefail

source_package="${1:-}"
if [[ ! -d "$source_package" || "$(basename "$source_package")" != "dg202604_interfaces" ]]; then
  echo "invalid interface source package: $source_package" >&2
  exit 2
fi

build_root="$(mktemp -d /tmp/dg202604_p1_00_XXXXXX)"
cleanup() {
  if [[ "$build_root" == /tmp/dg202604_p1_00_* && -d "$build_root" ]]; then
    rm -rf -- "$build_root"
  else
    echo "refusing unsafe build cleanup path: $build_root" >&2
  fi
}
trap cleanup EXIT

mkdir -p "$build_root/src"
cp -a -- "$source_package" "$build_root/src/"

source /opt/ros/humble/setup.bash
set -u
if [[ "${ROS_DISTRO:-}" != "humble" ]]; then
  echo "expected ROS 2 Humble, got: ${ROS_DISTRO:-unset}" >&2
  exit 3
fi

cd "$build_root"
colcon build \
  --base-paths src \
  --packages-select dg202604_interfaces \
  --cmake-args -DBUILD_TESTING=OFF
