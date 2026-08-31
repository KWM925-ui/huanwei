#!/usr/bin/env bash
# 在原生 WSL ROS 2 Humble 中运行 P1-09 导航 Action wire smoke。
#
# ROSIDL 生成物放入临时 ASCII 目录，避免 Humble 在中文源码路径下的
# CMake/IDL 路径解析问题；脚本只清理自己创建的临时目录。

set -euo pipefail

workspace_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -f "$workspace_root/src/dg202604_interfaces/package.xml" ]]; then
  echo "invalid workspace root: $workspace_root" >&2
  exit 2
fi

set +u
source /opt/ros/humble/setup.bash
set -u
if [[ "${ROS_DISTRO:-}" != "humble" ]]; then
  echo "expected ROS 2 Humble, got: ${ROS_DISTRO:-unset}" >&2
  exit 3
fi

build_root="$(mktemp -d /tmp/dg202604_p1_09_wire.XXXXXX)"
cleanup() {
  rm -rf -- "$build_root"
}
trap cleanup EXIT

build_log="$build_root/build.log"
if ! colcon build \
  --base-paths "$workspace_root/src" \
  --packages-select dg202604_interfaces dg202604_runtime \
  --build-base "$build_root/build" \
  --install-base "$build_root/install" \
  --symlink-install \
  --cmake-args -DBUILD_TESTING=OFF >"$build_log" 2>&1; then
  echo "p1_09_wire_build=FAIL" >&2
  tail -80 "$build_log" >&2 || true
  exit 1
fi
echo "p1_09_wire_build=PASS"

set +u
source "$build_root/install/setup.bash"
set -u
export PYTHONPATH="$workspace_root/src/dg202604_runtime${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=$((80 + $$ % 40))
python3 "$workspace_root/scripts/p1_09_navigation_wire_smoke.py"
