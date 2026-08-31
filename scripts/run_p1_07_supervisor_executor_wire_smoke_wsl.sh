#!/usr/bin/env bash
# 在原生 WSL ROS 2 Humble 中重复执行 P1-07 supervisor/executor wire smoke。
#
# 中文目录只保留源码；ROSIDL 生成物放到临时 ASCII 目录，避开 Humble
# 在非 ASCII 路径下的 CMake/IDL 路径解析问题。脚本不修改业务配置，也
# 不把 smoke fixture 当成车辆、感知或赛事验收证据。

set -euo pipefail

workspace_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -f "$workspace_root/src/dg202604_interfaces/package.xml" ]]; then
  echo "invalid workspace root: $workspace_root" >&2
  exit 2
fi

# source setup.bash 可能读取未定义的可选变量；source 后再恢复 nounset。
set +u
source /opt/ros/humble/setup.bash
set -u
if [[ "${ROS_DISTRO:-}" != "humble" ]]; then
  echo "expected ROS 2 Humble, got: ${ROS_DISTRO:-unset}" >&2
  exit 3
fi

build_root="$(mktemp -d /tmp/dg202604_p1_07_wire.XXXXXX)"
cleanup() {
  # 只删除本脚本创建的临时目录，不触碰源码或工作区既有 build/install。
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
  echo "p1_07_wire_build=FAIL" >&2
  tail -80 "$build_log" >&2 || true
  exit 1
fi
echo "p1_07_wire_build=PASS"

set +u
source "$build_root/install/setup.bash"
set -u

# 让 smoke 直接导入源码中的 runtime 测试工具；生成接口来自刚才的临时安装。
export PYTHONPATH="$workspace_root/src/dg202604_runtime${PYTHONPATH:+:$PYTHONPATH}"
# 使用独立域，避免误连开发者正在运行的 ROS 2 图。
# ROS 2 DDS 的域号可用范围受实现限制；固定在低风险区间，避免
# $$ 的取值把域号推到 232 以上而导致 DDS 初始化直接失败。
export ROS_DOMAIN_ID=$((40 + $$ % 40))
python3 "$workspace_root/scripts/p1_07_supervisor_executor_wire_smoke.py"
echo "p1_07_supervisor_executor_wire=PASS"
