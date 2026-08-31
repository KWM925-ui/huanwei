#!/usr/bin/env bash
# Run the P1-01 gate from the native WSL workspace.
#
# The source tree may live under a non-ASCII home-directory name. ROS 2 Humble's
# ROSIDL/CMake path handling is reliable when generated build artifacts are kept
# under an ASCII temporary directory, so this gate separates source and outputs.

set -eo pipefail

workspace_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -f "$workspace_root/src/dg202604_interfaces/package.xml" ]]; then
  echo "invalid workspace root: $workspace_root" >&2
  exit 2
fi

source /opt/ros/humble/setup.bash
set -u
if [[ "${ROS_DISTRO:-}" != "humble" ]]; then
  echo "expected ROS 2 Humble, got: ${ROS_DISTRO:-unset}" >&2
  exit 3
fi

python3 "$workspace_root/scripts/validate_contracts.py" "$workspace_root"
python3 "$workspace_root/scripts/p1_01_profile_gate.py" "$workspace_root"

build_root="$(mktemp -d /tmp/dg202604_p1_01_build.XXXXXX)"
launch_pid=""
cleanup() {
  if [[ -n "$launch_pid" ]]; then
    kill "$launch_pid" 2>/dev/null || true
    wait "$launch_pid" 2>/dev/null || true
  fi
  rm -rf -- "$build_root"
}
trap cleanup EXIT

colcon build \
  --base-paths "$workspace_root/src" \
  --packages-select dg202604_interfaces dg202604_runtime \
  --build-base "$build_root/build" \
  --install-base "$build_root/install" \
  --symlink-install \
  --cmake-args -DBUILD_TESTING=OFF

echo "p1_01_native_wsl_build=PASS"

set +u
source "$build_root/install/setup.bash"
set -u

# 先 source 生成的接口包，再运行 Python 单元测试。否则测试进程看不到
# rosidl 生成的 dg202604_interfaces，导致“构建成功但测试无法导入”的假失败。
PYTHONPATH="$workspace_root/src/dg202604_runtime${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -m unittest discover \
  -s "$workspace_root/src/dg202604_runtime/test" -p 'test_*.py'

# Isolate discovery from any developer ROS graph already running in WSL.
export ROS_DOMAIN_ID=$((100 + $$ % 100))
launch_log="$build_root/p1_01_launch.log"
ros2 launch dg202604_runtime p1_pc_sil_infra.launch.py >"$launch_log" 2>&1 &
launch_pid=$!
sleep 2
if ! kill -0 "$launch_pid" 2>/dev/null; then
  cat "$launch_log" >&2
  echo "P1-01 launch exited before the runtime probe" >&2
  exit 4
fi

set +e
python3 "$workspace_root/scripts/p1_01_runtime_probe.py" --mode faults
probe_rc=$?
set -e
if [[ "$probe_rc" -ne 0 ]]; then
  cat "$launch_log" >&2
  echo "P1-01 runtime probe failed with exit code $probe_rc" >&2
  exit "$probe_rc"
fi
if grep -E 'Traceback|process has died|configuration rejected' "$launch_log"; then
  echo "P1-01 runtime emitted a fatal launch error" >&2
  exit 5
fi
kill "$launch_pid" 2>/dev/null || true
wait "$launch_pid" 2>/dev/null || true
launch_pid=""

# The restart probe owns its three processes and uses another isolated graph.
export ROS_DOMAIN_ID=$((ROS_DOMAIN_ID + 1))
python3 "$workspace_root/scripts/p1_01_runtime_probe.py" --mode manager-restart
echo "p1_01_runtime_smoke=PASS"
echo "functional_tests_promoted=0"
