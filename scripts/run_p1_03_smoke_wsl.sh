#!/usr/bin/env bash
# Run the bounded P1-03 ROS 2 safety-chain smoke in native WSL Humble.

set -eo pipefail

workspace_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
if [[ "${ROS_DISTRO:-}" != "humble" ]]; then
  echo "expected ROS 2 Humble, got: ${ROS_DISTRO:-unset}" >&2
  exit 3
fi

build_root="/tmp/dg202604_p1_03_smoke"
rm -rf -- "$build_root"
mkdir -p -- "$build_root"
launch_pid=""
clock_pid=""
cleanup() {
  for pid in "$clock_pid" "$launch_pid"; do
    if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
      kill "$pid" 2>/dev/null || true
    fi
  done
  wait "$launch_pid" 2>/dev/null || true
  wait "$clock_pid" 2>/dev/null || true
  rm -rf -- "$build_root"
}
trap cleanup EXIT

colcon --log-base "$build_root/log" build \
  --base-paths "$workspace_root/src" \
  --packages-select dg202604_interfaces dg202604_runtime \
  --build-base "$build_root/build" \
  --install-base "$build_root/install" \
  --symlink-install \
  --cmake-args -DBUILD_TESTING=OFF

set +u
source "$build_root/install/setup.bash"
set -u
export ROS_DOMAIN_ID=$((100 + $$ % 100))

launch_log="$build_root/launch.log"
ros2 launch dg202604_runtime p1_pc_sil.launch.py >"$launch_log" 2>&1 &
launch_pid=$!
python3 "$workspace_root/scripts/p1_03_clock_publisher.py" >"$build_root/clock.log" 2>&1 &
clock_pid=$!

set +e
PYTHONPATH="$workspace_root/src/dg202604_runtime${PYTHONPATH:+:$PYTHONPATH}" \
  python3 "$workspace_root/scripts/p1_03_runtime_probe.py" --settle-seconds 12
probe_rc=$?
set -e

kill "$clock_pid" 2>/dev/null || true
kill "$launch_pid" 2>/dev/null || true
wait "$launch_pid" 2>/dev/null || true

if grep -E 'Traceback|configuration rejected|AttributeError|TypeError' "$launch_log"; then
  cat "$launch_log" >&2
  echo "P1-03 launch emitted a fatal node error" >&2
  exit 7
fi
if [[ "$probe_rc" -ne 0 ]]; then
  cat "$launch_log" >&2
  exit "$probe_rc"
fi
echo "p1_03_launch_errors=0"
