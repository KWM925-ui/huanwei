#!/usr/bin/env bash
# Run the P1-02 backend/watchdog gate in the native WSL workspace.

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

build_root="/tmp/dg202604_p1_02_gate"
rm -rf -- "$build_root"
mkdir -p -- "$build_root"
launch_pid=""
vehicle_pid=""
work_pid=""
cleanup() {
  for pid in "$vehicle_pid" "$work_pid" "$launch_pid"; do
    if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
      kill "$pid" 2>/dev/null || true
    fi
  done
  if [[ -n "$launch_pid" ]]; then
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
echo "p1_02_native_wsl_build=PASS"

set +u
source "$build_root/install/setup.bash"
set -u
# Python tests import generated dg202604_interfaces modules.  Run them only
# after this gate's isolated install has been sourced, so the gate never
# depends on an unrelated developer build or a stale global overlay.
PYTHONPATH="$workspace_root/src/dg202604_runtime${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -m unittest discover \
  -s "$workspace_root/src/dg202604_runtime/test" -p 'test_*.py'
# Fast-DDS rejects domain IDs above 232; keep this isolated run in a stable
# portable range while still avoiding a developer graph in the same domain.
export ROS_DOMAIN_ID=$((100 + $$ % 100))
launch_log="$build_root/p1_02_launch.log"
ros2 launch dg202604_runtime p1_pc_sil.launch.py >"$launch_log" 2>&1 &
launch_pid=$!
sleep 3
if ! kill -0 "$launch_pid" 2>/dev/null; then
  cat "$launch_log" >&2
  echo "P1-02 launch exited before backend probe" >&2
  exit 4
fi

# Match the installed executable path, not a broad process name. This keeps
# the fault injection scoped to the two child processes started by this gate.
vehicle_pid="$(ps -eo pid=,args= | awk -v root="$build_root/install" 'index($0, root "/dg202604_runtime/lib/dg202604_runtime/sim_vehicle_backend") {print $1; exit}')"
work_pid="$(ps -eo pid=,args= | awk -v root="$build_root/install" 'index($0, root "/dg202604_runtime/lib/dg202604_runtime/sim_work_backend") {print $1; exit}')"
if [[ -z "$vehicle_pid" || -z "$work_pid" ]]; then
  cat "$launch_log" >&2
  echo "P1-02 could not resolve backend child PIDs" >&2
  exit 5
fi

set +e
PYTHONPATH="$workspace_root/src/dg202604_runtime${PYTHONPATH:+:$PYTHONPATH}" \
  python3 "$workspace_root/scripts/p1_02_runtime_probe.py" \
  --vehicle-pid "$vehicle_pid" --work-pid "$work_pid"
probe_rc=$?
set -e
if [[ "$probe_rc" -ne 0 ]]; then
  cat "$launch_log" >&2
  echo "P1-02 runtime probe failed with exit code $probe_rc" >&2
  exit "$probe_rc"
fi

if grep -E 'Traceback|configuration rejected' "$launch_log"; then
  cat "$launch_log" >&2
  echo "P1-02 launch emitted a fatal configuration error" >&2
  exit 6
fi

echo "p1_02_runtime_smoke=PASS"
echo "functional_tests_promoted=0"
