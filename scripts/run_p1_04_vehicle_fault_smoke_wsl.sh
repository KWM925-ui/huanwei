#!/usr/bin/env bash
# Verify one real P1-04 fault path: kill the vehicle backend and observe the
# independent steady-clock executor watchdog latching the simulated actuator.

set -eo pipefail

workspace_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
set -u
if [[ "${ROS_DISTRO:-}" != "humble" ]]; then
  echo "expected ROS 2 Humble, got: ${ROS_DISTRO:-unset}" >&2
  exit 3
fi

build_root="/tmp/dg202604_p1_04_vehicle_fault"
artifact_root="$build_root/artifacts"
rm -rf -- "$build_root"
mkdir -p -- "$artifact_root"
launch_pid=""
clock_pid=""
recorder_pid=""
vehicle_pid=""

cleanup() {
  for pid in "$recorder_pid" "$vehicle_pid" "$clock_pid" "$launch_pid"; do
    if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
      kill "$pid" 2>/dev/null || true
    fi
  done
  wait "$recorder_pid" 2>/dev/null || true
  wait "$launch_pid" 2>/dev/null || true
  wait "$clock_pid" 2>/dev/null || true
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
export ROS_DOMAIN_ID=$((120 + $$ % 80))

ros2 launch dg202604_runtime p1_pc_sil.launch.py >"$build_root/launch.log" 2>&1 &
launch_pid=$!
python3 "$workspace_root/scripts/p1_03_clock_publisher.py" >"$build_root/clock.log" 2>&1 &
clock_pid=$!
python3 "$build_root/install/dg202604_runtime/lib/dg202604_runtime/evidence_recorder" --ros-args \
  -p output_dir:="$artifact_root" \
  -p snapshot_period_s:=1.0 >"$build_root/recorder.log" 2>&1 &
recorder_pid=$!

sleep 3
vehicle_pid="$(ps -eo pid=,args= | awk -v root="$build_root/install" 'index($0, root "/dg202604_runtime/lib/dg202604_runtime/sim_vehicle_backend") {print $1; exit}')"
if [[ -z "$vehicle_pid" ]]; then
  cat "$build_root/launch.log" >&2
  echo "P1-04 could not resolve vehicle backend PID" >&2
  exit 4
fi

# Do not inject before the backend has produced its first valid state. The
# external watchdog intentionally starts its heartbeat window only then;
# killing earlier would test startup timing rather than backend-loss safety.
for _ in $(seq 1 30); do
  if grep -q '"topic": "/vehicle/state"' "$artifact_root/events.jsonl" 2>/dev/null; then
    break
  fi
  sleep 0.5
done
if ! grep -q '"topic": "/vehicle/state"' "$artifact_root/events.jsonl" 2>/dev/null; then
  echo "P1-04 vehicle backend never produced a recorded state heartbeat" >&2
  exit 5
fi

python3 "$workspace_root/scripts/p1_04_fault_event.py" \
  --output-dir "$artifact_root" --phase planned \
  --fault-id vehicle_backend_kill --target sim_vehicle_backend \
  --detail "terminate the active P1 vehicle backend process" \
  --expected-result "external vehicle watchdog latches safe"
kill "$vehicle_pid"
python3 "$workspace_root/scripts/p1_04_fault_event.py" \
  --output-dir "$artifact_root" --phase injected \
  --fault-id vehicle_backend_kill --target sim_vehicle_backend \
  --detail "SIGTERM delivered to scoped backend PID" \
  --expected-result "backend stops publishing vehicle state"

sleep 1
python3 - "$artifact_root" <<'PY'
import json
import sys
from pathlib import Path

root = Path(sys.argv[1])
events = [
    json.loads(line)
    for line in (root / "events.jsonl").read_text(encoding="utf-8").splitlines()
    if line.strip()
]
trips = [
    event for event in events
    if event.get("topic") == "/sim/executor/vehicle_watchdog_trips"
    and int(event.get("payload", {}).get("data", 0)) > 0
]
inactive = [
    event for event in events
    if event.get("topic") == "/sim/executor/vehicle_active"
    and event.get("payload", {}).get("data") is False
]
if not trips:
    raise SystemExit("vehicle watchdog trip was not observed in evidence")
if not inactive:
    raise SystemExit("vehicle executor did not publish inactive after backend kill")
print("p1_04_vehicle_fault_observed=PASS")
print(f"p1_04_vehicle_watchdog_trip_count={trips[-1]['payload']['data']}")
print("p1_04_vehicle_executor_active=False")
PY

python3 "$workspace_root/scripts/p1_04_fault_event.py" \
  --output-dir "$artifact_root" --phase observed \
  --fault-id vehicle_backend_kill --target sim_executor_watchdogs \
  --detail "vehicle watchdog trip and inactive oracle observed in events.jsonl" \
  --expected-result "vehicle actuator remains latched safe"

kill "$recorder_pid" 2>/dev/null || true
wait "$recorder_pid" 2>/dev/null || true
recorder_pid=""

python3 - "$artifact_root" <<'PY'
import json
import sys
from pathlib import Path

root = Path(sys.argv[1])
manifest = json.loads((root / "run_manifest.json").read_text(encoding="utf-8"))
timeline = json.loads((root / "fault_injection_timeline.json").read_text(encoding="utf-8"))
phases = [event.get("phase") for event in timeline.get("events", [])]
if manifest.get("status") != "CLOSED":
    raise SystemExit("P1-04 fault manifest was not closed")
if phases != ["planned", "injected", "observed"]:
    raise SystemExit(f"unexpected fault timeline phases: {phases}")
if manifest.get("dropped_events", 0) != 0:
    raise SystemExit("P1-04 fault evidence dropped events")
print("p1_04_vehicle_fault_timeline=PASS")
print(f"p1_04_vehicle_fault_artifacts={root}")
PY
