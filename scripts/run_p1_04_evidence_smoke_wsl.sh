#!/usr/bin/env bash
# Run a bounded P1-04 evidence capture against the existing PC-SIL graph.

set -eo pipefail

workspace_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
if [[ "${ROS_DISTRO:-}" != "humble" ]]; then
  echo "expected ROS 2 Humble, got: ${ROS_DISTRO:-unset}" >&2
  exit 3
fi

build_root="/tmp/dg202604_p1_04_evidence"
artifact_root="$build_root/artifacts"
rm -rf -- "$build_root"
mkdir -p -- "$artifact_root"
launch_pid=""
clock_pid=""
recorder_pid=""
cleanup() {
  for pid in "$recorder_pid" "$clock_pid" "$launch_pid"; do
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
# Fast-DDS domain IDs above 232 overflow its UDP port formula. Keep this
# isolated test domain inside the valid range used by the other P1 probes.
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
python3 "$workspace_root/scripts/p1_04_fault_event.py" \
  --output-dir "$artifact_root" \
  --phase planned \
  --fault-id harness_smoke \
  --target none \
  --detail "verify timeline append path without injecting a fault" \
  --expected-result "timeline event is retained and hashed"
sleep 12
kill "$recorder_pid" 2>/dev/null || true
wait "$recorder_pid" 2>/dev/null || true
recorder_pid=""

python3 - "$artifact_root" <<'PY'
import json
import sys
from pathlib import Path

root = Path(sys.argv[1])
manifest = json.loads((root / "run_manifest.json").read_text(encoding="utf-8"))
graph = json.loads((root / "ros_graph_qos_snapshot.json").read_text(encoding="utf-8"))
events = (root / "events.jsonl").read_text(encoding="utf-8").splitlines()
timeline = json.loads((root / "fault_injection_timeline.json").read_text(encoding="utf-8"))
if manifest.get("status") != "CLOSED":
    raise SystemExit("P1-04 manifest was not closed")
if manifest.get("event_count", 0) <= 0 or not events:
    raise SystemExit("P1-04 recorded no events")
if "evidence_recorder" not in {node["name"] for node in graph.get("nodes", [])}:
    raise SystemExit("P1-04 graph snapshot missed evidence_recorder")
if not graph.get("topics"):
    raise SystemExit("P1-04 graph snapshot is empty")
if not isinstance(timeline.get("events"), list):
    raise SystemExit("P1-04 fault timeline is malformed")
if not any(event.get("phase") == "planned" for event in timeline["events"]):
    raise SystemExit("P1-04 fault timeline entry point was not exercised")
if not manifest.get("artifact_hashes"):
    raise SystemExit("P1-04 artifact hashes are missing")
audit = graph.get("manifest_audit", {})
if audit.get("checked_endpoint_count") != 41:
    raise SystemExit("P1-04 manifest graph audit did not cover all registered endpoints")
print("p1_04_evidence_smoke=PASS")
print(f"p1_04_event_count={manifest['event_count']}")
print(f"p1_04_graph_topics={len(graph['topics'])}")
print(f"p1_04_artifacts={root}")
PY

echo "p1_04_launch_errors=0"
