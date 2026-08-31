#!/usr/bin/env bash
set -euo pipefail

# Capture the live Gazebo-SIL graph through evidence_recorder.  ros2 CLI
# discovery is intentionally not used here: a stale CLI daemon can time out
# while the DDS graph itself is healthy.
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
INSTALL_BASE="${DG202604_INSTALL_BASE:-/tmp/dg202604_build/install9}"
DOMAIN="${DG202604_ROS_DOMAIN_ID:-176}"
OUT="${TMPDIR:-/tmp}/dg202604_p1_gazebo_graph_audit"
LAUNCH_LOG="$OUT/launch.log"
RECORDER_LOG="$OUT/recorder.log"
ARTIFACTS="$OUT/artifacts"

rm -rf -- "$OUT"
mkdir -p -- "$ARTIFACTS"
set +u
source /opt/ros/humble/setup.bash
source "$INSTALL_BASE/setup.bash"
set -u
export ROS_DOMAIN_ID="$DOMAIN"
export ROS_LOCALHOST_ONLY=1
export LIBGL_ALWAYS_SOFTWARE=1

timeout 3s ros2 daemon stop >/dev/null 2>&1 || true
PYTHONUNBUFFERED=1 stdbuf -oL -eL ros2 launch dg202604_runtime p1_gazebo_sil.launch.py >"$LAUNCH_LOG" 2>&1 &
LAUNCH_PID=$!
RECORDER_PID=""

cleanup() {
  if [[ -n "$RECORDER_PID" ]]; then
    kill -TERM "$RECORDER_PID" 2>/dev/null || true
    wait "$RECORDER_PID" 2>/dev/null || true
  fi
  kill -INT "$LAUNCH_PID" 2>/dev/null || true
  for _ in $(seq 1 30); do
    kill -0 "$LAUNCH_PID" 2>/dev/null || break
    sleep 0.2
  done
  kill -TERM "$LAUNCH_PID" 2>/dev/null || true
  wait "$LAUNCH_PID" 2>/dev/null || true
  mapfile -t gazebo_pids < <(pgrep -f '^gzserver .*p1_ackermann\.world$' || true)
  if [[ "${#gazebo_pids[@]}" -gt 0 ]]; then
    kill -KILL "${gazebo_pids[@]}" 2>/dev/null || true
  fi
}
trap cleanup EXIT

ready=0
for _ in $(seq 1 180); do
  if [[ "$(grep -c 'Going to publish joint' "$LAUNCH_LOG" 2>/dev/null || true)" -eq 4 ]]; then
    ready=1
    break
  fi
  kill -0 "$LAUNCH_PID" 2>/dev/null || break
  sleep 0.25
done
if [[ "$ready" != 1 ]]; then
  echo "p1_gazebo_graph_audit=FAIL"
  echo "reason=gazebo_joint_publishers_not_ready"
  tail -120 "$LAUNCH_LOG" || true
  exit 1
fi

RECORDER_EXECUTABLE="$INSTALL_BASE/dg202604_runtime/lib/dg202604_runtime/evidence_recorder"
if [[ ! -x "$RECORDER_EXECUTABLE" ]]; then
  echo "p1_gazebo_graph_audit=FAIL"
  echo "reason=evidence_recorder_executable_missing"
  echo "path=$RECORDER_EXECUTABLE"
  exit 1
fi
python3 "$RECORDER_EXECUTABLE" \
  --ros-args -p output_dir:="$ARTIFACTS" -p snapshot_period_s:=1.0 \
  >"$RECORDER_LOG" 2>&1 &
RECORDER_PID=$!
# DDS 发现和生命周期协调可能晚于 Gazebo 模型加载。除了检查车辆状态流，
# 还要等轮速里程计真正经过 state_estimator_pc 形成 odom -> base_link，
# 再取最终快照；否则启动期间的空快照会把合法图误报为 TF 缺失。
graph_ready=0
for _ in $(seq 1 40); do
  sleep 1
  if python3 - "$ARTIFACTS/ros_graph_qos_snapshot.json" <<'PY' 2>/dev/null
import json
import sys

graph = json.loads(open(sys.argv[1], encoding="utf-8").read())
topics = {item.get("name"): item for item in graph.get("topics", [])}
required = (
    "/clock",
    "/tf",
    "/vehicle/gazebo/truth/odometry",
    "/vehicle/state",
    "/vehicle/command_ack",
    "/vehicle/capabilities",
    "/sensors/wheel/odometry",
)
if not all(topics.get(name, {}).get("publishers") for name in required):
    raise SystemExit(1)
wheel_odom = topics.get("/sensors/wheel/odometry", {})
if not any(
    item.get("node_name") == "state_estimator_pc"
    for item in wheel_odom.get("subscriptions", [])
):
    raise SystemExit(1)
edges = graph.get("tf_authority_snapshot", {}).get("edges", [])
if not any(
    item.get("child") == "base_link"
    and item.get("parents") == ["odom"]
    and int(item.get("sample_count", 0)) >= 2
    for item in edges
):
    raise SystemExit(1)
vehicle_authorities = {
    "/vehicle/state",
    "/vehicle/command_ack",
    "/vehicle/capabilities",
    "/sensors/wheel/odometry",
}
if any(
    [publisher.get("node_name") for publisher in topics[name].get("publishers", [])]
    != ["sim_vehicle_backend"]
    for name in vehicle_authorities
):
    raise SystemExit(1)
PY
  then
    graph_ready=1
    break
  fi
  kill -0 "$RECORDER_PID" 2>/dev/null || break
done
kill -TERM "$RECORDER_PID" 2>/dev/null || true
wait "$RECORDER_PID" 2>/dev/null || true
RECORDER_PID=""
if [[ "$graph_ready" != 1 ]]; then
  echo "graph_discovery_ready=NO"
fi

python3 - "$ARTIFACTS/ros_graph_qos_snapshot.json" <<'PY'
import json
import sys

path = sys.argv[1]
graph = json.loads(open(path, encoding="utf-8").read())
topics = {item["name"]: item for item in graph.get("topics", [])}

def publishers(name):
    return [item.get("node_name", "") for item in topics.get(name, {}).get("publishers", [])]

clock_publishers = publishers("/clock")
tf_publishers = publishers("/tf")
tf_static_publishers = publishers("/tf_static")
truth_topic = next(
    (item for item in graph.get("topics", [])
     if item.get("name") == "/vehicle/gazebo/truth/odometry"),
    None,
)
qos = graph.get("qos_compatibility", {})
tf_status = graph.get("tf_authority_snapshot", {}).get("status", "UNKNOWN")
manifest_audit = graph.get("manifest_audit", {})
manifest_status = manifest_audit.get("status", "UNKNOWN")
manifest_mismatch_count = manifest_audit.get("mismatch_count", -1)

unknown_gazebo_node = "_NODE_NAME_UNKNOWN_"
generic_gazebo_node = "gazebo"

def is_single_gazebo_plugin_publisher(topic, expected_name, expected_type):
    """严格验证 Gazebo Classic plugin 的唯一端点和精确 ROS 类型。

    Fast DDS 对 Gazebo Classic plugin 端点可能只报告
    ``gazebo`` 或 ``_NODE_NAME_UNKNOWN_``。只有一个 endpoint、精确
    消息类型和这两个已实测的解析变体之一同时成立时，才可视为模型声明
    的 plugin；不能把任意未知发布者放行。
    """

    names = [item.get("node_name") for item in topic.get("publishers", [])]
    return bool(
        len(names) == 1
        and names[0] in {expected_name, generic_gazebo_node, unknown_gazebo_node}
        and set(topic.get("types", [])) == {expected_type}
    )

clock_plugin_endpoint_ok = is_single_gazebo_plugin_publisher(
    topics.get("/clock", {}), "gazebo_sim_clock_pc", "rosgraph_msgs/msg/Clock"
)
truth_plugin_endpoint_ok = is_single_gazebo_plugin_publisher(
    truth_topic or {}, "dg202604_truth_p3d", "nav_msgs/msg/Odometry"
)
manifest_errors = manifest_audit.get("errors", [])
only_unresolved_gazebo_clock_mismatch = bool(
    manifest_mismatch_count == 1
    and len(manifest_errors) == 1
    and manifest_errors[0].get("name") == "/clock"
    and manifest_errors[0].get("expected_publisher") == "gazebo_sim_clock_pc"
    and manifest_errors[0].get("observed_publishers")
    in ([generic_gazebo_node], [unknown_gazebo_node])
    and manifest_errors[0].get("observed_types") == ["rosgraph_msgs/msg/Clock"]
)

print(f"clock_publisher_count={len(clock_publishers)}")
print(f"clock_publishers={','.join(clock_publishers) or 'NONE'}")
print(f"tf_publisher_count={len(tf_publishers)}")
print(f"tf_static_publisher_count={len(tf_static_publishers)}")
print(f"tf_authority_status={tf_status}")
print(f"qos_status={qos.get('status', 'UNKNOWN')}")
print(f"qos_incompatible_pair_count={qos.get('incompatible_pair_count', -1)}")
print(
    "manifest_audit_status="
    f"{'RMW_UNRESOLVED_GAZEBO_PLUGIN_ACCEPTED' if only_unresolved_gazebo_clock_mismatch else manifest_status}"
)
print(f"manifest_mismatch_count={manifest_mismatch_count}")

if not clock_plugin_endpoint_ok:
    raise SystemExit(
        "expected exactly one Gazebo /clock plugin publisher with exact Clock type"
    )
if tf_static_publishers:
    raise SystemExit("P1 launch unexpectedly published unregistered static TF")
if tf_status != "OBSERVED_NO_DUPLICATE_PARENT":
    raise SystemExit(f"unexpected TF authority status: {tf_status}")
edges = graph.get("tf_authority_snapshot", {}).get("edges", [])
edge_map = {item.get("child"): item for item in edges}
if edge_map.get("odom", {}).get("parents") != ["map"]:
    raise SystemExit("expected exactly one map -> odom TF edge")
if edge_map.get("base_link", {}).get("parents") != ["odom"]:
    raise SystemExit("expected exactly one odom -> base_link TF edge")
if any("gazebo" in topic.lower() for item in edges for topic in item.get("topics", [])):
    raise SystemExit("Gazebo truth unexpectedly became a business TF authority")
if truth_topic is None:
    raise SystemExit("independent oracle truth topic was not observed")
truth_publishers = {
    item.get("node_name") for item in truth_topic.get("publishers", [])
}
truth_subscriptions = {
    item.get("node_name") for item in truth_topic.get("subscriptions", [])
}
if not truth_plugin_endpoint_ok:
    raise SystemExit(f"unexpected truth publishers: {sorted(truth_publishers)}")
if truth_subscriptions != {"kinematic_oracle"}:
    raise SystemExit(f"truth topic escaped oracle isolation: {sorted(truth_subscriptions)}")
if qos.get("status") == "INCOMPATIBLE":
    raise SystemExit("incompatible QoS pair observed")
if manifest_mismatch_count != 0 and not only_unresolved_gazebo_clock_mismatch:
    raise SystemExit("registered graph authority/type mismatch observed")
if only_unresolved_gazebo_clock_mismatch:
    print("gazebo_plugin_endpoint_names=UNRESOLVED_BY_RMW")
print("p1_gazebo_graph_audit=PASS")
PY
