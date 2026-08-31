#!/usr/bin/env bash
set -euo pipefail

# Start the fixed P1 world through gazebo_ros so /clock is produced by the
# simulator. This smoke test checks bring-up only; it does not claim TF,
# navigation, perception, or mission completion.
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# 仿真资源随主仓库提交；不要从本机的嵌套 Git 工作树读取，以保证克隆后
# 的模型 smoke 与打包后的 launch 使用同一份固定资产。
WORLD="$ROOT/simulation_assets/p1_ackermann/worlds/p1_ackermann.world"
MODEL_PATH="$ROOT/simulation_assets/p1_ackermann/models"
PARAMETERS="$ROOT/simulation_assets/p1_ackermann/p1_model_parameters.yaml"
LOG_DIR="${TMPDIR:-/tmp}/dg202604_p1_gazebo_model"
mkdir -p "$LOG_DIR"
LOG_FILE="$LOG_DIR/gazebo.log"

# Humble's setup script reads optional variables that are not always exported.
# Keep nounset for this script, but relax it only while sourcing ROS2.
set +u
source /opt/ros/humble/setup.bash
set -u
# Keep this isolated from other ROS2 sessions and from the user's default
# domain. Both Gazebo and the probe inherit the same deterministic domain.
export ROS_DOMAIN_ID=141
export ROS_LOCALHOST_ONLY=1
export GAZEBO_MODEL_PATH="$MODEL_PATH${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
export GAZEBO_MODEL_PATH="/usr/share/gazebo-11/models:$GAZEBO_MODEL_PATH"
export GAZEBO_RESOURCE_PATH="/usr/share/gazebo-11${GAZEBO_RESOURCE_PATH:+:$GAZEBO_RESOURCE_PATH}"
export LIBGL_ALWAYS_SOFTWARE=1

rm -f "$LOG_FILE"
gzserver --verbose \
  -s libgazebo_ros_init.so \
  -s libgazebo_ros_factory.so \
  --seed 202604 \
  "$WORLD" >"$LOG_FILE" 2>&1 &
SERVER_PID=$!
cleanup() {
  kill "$SERVER_PID" 2>/dev/null || true
  for _ in $(seq 1 20); do
    if ! kill -0 "$SERVER_PID" 2>/dev/null; then
      break
    fi
    sleep 0.1
  done
  # Gazebo Classic may keep its master thread alive after SIGTERM. The smoke
  # test owns this exact PID, so a final SIGKILL is safe and prevents residue.
  kill -9 "$SERVER_PID" 2>/dev/null || true
  wait "$SERVER_PID" 2>/dev/null || true
}
trap cleanup EXIT

ready=0
for _ in $(seq 1 80); do
# The stock server does not print one stable "World loaded" line across
# Gazebo 11 builds. Joint-state advertisements are the deterministic signal
# that the world and vehicle model both finished loading. The Ackermann drive
# plugin must not publish world-pose odometry into the business sensor path; a
# separate P3D truth topic is allowed only for the independent oracle.
  if grep -q "Going to publish joint" "$LOG_FILE" 2>/dev/null; then
    ready=1
    break
  fi
  if ! kill -0 "$SERVER_PID" 2>/dev/null; then
    break
  fi
  sleep 0.25
done

if [[ "$ready" != 1 ]]; then
  echo "p1_gazebo_model_smoke=FAIL"
  tail -80 "$LOG_FILE" || true
  exit 1
fi

# 生成可追溯的场景证据：只记录固定文件和参数清单的 SHA-256，不参与控制。
# 这样每次 smoke 运行都能确认 world、model、插件配置和参数版本没有漂移。
evidence_file="$LOG_DIR/model_evidence.json"
world_hash=$(sha256sum "$WORLD" | awk '{print $1}')
model_hash=$(sha256sum "$MODEL_PATH/dg202604_ackermann/model.sdf" | awk '{print $1}')
config_hash=$(sha256sum "$MODEL_PATH/dg202604_ackermann/model.config" | awk '{print $1}')
parameter_hash=$(sha256sum "$PARAMETERS" | awk '{print $1}')
ackermann_plugin="/opt/ros/humble/lib/libgazebo_ros_ackermann_drive.so"
joint_state_plugin="/opt/ros/humble/lib/libgazebo_ros_joint_state_publisher.so"
truth_plugin="/opt/ros/humble/lib/libgazebo_ros_p3d.so"
for plugin_file in "$ackermann_plugin" "$joint_state_plugin" "$truth_plugin"; do
  if [[ ! -f "$plugin_file" ]]; then
    echo "p1_gazebo_model_smoke=FAIL"
    echo "reason=plugin_file_missing"
    echo "plugin_file=$plugin_file"
    exit 1
  fi
done
ackermann_plugin_hash=$(sha256sum "$ackermann_plugin" | awk '{print $1}')
joint_state_plugin_hash=$(sha256sum "$joint_state_plugin" | awk '{print $1}')
truth_plugin_hash=$(sha256sum "$truth_plugin" | awk '{print $1}')
python3 - "$evidence_file" "$WORLD" "$MODEL_PATH/dg202604_ackermann/model.sdf" "$PARAMETERS" "$world_hash" "$model_hash" "$config_hash" "$parameter_hash" "$ackermann_plugin_hash" "$joint_state_plugin_hash" "$truth_plugin_hash" <<'PY'
import json
import sys
from pathlib import Path

(
    out,
    world,
    model,
    parameters,
    world_hash,
    model_hash,
    config_hash,
    parameter_hash,
    ackermann_plugin_hash,
    joint_state_plugin_hash,
    truth_plugin_hash,
) = sys.argv[1:]
payload = {
    "schema_version": "1.0.0",
    "scope": "P1_SIMULATION_ONLY",
    "world_file": str(Path(world)),
    "world_sha256": world_hash,
    "model_file": str(Path(model)),
    "model_sha256": model_hash,
    "model_config_sha256": config_hash,
    "parameter_file": str(Path(parameters)),
    "parameter_sha256": parameter_hash,
    "random_seed": 202604,
    "plugin_configuration": {
        "ackermann_drive": {
            "name": "libgazebo_ros_ackermann_drive.so",
            "sha256": ackermann_plugin_hash,
        },
        "joint_state_publisher": {
            "name": "libgazebo_ros_joint_state_publisher.so",
            "sha256": joint_state_plugin_hash,
        },
        "truth_oracle": {
            "name": "libgazebo_ros_p3d.so",
            "sha256": truth_plugin_hash,
        },
        "truth_publishes_tf": False,
        "business_world_pose_odometry": False,
    },
}
Path(out).write_text(json.dumps(payload, ensure_ascii=True, indent=2, sort_keys=True) + "\n", encoding="utf-8")
PY

distance_advertisements=$(grep -c "Advertise distance" "$LOG_FILE" || true)
steer_advertisements=$(grep -c "Advertise steerangle" "$LOG_FILE" || true)
joint_advertisements=$(grep -c "Going to publish joint" "$LOG_FILE" || true)
business_world_odom_advertisements=$(grep -c "Advertise odometry" "$LOG_FILE" || true)
fatal_lines=$(grep -Eic "(^|[[:space:]])(ERROR|FATAL|Exception)([[:space:]]|:)" "$LOG_FILE" || true)

if [[ "$business_world_odom_advertisements" != 0 || "$distance_advertisements" != 1 || \
  "$steer_advertisements" != 1 || "$joint_advertisements" != 4 || "$fatal_lines" != 0 ]]; then
  echo "p1_gazebo_model_smoke=FAIL"
  echo "business_world_odometry=$business_world_odom_advertisements distance=$distance_advertisements steerangle=$steer_advertisements joints=$joint_advertisements fatal_lines=$fatal_lines"
  tail -80 "$LOG_FILE" || true
  exit 1
fi

echo "p1_gazebo_model_smoke=PASS"
echo "model_evidence=$evidence_file"
echo "world_sha256=$world_hash"
echo "model_sha256=$model_hash"
echo "parameter_sha256=$parameter_hash"
echo "clock_authority_process=gazebo_ros_init"
echo "business_world_odometry=DISABLED"
echo "oracle_truth_odometry_topic=/vehicle/gazebo/truth/odometry"
echo "wheel_joint_source=/vehicle/gazebo/joint_states"
echo "joint_states_topic=/vehicle/gazebo/joint_states"
echo "truth_tf_publisher=disabled_by_model_plugin"
echo "ros_graph_audit=NOT_EXECUTED"
