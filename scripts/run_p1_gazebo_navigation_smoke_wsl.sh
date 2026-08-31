#!/usr/bin/env bash
# 在原生 WSL ROS 2 Humble 中运行一次隔离的 Gazebo 导航端到端 smoke。
#
# 测试夹具只补齐地图、定位、任务状态、授权和 readiness 输入；它不会
# 发布 vehicle/state、车辆命令或 safety/permit。正式 launch 默认不启用夹具。

set -euo pipefail

workspace_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
install_base="${DG202604_INSTALL_BASE:-/tmp/dg202604_nav_build/install}"
domain="${DG202604_ROS_DOMAIN_ID:-143}"
gazebo_engine="${DG202604_GAZEBO_ENGINE:-classic}"
log_dir="${TMPDIR:-/tmp}/dg202604_p1_navigation_smoke"
launch_log="$log_dir/launch.log"
mkdir -p "$log_dir"
rm -f "$launch_log"

set +u
source /opt/ros/humble/setup.bash
source "$install_base/setup.bash"
set -u
export ROS_DOMAIN_ID="$domain"
export ROS_LOCALHOST_ONLY=1
export LIBGL_ALWAYS_SOFTWARE=1
export PYTHONUNBUFFERED=1
export PYTHONPATH="$workspace_root/src/dg202604_runtime${PYTHONPATH:+:$PYTHONPATH}"

case "$gazebo_engine" in
  classic)
    gazebo_start_paused=true
    ;;
  sim)
    # Fortress is started running in this smoke.  Its control service is not
    # needed, and the probe still verifies the complete command/ACK/odometry
    # path after the runtime snapshots become stable.
    gazebo_start_paused=false
    ;;
  *)
    echo "p1_gazebo_navigation_smoke=FAIL"
    echo "detail=DG202604_GAZEBO_ENGINE must be classic or sim"
    exit 2
    ;;
esac

timeout 3s ros2 daemon stop >/dev/null 2>&1 || true
ros2 launch dg202604_runtime p1_gazebo_sil.launch.py \
  gazebo_engine:="$gazebo_engine" \
  enable_gazebo_gui:=false \
  enable_navigation_test_fixture:=true \
  readiness_fixture_topic:=system/readiness_fixture \
  physical_estop_known:=true \
  enable_mission_supervisor:=false \
  enable_work_safety_interlock:=false \
  enable_plan_store:=false \
  enable_task_executor:=false \
  enable_kinematic_oracle:=false \
  gazebo_start_paused:="$gazebo_start_paused" \
  clock_startup_grace_s:=30.0 \
  >"$launch_log" 2>&1 &
launch_pid=$!

cleanup() {
  kill -INT "$launch_pid" 2>/dev/null || true
  for _ in $(seq 1 30); do
    if ! kill -0 "$launch_pid" 2>/dev/null; then
      break
    fi
    sleep 0.2
  done
  kill -TERM "$launch_pid" 2>/dev/null || true
  wait "$launch_pid" 2>/dev/null || true
  # 只清理本次固定 world 的 Gazebo 进程，避免残留 master 污染后续测试。
  # ros2 launch 会在 world 路径后追加 ``--ros-args`` 和参数文件，不能
  # 要求命令行以 ``p1_ackermann.world`` 结尾；仍以完整 world 名称作为
  # 目标边界，避免误杀其他仿真场景。
  mapfile -t gazebo_pids < <(pgrep -f '^gzserver .*p1_ackermann\\.world( |$)' || true)
  if [[ "${#gazebo_pids[@]}" -gt 0 ]]; then
    kill -TERM "${gazebo_pids[@]}" 2>/dev/null || true
    for _ in $(seq 1 20); do
      alive=0
      for pid in "${gazebo_pids[@]}"; do
        kill -0 "$pid" 2>/dev/null && alive=1
      done
      [[ "$alive" == 0 ]] && break
      sleep 0.1
    done
    kill -KILL "${gazebo_pids[@]}" 2>/dev/null || true
  fi
  if [[ "$gazebo_engine" == "sim" ]]; then
    mapfile -t gazebo_sim_pids < <(pgrep -f 'ign gazebo .*p1_ackermann_fortress\.sdf' || true)
    if [[ "${#gazebo_sim_pids[@]}" -gt 0 ]]; then
      kill -TERM "${gazebo_sim_pids[@]}" 2>/dev/null || true
      sleep 0.5
      kill -KILL "${gazebo_sim_pids[@]}" 2>/dev/null || true
    fi
  fi
}
trap cleanup EXIT

# Classic 以 paused world 启动，需要等待其原生 unpause 服务。Fortress
# smoke 直接以 running world 启动；两条路径都由后续 probe 验证 /clock、
# 全量快照、命令链和实际运动。
unpause_ok=1
if [[ "$gazebo_engine" == "classic" ]]; then
  unpause_ok=0
  for _ in $(seq 1 30); do
    if timeout 2s ros2 service call \
        /unpause_physics std_srvs/srv/Empty "{}" 2>/dev/null \
        | grep -q "response"; then
      unpause_ok=1
      break
    fi
    sleep 0.2
  done
fi
if [[ "$unpause_ok" != "1" ]]; then
  echo "p1_gazebo_navigation_smoke=FAIL"
  echo "detail=Classic Gazebo /unpause_physics 服务不可用"
  echo "launch_log=$launch_log"
  tail -120 "$launch_log" || true
  exit 1
fi

if ! timeout 35s python3 "$workspace_root/scripts/p1_gazebo_navigation_probe.py"; then
  echo "p1_gazebo_navigation_smoke=FAIL"
  echo "launch_log=$launch_log"
  tail -120 "$launch_log" || true
  exit 1
fi

echo "ros_domain_id=$domain"
echo "gazebo_engine=$gazebo_engine"
echo "fixture=synthetic_fixture"
