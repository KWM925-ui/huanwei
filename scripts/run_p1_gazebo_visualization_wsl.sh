#!/usr/bin/env bash
set -euo pipefail

# 启动带 Gazebo 桌面窗口和 Foxglove bridge 的 P1 可视化入口。
# 该脚本复用正式 SIL launch，不改变命令、安全门或后端身份契约。

workspace_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
install_base="${DG202604_INSTALL_BASE:-/tmp/dg202604_resume_build/install}"
domain="${DG202604_ROS_DOMAIN_ID:-143}"

if [[ ! -f "$install_base/setup.bash" ]]; then
  echo "visualization=FAIL"
  echo "detail=找不到 ROS2 安装目录: $install_base"
  exit 2
fi

set +u
source /opt/ros/humble/setup.bash
source "$install_base/setup.bash"
set -u
export ROS_DOMAIN_ID="$domain"
export ROS_LOCALHOST_ONLY=1
export LIBGL_ALWAYS_SOFTWARE=1
export PYTHONUNBUFFERED=1
export PYTHONPATH="$workspace_root/src/dg202604_runtime${PYTHONPATH:+:$PYTHONPATH}"

foxglove_port="${DG202604_FOXGLOVE_PORT:-8765}"
gazebo_engine="${DG202604_GAZEBO_ENGINE:-sim}"
exec ros2 launch dg202604_runtime p1_gazebo_visualization.launch.py \
  gazebo_engine:="$gazebo_engine" \
  enable_gazebo_gui:=true \
  foxglove_address:=127.0.0.1 \
  foxglove_port:="$foxglove_port" \
  "$@"
