#!/usr/bin/env bash
# 运行 P2-02 local-DDS handshake smoke；不代表真实跨机或 J6-HIL 验证。

set -euo pipefail

workspace_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
install_base="${DG202604_INSTALL_BASE:-/tmp/dg202604_resume_build/install}"

if [[ ! -f "$workspace_root/src/dg202604_runtime/package.xml" ]]; then
  echo "invalid workspace root: $workspace_root" >&2
  exit 2
fi
if [[ ! -f "$install_base/setup.bash" ]]; then
  echo "missing install setup: $install_base/setup.bash" >&2
  exit 3
fi

set +u
source /opt/ros/humble/setup.bash
source "$install_base/setup.bash"
set -u
if [[ "${ROS_DISTRO:-}" != "humble" ]]; then
  echo "expected ROS 2 Humble, got: ${ROS_DISTRO:-unset}" >&2
  exit 4
fi

export ROS_DOMAIN_ID="${DG202604_ROS_DOMAIN_ID:-143}"
export ROS_LOCALHOST_ONLY=1
export PYTHONPATH="$workspace_root/src/dg202604_runtime${PYTHONPATH:+:$PYTHONPATH}"

python3 "$workspace_root/scripts/p2_02_transport_session_probe.py"
