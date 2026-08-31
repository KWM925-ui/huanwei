#!/usr/bin/env bash
set -euo pipefail

# Run one isolated P1 Gazebo-SIL bring-up and collect graph evidence from the
# same ROS 2 domain. Keeping launch, sampling, and cleanup in one process
# avoids stale ROS CLI daemons or unrelated Gazebo instances contaminating the
# result.
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
INSTALL_BASE="${DG202604_INSTALL_BASE:-/tmp/dg202604_build/install4}"
DOMAIN="${DG202604_ROS_DOMAIN_ID:-142}"
LOG_DIR="${TMPDIR:-/tmp}/dg202604_p1_gazebo_sil_probe"
LAUNCH_LOG="$LOG_DIR/launch.log"
mkdir -p "$LOG_DIR"
rm -f "$LAUNCH_LOG"

set +u
source /opt/ros/humble/setup.bash
source "$INSTALL_BASE/setup.bash"
set -u
export ROS_DOMAIN_ID="$DOMAIN"
export ROS_LOCALHOST_ONLY=1
export LIBGL_ALWAYS_SOFTWARE=1

timeout 3s ros2 daemon stop >/dev/null 2>&1 || true
# ros2 launch is a Python process.  When stdout is redirected to a file its
# logger can buffer the joint-publisher lines until shutdown, which would make
# the bring-up gate report a false failure even though Gazebo is healthy.
PYTHONUNBUFFERED=1 stdbuf -oL -eL ros2 launch dg202604_runtime p1_gazebo_sil.launch.py >"$LAUNCH_LOG" 2>&1 &
LAUNCH_PID=$!

cleanup() {
  kill -INT "$LAUNCH_PID" 2>/dev/null || true
  for _ in $(seq 1 30); do
    if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
      break
    fi
    sleep 0.2
  done
  kill -TERM "$LAUNCH_PID" 2>/dev/null || true
  wait "$LAUNCH_PID" 2>/dev/null || true
  # Gazebo Classic can ignore SIGTERM while its master thread is shutting
  # down.  Remove only gzserver processes for this fixed P1 world, then use a
  # final SIGKILL if one survives.  This prevents a stale master on port 11345
  # from invalidating the next isolated run.
  mapfile -t gazebo_pids < <(pgrep -f '^gzserver .*p1_ackermann\.world$' || true)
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
}
trap cleanup EXIT

ready=0
for _ in $(seq 1 180); do
  # The command probe below subscribes to the real ROS topics.  Use the
  # current launch log only as a cheap process-ready gate so repeated ROS CLI
  # discovery processes do not perturb the 100 ms command freshness tests.
  if [[ $(grep -c 'Going to publish joint' "$LAUNCH_LOG" 2>/dev/null || true) -eq 4 ]]; then
    ready=1
    break
  fi
  if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    break
  fi
  sleep 0.25
done

if [[ "$ready" != 1 ]]; then
  echo "p1_gazebo_sil_probe=FAIL"
  echo "reason=joint_state_topic_not_visible"
  tail -120 "$LAUNCH_LOG" || true
  exit 1
fi

# The bring-up gate only proves that the raw sensor source is alive.  The
# command probe now verifies the actual authorized-command-to-Gazebo path in
# this same isolated ROS 2 domain before the launch is torn down.
if ! python3 "$ROOT/scripts/p1_gazebo_command_probe.py"; then
  echo "p1_gazebo_sil_probe=FAIL"
  echo "reason=authorized_command_closed_loop"
  exit 1
fi

echo "p1_gazebo_sil_probe=PASS"
echo "ros_domain_id=$DOMAIN"
echo "joint_state_topic=/vehicle/gazebo/joint_states"
echo "wheel_odometry_topic=/sensors/wheel/odometry"
echo "state_source=gazebo_wheel_odometry"
echo "fault_latch_during_bringup=NO"
