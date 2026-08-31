#!/usr/bin/env bash
# P1-05 G-10 证据采集脚本。
#
# 这个脚本只做可复现的测试和只读观察：不修改源代码、不安装依赖、不启动长期服务。
# 所有输出写入调用者指定的证据目录，便于独立复核读取真实 ROS2 结果。
set -u

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
evidence_dir="${1:?用法: $0 <证据目录> [安装目录] }"
install_dir="${2:-/tmp/dg202604_install_delivery}"
mkdir -p "$evidence_dir"

# ROS setup scripts use optional variables that are not defined in a clean
# shell, so temporarily relax nounset while loading the reviewed environment.
set +u
source /opt/ros/humble/setup.bash
source "$install_dir/setup.bash"
set -u

run_capture() {
  local output="$1"
  shift
  "$@" >"$output" 2>&1
  local code=$?
  printf 'EXIT_CODE=%s\n' "$code" >>"$output"
  return "$code"
}

set +e
run_capture "$evidence_dir/test_output.txt" \
  env PYTHONPATH="$repo_root/src/dg202604_runtime:${PYTHONPATH:-}" \
  python3 -m unittest discover -s "$repo_root/src/dg202604_runtime/test" -p 'test_*.py'
test_code=$?

run_capture "$evidence_dir/build_output.txt" \
  colcon --log-base /tmp/dg202604_log_p105_evidence \
    build --build-base /tmp/dg202604_build_p105_evidence \
    --install-base /tmp/dg202604_install_p105_evidence \
    --packages-select dg202604_interfaces dg202604_runtime \
    --cmake-args -DBUILD_TESTING=OFF
build_code=$?

run_capture "$evidence_dir/interface_show.txt" \
  bash -lc 'source /opt/ros/humble/setup.bash; source /tmp/dg202604_install_p105_evidence/setup.bash; ros2 interface show dg202604_interfaces/srv/MissionControl; ros2 interface show dg202604_interfaces/msg/MissionState; ros2 interface show dg202604_interfaces/msg/ExecutionAuthorization'
interface_code=$?

run_capture "$evidence_dir/wire_lifecycle_authority_smoke.txt" \
  env PYTHONPATH="$repo_root/src/dg202604_runtime:${PYTHONPATH:-}" \
  python3 "$repo_root/scripts/p1_05_mission_authority_smoke.py"
smoke_code=$?

git -C "$repo_root" -c safe.directory="$repo_root" status --short >"$evidence_dir/git_status.txt"
git -C "$repo_root" -c safe.directory="$repo_root" diff --stat >"$evidence_dir/git_diff_stat.txt"
git -C "$repo_root" -c safe.directory="$repo_root" rev-parse HEAD >"$evidence_dir/git_head.txt"

printf 'test_exit_code=%s\nbuild_exit_code=%s\ninterface_exit_code=%s\nsmoke_exit_code=%s\n' \
  "$test_code" "$build_code" "$interface_code" "$smoke_code" >"$evidence_dir/exit_codes.txt"

exit $((test_code || build_code || interface_code || smoke_code))
