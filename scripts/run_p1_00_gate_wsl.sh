#!/usr/bin/env bash
# Run the P1-00 contract gate from the native WSL workspace.

set -eo pipefail

workspace_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -f "$workspace_root/src/dg202604_interfaces/package.xml" ]]; then
  echo "invalid workspace root: $workspace_root" >&2
  exit 2
fi

python3 "$workspace_root/scripts/validate_contracts.py" "$workspace_root"
lint_script_windows="$(wslpath -w "$workspace_root/tests/specs/lint_registry.ps1")"
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$lint_script_windows"
python3 "$workspace_root/scripts/test_contract_guards.py"

fixture_session_id="$(python3 - "$workspace_root/tests/fixtures/p1_00/fixture_manifest.json" <<'PY'
import json
import sys
from pathlib import Path

manifest = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
print(manifest["session"]["session_id"])
PY
)"
python3 "$workspace_root/scripts/p1_00_fixture_gate.py" \
  "$workspace_root" --session-id "$fixture_session_id"
python3 "$workspace_root/scripts/test_p1_00_fixture_gate.py"

build_root="$(mktemp -d /tmp/dg202604_p1_00_build.XXXXXX)"
cleanup() {
  rm -rf -- "$build_root"
}
trap cleanup EXIT

source /opt/ros/humble/setup.bash
set -u
if [[ "${ROS_DISTRO:-}" != "humble" ]]; then
  echo "expected ROS 2 Humble, got: ${ROS_DISTRO:-unset}" >&2
  exit 3
fi
colcon build \
  --base-paths "$workspace_root/src" \
  --packages-select dg202604_interfaces \
  --build-base "$build_root/build" \
  --install-base "$build_root/install" \
  --symlink-install \
  --cmake-args -DBUILD_TESTING=OFF

echo "p1_00_native_wsl_build=PASS"
