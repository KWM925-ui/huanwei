[CmdletBinding()]
param()

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$workspaceRoot = [IO.Path]::GetFullPath((Resolve-Path (Join-Path $PSScriptRoot '..')).ProviderPath)
$ros2Guard = Join-Path $env:USERPROFILE '.codex\skills\ros2-safety\scripts\ros2_guard.ps1'
& $ros2Guard -Text 'source /opt/ros/humble/setup.bash; colcon build with ament_python and rclpy' -Operation 'P1-02 ROS 2 Humble build'

# The canonical source tree is on the native WSL filesystem. Keep the build
# and generated ROSIDL output in WSL /tmp; copying the Chinese path to a
# Windows temp directory reintroduces the path bug already closed in P1-01.
$wslPrefix = '\\wsl.localhost\Ubuntu-22.04'
if (-not $workspaceRoot.StartsWith($wslPrefix, [StringComparison]::OrdinalIgnoreCase)) {
    throw 'P1-02 must be run from the canonical WSL workspace: \\wsl.localhost\Ubuntu-22.04\home\环卫车'
}

$nativeWorkspace = $workspaceRoot.Substring($wslPrefix.Length).Replace('\', '/')
if ($nativeWorkspace -notmatch '^/[A-Za-z0-9_./\p{L}\-]+$') {
    throw "Unsafe WSL workspace path: $nativeWorkspace"
}

& wsl.exe -d Ubuntu-22.04 --cd $nativeWorkspace -- bash scripts/run_p1_02_gate_wsl.sh
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}
