[CmdletBinding()]
param()

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$ResolvedWorkspace = Resolve-Path (Join-Path $PSScriptRoot '..')
$WorkspaceRoot = [IO.Path]::GetFullPath($ResolvedWorkspace.ProviderPath)
$Ros2Guard = Join-Path $env:USERPROFILE '.codex\skills\ros2-safety\scripts\ros2_guard.ps1'
& $Ros2Guard -Text 'source /opt/ros/humble/setup.bash; colcon build with ament_python and rclpy' -Operation 'P1-01 ROS 2 Humble build'

# A workspace opened through \\wsl.localhost is already on the native Linux
# filesystem. Do not copy it to a Windows temp path: ROSIDL loses part of a
# non-ASCII path during CMake generation. Delegate to the native WSL gate.
$WslPrefix = '\\wsl.localhost\Ubuntu-22.04'
if ($WorkspaceRoot.StartsWith($WslPrefix, [StringComparison]::OrdinalIgnoreCase)) {
    $NativeWorkspace = $WorkspaceRoot.Substring($WslPrefix.Length).Replace('\', '/')
    if ($NativeWorkspace -notmatch '^/[A-Za-z0-9_./\p{L}\-]+$') {
        throw "Unsafe WSL workspace path: $NativeWorkspace"
    }
    & wsl.exe -d Ubuntu-22.04 --cd $NativeWorkspace -- bash scripts/run_p1_01_gate_wsl.sh
    if ($LASTEXITCODE -ne 0) {
        exit $LASTEXITCODE
    }
    exit 0
}

$PythonLauncher = (Get-Command py.exe -ErrorAction Stop).Source
$PythonPrefix = @('-3.13')
$PythonProbe = & $PythonLauncher -3.13 --version 2>$null
if ($LASTEXITCODE -ne 0) {
    $FallbackPython = Join-Path $env:LocalAppData 'Programs\Python\Python313\python.exe'
    if (-not (Test-Path -LiteralPath $FallbackPython -PathType Leaf)) {
        throw "Python 3.13 is unavailable through py.exe and fallback path: $FallbackPython"
    }
    $PythonLauncher = $FallbackPython
    $PythonPrefix = @()
}
function Invoke-Python {
    param([Parameter(Mandatory)][string[]]$CommandArgs)
    & $PythonLauncher @PythonPrefix @CommandArgs
    if ($LASTEXITCODE -ne 0) { throw "Python command failed: $($CommandArgs -join ' ')" }
}

Invoke-Python @((Join-Path $WorkspaceRoot 'scripts\validate_contracts.py'), $WorkspaceRoot)
Invoke-Python @((Join-Path $WorkspaceRoot 'scripts\p1_01_profile_gate.py'), $WorkspaceRoot)
$env:PYTHONPATH = Join-Path $WorkspaceRoot 'src\dg202604_runtime'
Invoke-Python @('-m', 'unittest', 'discover', '-s', (Join-Path $WorkspaceRoot 'src\dg202604_runtime\test'), '-p', 'test_*.py')

$SystemTemp = [IO.Path]::GetFullPath([IO.Path]::GetTempPath())
$BuildRoot = [IO.Path]::GetFullPath((Join-Path $SystemTemp ("dg202604_p1_01_" + [guid]::NewGuid().ToString('N'))))
$WslBuildRoot = $null
if (-not $BuildRoot.StartsWith($SystemTemp, [StringComparison]::OrdinalIgnoreCase)) {
    throw "Refusing temporary build path outside system temp: $BuildRoot"
}

try {
    New-Item -ItemType Directory -Path (Join-Path $BuildRoot 'src') -Force | Out-Null
    Copy-Item -LiteralPath (Join-Path $WorkspaceRoot 'src\dg202604_interfaces') -Destination (Join-Path $BuildRoot 'src') -Recurse
    Copy-Item -LiteralPath (Join-Path $WorkspaceRoot 'src\dg202604_runtime') -Destination (Join-Path $BuildRoot 'src') -Recurse
    Copy-Item -LiteralPath (Join-Path $WorkspaceRoot 'config') -Destination $BuildRoot -Recurse
    Copy-Item -LiteralPath (Join-Path $WorkspaceRoot 'scripts\build_p1_01_humble.sh') -Destination $BuildRoot

    $PortableBuildRoot = $BuildRoot.Replace('\', '/')
    $WslBuildRoot = (& wsl.exe -d Ubuntu-22.04 --cd / wslpath -u $PortableBuildRoot).Trim()
    if ($LASTEXITCODE -ne 0 -or $WslBuildRoot -notmatch '^/mnt/[a-z]/[A-Za-z0-9_./-]+$') {
        throw "Cannot resolve a safe WSL build path: $WslBuildRoot"
    }
    & wsl.exe -d Ubuntu-22.04 --cd / bash "$WslBuildRoot/build_p1_01_humble.sh" "$WslBuildRoot/src"
    if ($LASTEXITCODE -ne 0) { throw 'P1-01 ROS 2 Humble build failed.' }

    $Smoke = @"
set -e
source /opt/ros/humble/setup.bash
source '$WslBuildRoot/install/setup.bash'
timeout 8s ros2 launch dg202604_runtime p1_pc_sil_infra.launch.py > '$WslBuildRoot/p1_01_launch.log' 2>&1 || test `$? -eq 124
grep -q 'session_manager' '$WslBuildRoot/p1_01_launch.log'
grep -q 'clock_monitor' '$WslBuildRoot/p1_01_launch.log'
grep -q 'system_manager' '$WslBuildRoot/p1_01_launch.log'
printf 'p1_01_runtime_smoke=PASS\n'
"@
    & wsl.exe -d Ubuntu-22.04 --cd / bash -lc $Smoke
    if ($LASTEXITCODE -ne 0) { throw 'P1-01 runtime smoke failed.' }
}
finally {
    if ($WslBuildRoot) {
        & wsl.exe -d Ubuntu-22.04 --cd / bash -lc "rm -rf -- '$WslBuildRoot'" 2>$null
    }
    if (Test-Path -LiteralPath $BuildRoot) {
        $ResolvedBuildRoot = [IO.Path]::GetFullPath($BuildRoot)
        if ($ResolvedBuildRoot.StartsWith($SystemTemp, [StringComparison]::OrdinalIgnoreCase) -and
            [IO.Path]::GetFileName($ResolvedBuildRoot).StartsWith('dg202604_p1_01_', [StringComparison]::Ordinal)) {
            Remove-Item -LiteralPath $ResolvedBuildRoot -Recurse -Force
        }
    }
}

Write-Output 'p1_01_gate=PASS'
Write-Output 'functional_tests_promoted=0'
