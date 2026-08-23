[CmdletBinding()]
param()

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$ResolvedWorkspace = Resolve-Path (Join-Path $PSScriptRoot '..')
$WorkspaceRoot = [IO.Path]::GetFullPath($ResolvedWorkspace.ProviderPath)
$Ros2Guard = Join-Path $env:USERPROFILE '.codex\skills\ros2-safety\scripts\ros2_guard.ps1'
if (-not (Test-Path -LiteralPath $Ros2Guard -PathType Leaf)) {
    throw "ROS 2 safety guard is missing: $Ros2Guard"
}
& $Ros2Guard -Text 'source /opt/ros/humble/setup.bash and colcon build using ament' -Operation 'P1-00 ROS 2 IDL build'

# A workspace opened through \\wsl.localhost is already on the native Linux
# filesystem. Delegate to the native gate so ROSIDL build outputs stay in an
# ASCII temporary directory inside WSL.
$WslPrefix = '\\wsl.localhost\Ubuntu-22.04'
if ($WorkspaceRoot.StartsWith($WslPrefix, [StringComparison]::OrdinalIgnoreCase)) {
    $NativeWorkspace = $WorkspaceRoot.Substring($WslPrefix.Length).Replace('\', '/')
    if ($NativeWorkspace -notmatch '^/[A-Za-z0-9_./\p{L}\-]+$') {
        throw "Unsafe WSL workspace path: $NativeWorkspace"
    }
    & wsl.exe -d Ubuntu-22.04 --cd $NativeWorkspace -- bash scripts/run_p1_00_gate_wsl.sh
    if ($LASTEXITCODE -ne 0) {
        exit $LASTEXITCODE
    }
    exit 0
}

$PythonLauncher = (Get-Command py.exe -ErrorAction Stop).Source

function Invoke-Python {
    param([Parameter(Mandatory)][string[]]$CommandArgs)
    & $PythonLauncher -3.13 @CommandArgs
    if ($LASTEXITCODE -ne 0) {
        throw "Python command failed: $($CommandArgs -join ' ')"
    }
}

Invoke-Python @((Join-Path $WorkspaceRoot 'scripts\validate_contracts.py'), $WorkspaceRoot)

& powershell.exe -NoProfile -ExecutionPolicy Bypass -File (Join-Path $WorkspaceRoot 'tests\specs\lint_registry.ps1')
if ($LASTEXITCODE -ne 0) {
    throw 'TestSpec linter failed.'
}

Invoke-Python @((Join-Path $WorkspaceRoot 'scripts\test_contract_guards.py'))

$FixtureManifest = Get-Content -Raw -LiteralPath (Join-Path $WorkspaceRoot 'tests\fixtures\p1_00\fixture_manifest.json') | ConvertFrom-Json
$FixtureSessionId = [string]$FixtureManifest.session.session_id
Invoke-Python @(
    (Join-Path $WorkspaceRoot 'scripts\p1_00_fixture_gate.py'),
    $WorkspaceRoot,
    '--session-id',
    $FixtureSessionId
)
Invoke-Python @((Join-Path $WorkspaceRoot 'scripts\test_p1_00_fixture_gate.py'))

$SystemTemp = [IO.Path]::GetFullPath([IO.Path]::GetTempPath())
$BuildRoot = [IO.Path]::GetFullPath((Join-Path $SystemTemp ("dg202604_p1_00_" + [guid]::NewGuid().ToString('N'))))
if (-not $BuildRoot.StartsWith($SystemTemp, [StringComparison]::OrdinalIgnoreCase)) {
    throw "Refusing temporary build path outside system temp: $BuildRoot"
}

try {
    $BuildSource = Join-Path $BuildRoot 'src'
    New-Item -ItemType Directory -Path $BuildSource -Force | Out-Null
    Copy-Item -LiteralPath (Join-Path $WorkspaceRoot 'src\dg202604_interfaces') -Destination $BuildSource -Recurse
    Copy-Item -LiteralPath (Join-Path $WorkspaceRoot 'scripts\build_interfaces_humble.sh') -Destination $BuildRoot

    $PortableBuildRoot = $BuildRoot.Replace('\', '/')
    $WslBuildRoot = (& wsl.exe -d Ubuntu-22.04 --cd / wslpath -u $PortableBuildRoot).Trim()
    if ($LASTEXITCODE -ne 0 -or $WslBuildRoot -notmatch '^/mnt/[a-z]/[A-Za-z0-9_./-]+$') {
        throw "Cannot resolve a safe WSL build path: $WslBuildRoot"
    }
    & wsl.exe -d Ubuntu-22.04 --cd / bash "$WslBuildRoot/build_interfaces_humble.sh" "$WslBuildRoot/src/dg202604_interfaces"
    if ($LASTEXITCODE -ne 0) {
        throw 'ROS 2 Humble IDL build failed.'
    }
}
finally {
    if (Test-Path -LiteralPath $BuildRoot) {
        $ResolvedBuildRoot = [IO.Path]::GetFullPath($BuildRoot)
        if ($ResolvedBuildRoot.StartsWith($SystemTemp, [StringComparison]::OrdinalIgnoreCase) -and
            [IO.Path]::GetFileName($ResolvedBuildRoot).StartsWith('dg202604_p1_00_', [StringComparison]::Ordinal)) {
            Remove-Item -LiteralPath $ResolvedBuildRoot -Recurse -Force
        }
    }
}

Write-Output 'p1_00_local_gate=PASS'
Write-Output 'functional_tests_promoted=0'
