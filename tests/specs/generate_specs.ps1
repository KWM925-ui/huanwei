[CmdletBinding()]
param()

$ErrorActionPreference = 'Stop'
$SpecRoot = $PSScriptRoot
$BaselineRoot = Join-Path (Split-Path (Split-Path $SpecRoot -Parent) -Parent) 'docs\baseline'
$Bl04Path = Join-Path $BaselineRoot '04_verification_matrix_and_parameter_budget.md'
$P1CatalogPath = Join-Path $SpecRoot 'p1_linted_catalog.yaml'

function New-Definition {
    param(
        [Parameter(Mandatory)][string]$Id,
        [Parameter(Mandatory)][string[]]$Requirements,
        [Parameter(Mandatory)][string[]]$Profiles,
        [Parameter(Mandatory)][ValidateSet('TECHNICAL', 'SUBMISSION_ARTIFACT')][string]$Domain,
        [Parameter(Mandatory)][ValidateSet('required', 'optional', 'conditional')][string]$Obligation
    )

    [ordered]@{
        test_id = $Id
        requirement_ids = [string[]]@($Requirements)
        required_profiles = [string[]]@($Profiles)
        validation_domain = $Domain
        obligation = $Obligation
    }
}

function New-Gate {
    param(
        [Parameter(Mandatory)][string]$GateId,
        [Parameter(Mandatory)][string[]]$Profiles
    )

    [ordered]@{
        gate_id = $GateId
        profiles = [string[]]@($Profiles)
    }
}

$Definitions = @(
    (New-Definition 'T-ABL-01' @('R-INNO-001', 'R-INNO-003', 'R-VALUE-001') @('P1', 'SUB') 'TECHNICAL' 'required')
    (New-Definition 'T-APP-01' @('R-HMI-003') @('P1', 'P3', 'SUB') 'TECHNICAL' 'required')
    (New-Definition 'T-ARM-01' @('R-DEL-003', 'R-DEL-007') @('P3', 'SUB') 'TECHNICAL' 'conditional')
    (New-Definition 'T-BUDGET-01' @('P-BUDGET-001') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-CAN-00' @('P-CAN-001') @('P3') 'TECHNICAL' 'conditional')
    (New-Definition 'T-CAN-01' @('P-CAN-001') @('P3') 'TECHNICAL' 'conditional')
    (New-Definition 'T-CAN-02' @('P-CAN-001') @('P3') 'TECHNICAL' 'conditional')
    (New-Definition 'T-CAN-03' @('P-CAN-001') @('P3') 'TECHNICAL' 'conditional')
    (New-Definition 'T-CAN-04' @('P-CAN-001') @('P3') 'TECHNICAL' 'conditional')
    (New-Definition 'T-CAN-05' @('P-CAN-001') @('P3') 'TECHNICAL' 'conditional')
    (New-Definition 'T-CAN-06' @('P-CAN-001', 'D-SAFE-001') @('P3') 'TECHNICAL' 'conditional')
    (New-Definition 'T-CAN-07' @('P-CAN-001', 'D-SAFE-002') @('P3') 'TECHNICAL' 'conditional')
    (New-Definition 'T-CAN-08' @('P-CAN-001', 'P-TIME-001') @('P3') 'TECHNICAL' 'conditional')
    (New-Definition 'T-CLN-01' @('R-CLN-002') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-CMD-01' @('D-SAFE-002') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-COND-01' @('R-CLN-005', 'R-INNO-004') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-COND-02' @('R-CLN-006', 'R-INNO-004') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-COND-03' @('R-CLN-005', 'R-CLN-006', 'R-INNO-004') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-COV-01' @('R-CLN-001') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-DATA-01' @('R-DEL-006') @('SUB') 'SUBMISSION_ARTIFACT' 'optional')
    (New-Definition 'T-DEMO-01' @('R-STAGE-001', 'R-STAGE-002', 'R-DEL-002', 'R-DEL-003') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-FAIL-01' @('R-SAFE-003', 'D-SAFE-001', 'P-FAIL-001') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-HIL-01' @('R-HIL-001', 'R-HIL-002') @('P1', 'P2') 'TECHNICAL' 'required')
    (New-Definition 'T-HIL-02' @('R-HIL-003') @('P2') 'TECHNICAL' 'required')
    (New-Definition 'T-HIL-03' @('R-HIL-003', 'D-SAFE-001') @('P2') 'TECHNICAL' 'required')
    (New-Definition 'T-HIL-04' @('R-HIL-004') @('P2') 'TECHNICAL' 'required')
    (New-Definition 'T-HMI-01' @('R-HMI-001') @('P1', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-HMI-02' @('R-HMI-002') @('P1', 'SUB') 'TECHNICAL' 'required')
    (New-Definition 'T-IFACE-01' @('P-ARCH-001', 'P-ARCH-003', 'P-ARCH-004', 'P-ARCH-005', 'P-ARCH-006', 'P-ARCH-007') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-INDUSTRY-01' @('R-DEL-009', 'R-INNO-002') @('SUB') 'SUBMISSION_ARTIFACT' 'optional')
    (New-Definition 'T-KIN-01' @('P-KIN-001') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-LIFE-01' @('P-LIFE-001', 'P-ARCH-007', 'P-FAIL-001') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-LOC-01' @('R-PERF-003') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-MAINT-01' @('R-MAINT-001') @('P3', 'SUB') 'TECHNICAL' 'required')
    (New-Definition 'T-MAP-01' @('R-PERF-005', 'R-DEL-003') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-ML-01' @('P-ML-001') @('P1', 'P2') 'TECHNICAL' 'required')
    (New-Definition 'T-MSN-01' @('R-CLN-003') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-MSN-02' @('R-CLN-004') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-PERC-01' @('R-PERC-001', 'R-PERC-002', 'R-DEL-003') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-PERF-01' @('R-PERF-002') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-PHYS-01' @('R-PERF-001') @('P3') 'TECHNICAL' 'required')
    (New-Definition 'T-PHYS-02' @('R-PERF-004') @('P3') 'TECHNICAL' 'required')
    (New-Definition 'T-PLAN-01' @('R-PLAN-001', 'R-DEL-003') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-PLAN-IDEMP-01' @('R-TASK-001', 'R-TASK-003') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-PROFILE-01' @('R-SCOPE-001', 'R-HIL-001', 'P-ARCH-002') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-REL-01' @('R-REL-001') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-REPORT-01' @('R-DEL-001', 'R-DEL-007', 'R-DOC-001', 'R-COMP-001') @('SUB') 'SUBMISSION_ARTIFACT' 'required')
    (New-Definition 'T-REPRO-01' @('R-DEL-005') @('SUB') 'SUBMISSION_ARTIFACT' 'optional')
    (New-Definition 'T-RESEARCH-01' @('R-DEL-008') @('SUB') 'SUBMISSION_ARTIFACT' 'optional')
    (New-Definition 'T-RESET-01' @('R-SAFE-003', 'R-SAFE-005', 'D-SAFE-001') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-SAFE-01' @('R-SAFE-001') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-SAFE-02' @('R-SAFE-002') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-SAFE-03' @('R-SAFE-004') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-SAFE-04' @('R-SAFE-005') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-SUBMIT-01' @('R-DATE-001', 'R-DATE-002', 'R-DATE-003', 'R-DATE-004') @('SUB') 'SUBMISSION_ARTIFACT' 'required')
    (New-Definition 'T-TASK-01' @('R-TASK-001', 'R-TASK-002') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-TASK-02' @('R-TASK-003') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-TF-01' @('P-TF-001') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-TIME-01' @('P-TIME-001') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-TRACE-01' @('R-COMP-001', 'R-DOC-001', 'R-INNO-003') @('SUB') 'SUBMISSION_ARTIFACT' 'required')
    (New-Definition 'T-UX-01' @('R-UX-001') @('P1', 'P3', 'SUB') 'TECHNICAL' 'required')
    (New-Definition 'T-VALUE-01' @('R-VALUE-001') @('P1', 'P3', 'SUB') 'TECHNICAL' 'required')
    (New-Definition 'T-VERIFY-01' @('R-CLN-002', 'D-CLN-001', 'D-MAP-001') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
    (New-Definition 'T-VIDEO-01' @('R-DEL-004', 'R-COMP-002') @('SUB') 'SUBMISSION_ARTIFACT' 'required')
    (New-Definition 'T-WORK-01' @('R-DEL-002', 'R-DEL-003', 'R-CLN-002') @('P1', 'P2', 'P3') 'TECHNICAL' 'required')
)

$CasesByTest = @{
    'T-CAN-00' = @{ P3 = @('P3-CAN-00') }
    'T-CAN-01' = @{ P3 = @('P3-CAN-01') }
    'T-CAN-02' = @{ P3 = @('P3-CAN-02') }
    'T-CAN-03' = @{ P3 = @('P3-CAN-03') }
    'T-CAN-04' = @{ P3 = @('P3-CAN-04') }
    'T-CAN-05' = @{ P3 = @('P3-CAN-05') }
    'T-CAN-06' = @{ P3 = @('P3-CAN-06') }
    'T-CAN-07' = @{ P3 = @('P3-CAN-07') }
    'T-CAN-08' = @{ P3 = @('P3-CAN-08') }
    'T-CMD-01' = @{
        P1 = @('P1-CMD-01')
        P2 = @('P1-CMD-01')
        P3 = @('P1-CMD-01')
    }
    'T-COND-01' = @{
        P1 = @('P1-COND-01', 'P1-HAZ-FRESH-01')
        P2 = @('P2-COND-01', 'P1-HAZ-FRESH-01')
        P3 = @('P3-COND-01', 'P1-HAZ-FRESH-01')
    }
    'T-COND-02' = @{
        P1 = @('P1-COND-02', 'P1-HAZ-FRESH-01')
        P2 = @('P2-COND-02', 'P1-HAZ-FRESH-01')
        P3 = @('P3-COND-02', 'P1-HAZ-FRESH-01')
    }
    'T-DEMO-01' = @{
        P1 = @()
        P2 = @('P2-HIL-09')
        P3 = @('P3-END-01')
    }
    'T-FAIL-01' = @{
        P1 = @('P1-WD-01', 'P1-WD-02', 'P1-WD-03', 'P1-FAIL-01', 'P1-FAIL-02', 'P1-FAIL-03', 'P1-FAIL-04', 'P1-HAZ-STALE-01')
        P2 = @('P1-WD-01', 'P1-WD-02', 'P1-WD-03', 'P1-FAIL-01', 'P1-FAIL-02', 'P1-FAIL-03', 'P1-FAIL-04', 'P1-HAZ-STALE-01', 'P2-HIL-03', 'P2-HIL-04', 'P2-HIL-05', 'P2-HIL-06', 'P2-HIL-07')
        P3 = @('P1-WD-01', 'P1-WD-02', 'P1-WD-03', 'P1-FAIL-01', 'P1-FAIL-02', 'P1-FAIL-03', 'P1-FAIL-04', 'P1-HAZ-STALE-01', 'P3-WD-01', 'P3-WD-02', 'P3-WD-03', 'P3-WD-04')
    }
    'T-HIL-01' = @{
        P1 = @('P1-HIL-COMPAT-01')
        P2 = @('P2-HIL-01', 'P2-HIL-10')
    }
    'T-HIL-02' = @{ P2 = @('P2-HIL-09') }
    'T-HIL-03' = @{ P2 = @('P2-HIL-03', 'P2-HIL-04', 'P2-HIL-05', 'P2-HIL-06', 'P2-HIL-07', 'P2-HIL-09') }
    'T-HIL-04' = @{ P2 = @('P2-HIL-02', 'P2-HIL-08') }
    'T-IFACE-01' = @{
        P1 = @('P1-IFACE-01', 'P1-SENSOR-TIME-01')
        P2 = @('P2-IFACE-01', 'P1-SENSOR-TIME-01', 'P2-HIL-10')
        P3 = @('P3-IFACE-01', 'P1-SENSOR-TIME-01', 'P3-END-01')
    }
    'T-LIFE-01' = @{
        P1 = @('P1-LIFE-01', 'P1-LIFE-02', 'P1-LIFE-03', 'P1-LIFE-04', 'P1-SHUT-01')
        P2 = @('P1-LIFE-01', 'P1-LIFE-02', 'P1-LIFE-03', 'P1-LIFE-04', 'P1-SHUT-01')
        P3 = @('P1-LIFE-01', 'P1-LIFE-02', 'P1-LIFE-03', 'P1-LIFE-04', 'P1-SHUT-01')
    }
    'T-LOC-01' = @{
        P1 = @()
        P2 = @()
        P3 = @('P3-TF-01')
    }
    'T-ML-01' = @{
        P1 = @()
        P2 = @('P2-HIL-10')
    }
    'T-PROFILE-01' = @{
        P1 = @()
        P2 = @('P2-HIL-09')
        P3 = @('P3-END-01')
    }
    'T-RESET-01' = @{
        P1 = @('P1-ESTOP-01', 'P1-RESET-01')
        P2 = @('P1-ESTOP-01', 'P1-RESET-01')
        P3 = @('P1-ESTOP-01', 'P1-RESET-01', 'P3-ESTOP-01', 'P3-RESET-01')
    }
    'T-SAFE-02' = @{
        P1 = @('P1-SAFE-01', 'P1-HAZ-FRESH-01')
        P2 = @('P2-SAFE-01', 'P1-HAZ-FRESH-01')
        P3 = @('P3-SAFE-01', 'P1-HAZ-FRESH-01')
    }
    'T-SAFE-04' = @{
        P1 = @('P1-WD-01', 'P1-WD-02', 'P1-FAIL-01', 'P1-FAIL-02', 'P1-HAZ-STALE-01', 'P1-ESTOP-01')
        P2 = @('P1-HAZ-STALE-01', 'P2-HIL-03', 'P2-HIL-04')
        P3 = @('P1-HAZ-STALE-01', 'P3-CAN-06', 'P3-WD-01', 'P3-WD-02', 'P3-WD-03', 'P3-ESTOP-01')
    }
    'T-TF-01' = @{
        P1 = @('P1-TF-01', 'P1-TF-02', 'P1-TF-03', 'P1-TF-04')
        P2 = @('P1-TF-01', 'P1-TF-02', 'P1-TF-03', 'P1-TF-04')
        P3 = @('P1-TF-01', 'P3-TF-01')
    }
    'T-TIME-01' = @{
        P1 = @('P1-CLK-01', 'P1-CLK-02', 'P1-CLK-03', 'P1-SENSOR-TIME-01')
        P2 = @('P1-CLK-01', 'P1-CLK-02', 'P1-CLK-03', 'P1-SENSOR-TIME-01', 'P2-CLK-01', 'P2-CLK-02')
        P3 = @('P1-SENSOR-TIME-01', 'P3-CLK-01')
    }
}

$OfficialGates = @{
    'T-APP-01' = @((New-Gate 'Q6_PWA_ACCEPTANCE' @('SUB')))
    'T-ARM-01' = @((New-Gate 'Q1_ARM_REQUIREMENT' @('P3', 'SUB')))
    'T-COND-01' = @((New-Gate 'Q8_OFFICIAL_SCENARIOS_AND_METRICS' @('P3')))
    'T-COND-02' = @((New-Gate 'Q8_OFFICIAL_SCENARIOS_AND_METRICS' @('P3')))
    'T-COND-03' = @((New-Gate 'Q8_OFFICIAL_SCENARIOS_AND_METRICS' @('P3')))
    'T-HMI-02' = @((New-Gate 'Q8_OFFICIAL_DATASET_AND_METRICS' @('SUB')))
    'T-LOC-01' = @((New-Gate 'Q8_OFFICIAL_SCENARIOS_AND_METRICS' @('P3')))
    'T-MAINT-01' = @((New-Gate 'Q2_PHYSICAL_ACCEPTANCE_METHOD' @('P3', 'SUB')))
    'T-MAP-01' = @((New-Gate 'Q8_OFFICIAL_SCENARIOS_AND_METRICS' @('P3')))
    'T-ML-01' = @(
        (New-Gate 'Q3_REQUIRED_MODELS_FOR_QUANTIZATION' @('P2'))
        (New-Gate 'Q4_J6_VERSION_MATRIX' @('P2'))
    )
    'T-PERC-01' = @((New-Gate 'Q8_OFFICIAL_DATASET_AND_METRICS' @('P3')))
    'T-PHYS-01' = @((New-Gate 'Q2_PHYSICAL_ACCEPTANCE_METHOD' @('P3')))
    'T-PHYS-02' = @((New-Gate 'Q2_PHYSICAL_ACCEPTANCE_METHOD' @('P3')))
    'T-SAFE-03' = @((New-Gate 'Q8_OFFICIAL_SCENARIOS_AND_METRICS' @('P3')))
    'T-SUBMIT-01' = @((New-Gate 'Q9_LOGGED_IN_SUBMISSION_RULES' @('SUB')))
    'T-TASK-01' = @(
        (New-Gate 'Q7_TASK_ACCURACY_90_OR_95' @('SUB'))
        (New-Gate 'Q8_OFFICIAL_DATASET_AND_METRICS' @('SUB'))
    )
}

foreach ($hilId in @('T-HIL-01', 'T-HIL-02', 'T-HIL-03', 'T-HIL-04')) {
    $OfficialGates[$hilId] = @(
        (New-Gate 'Q4_J6_VERSION_MATRIX' @('P2'))
        (New-Gate 'Q5_J6_DDS_OR_VENDOR_ADAPTER' @('P2'))
    )
}

foreach ($canId in @('T-CAN-00', 'T-CAN-01', 'T-CAN-02', 'T-CAN-03', 'T-CAN-04', 'T-CAN-05', 'T-CAN-06', 'T-CAN-07', 'T-CAN-08')) {
    $OfficialGates[$canId] = @((New-Gate 'Q10_CAN_FIRMWARE_CHANNELS_AND_WIRING' @('P3')))
}

function Get-MinimumEvidence {
    param([hashtable]$Definition)

    $result = [ordered]@{}
    foreach ($profile in $Definition.required_profiles) {
        $level = switch ($profile) {
            'P1' { 'P1_SIM_VALIDATED' }
            'P2' { 'P2_J6_VALIDATED' }
            'P3' { 'P3_REAL_VALIDATED' }
            'SUB' { 'SUB_ARTIFACT_VALIDATED' }
            default { throw "Unknown profile: $profile" }
        }
        $result[$profile] = $level
    }

    if ($Definition.test_id -eq 'T-HIL-01') {
        $result['P1'] = 'DESIGN_ONLY'
    }
    if ($Definition.test_id -eq 'T-ML-01') {
        $result['P1'] = 'DESIGN_ONLY'
    }

    $result
}

function Get-CasesByProfile {
    param([hashtable]$Definition)

    $result = [ordered]@{}
    $knownCases = $CasesByTest[$Definition.test_id]
    foreach ($profile in $Definition.required_profiles) {
        if ($null -ne $knownCases -and $knownCases.ContainsKey($profile) -and @($knownCases[$profile]).Count -gt 0) {
            $result[$profile] = [string[]]@($knownCases[$profile])
        }
        elseif ($Definition.required_profiles -contains 'P1') {
            $caseStem = $Definition.test_id -replace '^T-', '' -replace '-\d{2}$', ''
            $result[$profile] = [string[]]@("$profile-$caseStem-01")
        }
        else {
            $result[$profile] = [string[]]@()
        }
    }
    $result
}

function Get-HardwareGates {
    param([hashtable]$Definition)

    $gates = [System.Collections.Generic.List[object]]::new()
    if ($Definition.required_profiles -contains 'P2') {
        $gates.Add((New-Gate 'J6_TARGET_AND_TOOLCHAIN_AVAILABLE' @('P2')))
    }
    if ($Definition.required_profiles -contains 'P3') {
        $gates.Add((New-Gate 'REAL_VEHICLE_AND_SAFE_TEST_SITE_AVAILABLE' @('P3')))
    }
    if ($Definition.test_id -like 'T-CAN-*') {
        $gates.Add((New-Gate 'MATCHED_CAN_FIRMWARE_WIRING_AND_ANALYZER' @('P3')))
    }
    if ($Definition.test_id -eq 'T-ARM-01') {
        $gates.Add((New-Gate 'PHYSICAL_ARM_AND_END_EFFECTOR_AVAILABLE' @('P3')))
    }
    if ($Definition.test_id -in @('T-PHYS-01', 'T-PHYS-02', 'T-MAINT-01')) {
        $gates.Add((New-Gate 'PHYSICAL_CLEANING_DEVICE_AVAILABLE' @('P3')))
    }
    @($gates)
}

function Get-AggregationRule {
    param([hashtable]$Definition)

    $method = switch ($Definition.obligation) {
        'required' { 'ALL_REQUIRED_CASES' }
        'optional' { 'IF_SELECTED_ALL_REQUIRED_CASES' }
        'conditional' { 'IF_GATE_TRUE_ALL_REQUIRED_CASES' }
    }

    [ordered]@{
        method = $method
        allowed_conclusions = @('PASS', 'PASS_PROVISIONAL')
        empty_case_policy = if ($Definition.required_profiles -contains 'P1') { 'FORBID_FOR_LINTED' } else { 'KEEP_PLANNED' }
        not_applicable_policy = 'REQUIRE_OWNER_REASON_APPROVAL_AND_ALTERNATIVE_EVIDENCE'
        blocked_policy = 'NEVER_COERCE_TO_PASS'
    }
}

foreach ($requiredPath in @($Bl04Path, $P1CatalogPath)) {
    if (-not (Test-Path -LiteralPath $requiredPath -PathType Leaf)) {
        throw "Required generator input not found: $requiredPath"
    }
}

$bl04Text = Get-Content -Raw -LiteralPath $Bl04Path
$canonicalIds = @(
    [regex]::Matches($bl04Text, '\bT-[A-Z][A-Z0-9]*(?:-[A-Z][A-Z0-9]*)*-\d{2}\b') |
        ForEach-Object Value |
        Sort-Object -Unique
)
$definitionIds = @($Definitions | ForEach-Object test_id | Sort-Object -Unique)
if ($canonicalIds.Count -ne 65 -or $definitionIds.Count -ne 65) {
    throw "Expected exactly 65 canonical tests; BL-04=$($canonicalIds.Count), definitions=$($definitionIds.Count)"
}
if (Compare-Object $canonicalIds $definitionIds) {
    throw 'Generator definitions do not exactly match BL-04 canonical T-* IDs.'
}

$P1Catalog = Get-Content -Raw -LiteralPath $P1CatalogPath | ConvertFrom-Json
$p1DefinitionIds = @(
    $Definitions |
        Where-Object { $_.required_profiles -contains 'P1' } |
        ForEach-Object test_id |
        Sort-Object -Unique
)
$p1CatalogIds = @($P1Catalog.tests.PSObject.Properties.Name | Sort-Object -Unique)
if ($p1DefinitionIds.Count -ne 41 -or $p1CatalogIds.Count -ne 41 -or (Compare-Object $p1DefinitionIds $p1CatalogIds)) {
    throw "P1 linted catalog must exactly cover the 41 P1 TestSpecs; definitions=$($p1DefinitionIds.Count), catalog=$($p1CatalogIds.Count)"
}

$RegistryTests = foreach ($definition in $Definitions) {
    $testId = $definition.test_id
    $isP1Linted = $definition.required_profiles -contains 'P1'
    $entryHardwareGates = [object[]]@(Get-HardwareGates $definition)
    $entryOfficialGates = [object[]]@()
    if ($OfficialGates.ContainsKey($testId)) {
        $entryOfficialGates = [object[]]@($OfficialGates[$testId])
    }
    [ordered]@{
        test_id = $testId
        spec_path = "tests/specs/$testId.yaml"
        spec_version = if ($isP1Linted) { '0.3-linted' } else { '0.1-draft' }
        status = if ($isP1Linted) { 'LINTED' } else { 'PLANNED' }
        execution_state = 'NOT_EXECUTED'
        validation_domain = $definition.validation_domain
        obligation = $definition.obligation
        requirement_ids = [string[]]@($definition.requirement_ids)
        required_profiles = [string[]]@($definition.required_profiles)
        minimum_evidence_by_profile = Get-MinimumEvidence $definition
        case_ids_by_profile = Get-CasesByProfile $definition
        hardware_gates = $entryHardwareGates
        official_gates = $entryOfficialGates
        aggregation_rule = Get-AggregationRule $definition
    }
}

$ProfileCaseBindingCount = 0
$UniqueCaseIds = [System.Collections.Generic.HashSet[string]]::new()
foreach ($registryTest in $RegistryTests) {
    foreach ($caseProperty in $registryTest.case_ids_by_profile.GetEnumerator()) {
        foreach ($caseId in @($caseProperty.Value)) {
            $ProfileCaseBindingCount++
            [void]$UniqueCaseIds.Add([string]$caseId)
        }
    }
}

$Registry = [ordered]@{
    schema_version = '1.0'
    registry_version = '0.3-review'
    source_baseline = 'DG-202604-BL-04 v1.1-baseline'
    status = 'MIXED'
    canonical_test_count = 65
    case_statistics = [ordered]@{
        initial_bl05_profile_bindings = 116
        initial_bl05_unique_case_ids = 53
        current_profile_bindings = $ProfileCaseBindingCount
        current_unique_case_ids = $UniqueCaseIds.Count
        note = 'A binding is one parent/profile-to-case relation; a unique case_id may supply evidence to multiple parents or profiles.'
    }
    stage_counts = [ordered]@{
        PLANNED = @($RegistryTests | Where-Object status -eq 'PLANNED').Count
        LINTED = @($RegistryTests | Where-Object status -eq 'LINTED').Count
        RUNNABLE = @($RegistryTests | Where-Object status -eq 'RUNNABLE').Count
        EXECUTED = @($RegistryTests | Where-Object status -eq 'EXECUTED').Count
    }
    allowed_values = [ordered]@{
        registry_status = @('PLANNED', 'MIXED', 'LINTED', 'RUNNABLE', 'EXECUTED')
        test_status = @('PLANNED', 'SPEC_WRITTEN', 'LINTED', 'RUNNABLE', 'EXECUTED')
        execution_state = @('NOT_EXECUTED', 'EXECUTED_WITHOUT_VALID_RESULT', 'EXECUTED_WITH_RESULT')
        validation_domain = @('TECHNICAL', 'SUBMISSION_ARTIFACT')
        obligation = @('required', 'optional', 'conditional')
        evidence_level = @('DESIGN_ONLY', 'P1_SIM_VALIDATED', 'P2_J6_VALIDATED', 'P3_REAL_VALIDATED', 'SUB_ARTIFACT_VALIDATED', 'OFFICIAL_ACCEPTED')
    }
    tests = @($RegistryTests)
}

$Registry | ConvertTo-Json -Depth 20 | Set-Content -LiteralPath (Join-Path $SpecRoot 'registry.yaml') -Encoding utf8

foreach ($entry in $RegistryTests) {
    $isP1Linted = $entry.status -eq 'LINTED'
    if ($isP1Linted) {
        $metadata = $P1Catalog.tests.PSObject.Properties[$entry.test_id].Value
        $spec = [ordered]@{
            schema_version = '1.0'
            test_id = $entry.test_id
            version = $entry.spec_version
            status = 'LINTED'
            execution_state = 'NOT_EXECUTED'
            validation_domain = $entry.validation_domain
            obligation = $entry.obligation
            requirement_ids = [string[]]@($entry.requirement_ids)
            claim = [string]$metadata.claim
            falsifier = [string]$metadata.falsifier
            profile = [string[]]@($entry.required_profiles)
            minimum_evidence_by_profile = $entry.minimum_evidence_by_profile
            case_ids_by_profile = $entry.case_ids_by_profile
            preconditions = [string[]]@($P1Catalog.defaults.preconditions) + [string[]]@($metadata.preconditions)
            scenario_data_version = [string]$metadata.scenario_data_version
            independent_oracle = [string]$metadata.independent_oracle
            variables = [ordered]@{
                independent = [string[]]@($metadata.variables.independent)
                dependent = [string[]]@($metadata.variables.dependent)
                controlled = [string[]]@($metadata.variables.controlled)
            }
            sample_size = [string]$metadata.sample_size
            metrics_formula = [string[]]@($metadata.metrics_formula)
            threshold = [ordered]@{
                pass = [string]$metadata.threshold.pass
                warning = [string]$metadata.threshold.warning
                hard_fail = [string]$metadata.threshold.hard_fail
                maturity = [string]$metadata.threshold.maturity
            }
            allowed_exclusions = [string[]]@($P1Catalog.defaults.allowed_exclusions)
            observability = [string[]]@($P1Catalog.defaults.observability)
            artifacts = [string[]]@($P1Catalog.defaults.artifacts)
            hardware_gates = [object[]]@($entry.hardware_gates)
            official_gates = [object[]]@($entry.official_gates)
            aggregation_rule = $entry.aggregation_rule
            runnable_when = [string[]]@(
                'all referenced scenario, dataset and oracle content hashes resolve'
                'a reviewed harness implementation is bound to every required case_id'
                'profile gates are closed or the affected case remains BLOCKED'
                'an independent reviewer promotes the specification from LINTED to RUNNABLE'
            )
        }
    }
    else {
        $spec = [ordered]@{
            schema_version = '1.0'
            test_id = $entry.test_id
            version = $entry.spec_version
            status = 'PLANNED'
            execution_state = 'NOT_EXECUTED'
            validation_domain = $entry.validation_domain
            obligation = $entry.obligation
            requirement_ids = [string[]]@($entry.requirement_ids)
            claim = 'TODO: freeze one falsifiable claim before this specification can become executable'
            falsifier = 'TODO: define the result that disproves the claim before execution'
            profile = [string[]]@($entry.required_profiles)
            minimum_evidence_by_profile = $entry.minimum_evidence_by_profile
            case_ids_by_profile = $entry.case_ids_by_profile
            preconditions = [string[]]@()
            scenario_data_version = 'TODO'
            independent_oracle = 'TODO'
            variables = [ordered]@{
                independent = [string[]]@()
                dependent = [string[]]@()
                controlled = [string[]]@()
            }
            sample_size = 'TODO'
            metrics_formula = [string[]]@()
            threshold = [ordered]@{
                pass = 'TODO'
                warning = 'TODO'
                hard_fail = 'TODO'
                maturity = 'TODO'
            }
            allowed_exclusions = [string[]]@()
            observability = [string[]]@()
            artifacts = [string[]]@('run_manifest', 'raw_logs', 'automated_report', 'failure_samples', 'evidence_hashes')
            hardware_gates = [object[]]@($entry.hardware_gates)
            official_gates = [object[]]@($entry.official_gates)
            aggregation_rule = $entry.aggregation_rule
            runnable_when = [string[]]@('replace all TODO fields and pass lint before RUNNABLE')
        }
    }

    $specPath = Join-Path $SpecRoot "$($entry.test_id).yaml"
    $spec | ConvertTo-Json -Depth 20 | Set-Content -LiteralPath $specPath -Encoding utf8
}

Write-Output "Generated registry plus $($Definitions.Count) TestSpec skeletons in $SpecRoot"
