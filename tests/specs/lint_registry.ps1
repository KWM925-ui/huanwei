[CmdletBinding()]
param()

$ErrorActionPreference = 'Stop'
$SpecRoot = $PSScriptRoot
$RepoRoot = Split-Path (Split-Path $SpecRoot -Parent) -Parent
$RegistryPath = Join-Path $SpecRoot 'registry.yaml'
$P1CatalogPath = Join-Path $SpecRoot 'p1_linted_catalog.yaml'
$Bl01Path = Join-Path $RepoRoot 'docs\baseline\01_requirements_traceability_matrix.md'
$Bl04Path = Join-Path $RepoRoot 'docs\baseline\04_verification_matrix_and_parameter_budget.md'
$GeneratorPath = Join-Path $SpecRoot 'generate_specs.ps1'
$Errors = [System.Collections.Generic.List[string]]::new()

function Add-Error([string]$Message) {
    $Errors.Add($Message)
}

function Read-JsonYaml([string]$Path) {
    try {
        Get-Content -Raw -LiteralPath $Path | ConvertFrom-Json
    }
    catch {
        Add-Error "JSON-compatible YAML parse failed: $Path :: $($_.Exception.Message)"
        $null
    }
}

function Test-PlaceholderOrBlank($Value) {
    if ($null -eq $Value) {
        return $true
    }
    if ($Value -is [string]) {
        return [string]::IsNullOrWhiteSpace($Value) -or $Value -match '(?i)\b(TODO|TBD|PLACEHOLDER|FILL[_ -]?ME)\b'
    }
    return $false
}

function Test-NonEmptyArray($Value) {
    return $Value -is [System.Array] -and @($Value).Count -gt 0
}

function Test-JsonEqual($Left, $Right) {
    return ($Left | ConvertTo-Json -Depth 30 -Compress) -ceq ($Right | ConvertTo-Json -Depth 30 -Compress)
}

function Test-ExactStringArray($Actual, [string[]]$Expected) {
    return $Actual -is [System.Array] -and
        @($Actual).Count -eq $Expected.Count -and
        @(Compare-Object @($Actual) $Expected).Count -eq 0
}

function Test-ControlledRegeneration {
    $tempRoot = Join-Path ([System.IO.Path]::GetTempPath()) ("bl05r1_regen_{0}_{1}" -f $PID, ([guid]::NewGuid().ToString('N')))
    try {
        $tempSpecRoot = Join-Path $tempRoot 'tests\specs'
        $tempBaselineRoot = Join-Path $tempRoot 'docs\baseline'
        New-Item -ItemType Directory -Path $tempSpecRoot -Force | Out-Null
        New-Item -ItemType Directory -Path $tempBaselineRoot -Force | Out-Null
        Copy-Item -LiteralPath $GeneratorPath -Destination (Join-Path $tempSpecRoot 'generate_specs.ps1')
        Copy-Item -LiteralPath $P1CatalogPath -Destination (Join-Path $tempSpecRoot 'p1_linted_catalog.yaml')
        Copy-Item -LiteralPath $Bl04Path -Destination (Join-Path $tempBaselineRoot '04_verification_matrix_and_parameter_budget.md')
        & powershell -NoProfile -ExecutionPolicy Bypass -File (Join-Path $tempSpecRoot 'generate_specs.ps1')
        if ($LASTEXITCODE -ne 0) {
            Add-Error "Controlled TestSpec regeneration failed with exit code $LASTEXITCODE."
            return
        }
        $expected = @('registry.yaml') + @(
            Get-ChildItem -LiteralPath $SpecRoot -Filter 'T-*.yaml' -File | ForEach-Object Name | Sort-Object
        )
        foreach ($name in $expected) {
            $actualPath = Join-Path $SpecRoot $name
            $regenPath = Join-Path $tempSpecRoot $name
            if (-not (Test-Path -LiteralPath $regenPath -PathType Leaf)) {
                Add-Error "Controlled regeneration missing generated file: $name"
                continue
            }
            $actualHash = (Get-FileHash -LiteralPath $actualPath -Algorithm SHA256).Hash
            $regenHash = (Get-FileHash -LiteralPath $regenPath -Algorithm SHA256).Hash
            if ($actualHash -cne $regenHash) {
                Add-Error "Generated TestSpec drift from controlled generator: $name"
            }
        }
    }
    catch {
        Add-Error "Controlled TestSpec regeneration check failed: $($_.Exception.Message)"
    }
    finally {
        if (Test-Path -LiteralPath $tempRoot) {
            Remove-Item -LiteralPath $tempRoot -Recurse -Force
        }
    }
}

foreach ($path in @($RegistryPath, $P1CatalogPath, (Join-Path $SpecRoot 'requirement_aggregation.yaml'), $Bl01Path, $Bl04Path)) {
    if (-not (Test-Path -LiteralPath $path -PathType Leaf)) {
        Add-Error "Required file missing: $path"
    }
}
if ($Errors.Count -gt 0) {
    throw ($Errors -join [Environment]::NewLine)
}

$registry = Read-JsonYaml $RegistryPath
$aggregation = Read-JsonYaml (Join-Path $SpecRoot 'requirement_aggregation.yaml')
$p1Catalog = Read-JsonYaml $P1CatalogPath
if ($null -eq $registry -or $null -eq $aggregation -or $null -eq $p1Catalog) {
    throw ($Errors -join [Environment]::NewLine)
}

if ($registry.status -ne 'MIXED') {
    Add-Error "Registry status must be MIXED while P1 specs are LINTED and non-P1 specs remain PLANNED; got $($registry.status)."
}
if ($registry.registry_version -ne '0.3-review' -or $registry.source_baseline -ne 'DG-202604-BL-04 v1.1-baseline') {
    Add-Error "Registry must bind BL-05R1 review version 0.3 and DG-202604-BL-04 v1.1-baseline."
}
if ($p1Catalog.catalog_version -ne '0.3-review') {
    Add-Error "P1 catalog must bind controlled review version 0.3-review."
}
if ($aggregation.schema_version -ne '1.0' -or $aggregation.version -ne '0.3-review' -or $aggregation.status -ne 'LINTED') {
    Add-Error "Requirement aggregation must bind schema 1.0 and reviewed version 0.3-review/LINTED."
}

$bl04Text = Get-Content -Raw -LiteralPath $Bl04Path
$expectedTestIds = @(
    [regex]::Matches($bl04Text, '\bT-[A-Z][A-Z0-9]*(?:-[A-Z][A-Z0-9]*)*-\d{2}\b') |
        ForEach-Object Value |
        Sort-Object -Unique
)
$registryTestIds = @($registry.tests | ForEach-Object test_id | Sort-Object -Unique)
$p1RegistryIds = @(
    $registry.tests |
        Where-Object { @($_.required_profiles) -contains 'P1' } |
        ForEach-Object test_id |
        Sort-Object -Unique
)
$p1CatalogIds = @($p1Catalog.tests.PSObject.Properties.Name | Sort-Object -Unique)

if ($expectedTestIds.Count -ne 65) {
    Add-Error "BL-04 canonical TestSpec count is $($expectedTestIds.Count), expected 65."
}
if (@($registry.tests).Count -ne 65 -or $registryTestIds.Count -ne 65) {
    Add-Error "Registry must contain 65 unique entries; entries=$(@($registry.tests).Count), unique=$($registryTestIds.Count)."
}
$testDiff = @(Compare-Object $expectedTestIds $registryTestIds)
if ($testDiff.Count -gt 0) {
    Add-Error "Registry TestSpec IDs do not exactly match BL-04: $($testDiff | Out-String)"
}
if ($p1RegistryIds.Count -ne 41 -or $p1CatalogIds.Count -ne 41 -or @(Compare-Object $p1RegistryIds $p1CatalogIds).Count -gt 0) {
    Add-Error "P1 catalog must exactly cover the 41 registry entries containing P1; registry=$($p1RegistryIds.Count), catalog=$($p1CatalogIds.Count)."
}

$aggregationRootFields = @($aggregation.PSObject.Properties.Name | Sort-Object)
if (@(Compare-Object $aggregationRootFields @('rules', 'schema_version', 'status', 'version')).Count -gt 0) {
    Add-Error "Requirement aggregation root fields drifted."
}
$aggregationRules = @($aggregation.rules)
$aggregationRuleIds = @($aggregationRules | ForEach-Object rule_id | Sort-Object -Unique)
$expectedAggregationRuleIds = @('AGG-CAN-CAPABILITY-CONDITIONED', 'AGG-DOC-MULTI-EVIDENCE', 'AGG-HMI-TWO-ENTRYPOINTS')
if ($aggregationRules.Count -ne 3 -or @(Compare-Object $aggregationRuleIds $expectedAggregationRuleIds).Count -gt 0) {
    Add-Error "Requirement aggregation must contain exactly the three reviewed rules."
}

$bl01Text = Get-Content -Raw -LiteralPath $Bl01Path
$knownRequirementIds = @(
    [regex]::Matches($bl01Text, '\b(?:R|D|P)-[A-Z][A-Z0-9]*(?:-[A-Z][A-Z0-9]*)*-\d{3}\b') |
        ForEach-Object Value |
        Sort-Object -Unique
)
foreach ($rule in $aggregationRules) {
    foreach ($arrayField in @('requirement_ids', 'parent_test_ids')) {
        $values = @($rule.$arrayField)
        if ($rule.$arrayField -isnot [System.Array] -or $values.Count -eq 0 -or @($values | Sort-Object -Unique).Count -ne $values.Count) {
            Add-Error "Requirement aggregation $($rule.rule_id): $arrayField must be a non-empty unique array."
        }
    }
    foreach ($requirementId in @($rule.requirement_ids)) {
        if ($knownRequirementIds -notcontains $requirementId) {
            Add-Error "Requirement aggregation $($rule.rule_id): unknown requirement $requirementId."
        }
    }
    foreach ($parentId in @($rule.parent_test_ids)) {
        $parent = $registry.tests | Where-Object test_id -eq $parentId | Select-Object -First 1
        if ($null -eq $parent) {
            Add-Error "Requirement aggregation $($rule.rule_id): unknown parent TestSpec $parentId."
        }
        else {
            foreach ($requirementId in @($rule.requirement_ids)) {
                if (@($parent.requirement_ids) -notcontains $requirementId) {
                    Add-Error "Requirement aggregation $($rule.rule_id): parent $parentId does not cover $requirementId."
                }
            }
        }
    }
    foreach ($proseField in @('pass_rule', 'failure_rule')) {
        if (Test-PlaceholderOrBlank $rule.$proseField) {
            Add-Error "Requirement aggregation $($rule.rule_id): $proseField must be reviewed text."
        }
    }
}

$hmiRule = $aggregationRules | Where-Object rule_id -eq 'AGG-HMI-TWO-ENTRYPOINTS' | Select-Object -First 1
$expectedHmiDimensions = [ordered]@{
    entrypoints = @(
        [ordered]@{ entrypoint_id = 'VOICE'; required = $true },
        [ordered]@{ entrypoint_id = 'APP_OR_PWA'; required = $true; official_gate = 'Q6_PWA_ACCEPTANCE' }
    )
    shared_intent_contract = $true
    authoritative_state_source = 'mission_supervisor'
    brain_machine_interface_required = $false
}
if (-not (Test-ExactStringArray $hmiRule.requirement_ids @('R-HMI-001')) -or
    -not (Test-ExactStringArray $hmiRule.parent_test_ids @('T-HMI-01')) -or
    $hmiRule.operator -ne 'ALL' -or
    -not (Test-JsonEqual $hmiRule.required_dimensions $expectedHmiDimensions)) {
    Add-Error "Requirement aggregation HMI rule exact semantics drifted."
}

$docRule = $aggregationRules | Where-Object rule_id -eq 'AGG-DOC-MULTI-EVIDENCE' | Select-Object -First 1
$expectedDocEvidence = @(
    'report_structure_and_page_checks',
    'claim_to_requirement_and_test_trace',
    'sampled_report_number_to_raw_artifact_trace',
    'evidence_level_and_gap_disclosure'
)
if (-not (Test-ExactStringArray $docRule.requirement_ids @('R-DOC-001')) -or
    -not (Test-ExactStringArray $docRule.parent_test_ids @('T-REPORT-01', 'T-TRACE-01')) -or
    $docRule.operator -ne 'ALL' -or
    -not (Test-ExactStringArray $docRule.required_evidence $expectedDocEvidence)) {
    Add-Error "Requirement aggregation DOC rule exact semantics drifted."
}
foreach ($parentId in @('T-REPORT-01', 'T-TRACE-01')) {
    $parent = $registry.tests | Where-Object test_id -eq $parentId | Select-Object -First 1
    if (@($parent.required_profiles) -notcontains 'SUB') {
        Add-Error "Requirement aggregation DOC parent $parentId must require SUB."
    }
}

$canRule = $aggregationRules | Where-Object rule_id -eq 'AGG-CAN-CAPABILITY-CONDITIONED' | Select-Object -First 1
$expectedCanParents = 0..8 | ForEach-Object { 'T-CAN-{0:d2}' -f $_ }
$expectedCanActivation = @(
    'matched_board_sku_revision_bsp_oe_image_and_library_hashes_recorded',
    'actual_channel_and_frame_capability_manifest_recorded',
    'Q10_CAN_FIRMWARE_CHANNELS_AND_WIRING_closed_or_explicitly_blocked'
)
$expectedCanAlways = @('T-CAN-00', 'T-CAN-04', 'T-CAN-06', 'T-CAN-07', 'T-CAN-08')
$expectedCanExpansion = @(
    [ordered]@{ capability = 'each_declared_physical_channel'; test_ids = @('T-CAN-01', 'T-CAN-03', 'T-CAN-05') },
    [ordered]@{ capability = 'each_declared_frame_format_and_dlc_combination'; test_ids = @('T-CAN-02') }
)
if (-not (Test-ExactStringArray $canRule.requirement_ids @('P-CAN-001')) -or
    -not (Test-ExactStringArray $canRule.parent_test_ids $expectedCanParents) -or
    $canRule.operator -ne 'ALL_ACTIVATED' -or
    -not (Test-ExactStringArray $canRule.activation_preconditions $expectedCanActivation) -or
    -not (Test-ExactStringArray $canRule.always_activate_when_can_is_vehicle_transport $expectedCanAlways) -or
    -not (Test-JsonEqual $canRule.expand_from_declared_capabilities $expectedCanExpansion)) {
    Add-Error "Requirement aggregation CAN rule exact semantics drifted."
}
$canExpanded = @($canRule.expand_from_declared_capabilities | ForEach-Object { $_.test_ids })
if (@(Compare-Object @($expectedCanAlways + $canExpanded | Sort-Object) @($expectedCanParents | Sort-Object)).Count -gt 0 -or
    @($expectedCanAlways | Where-Object { $canExpanded -contains $_ }).Count -gt 0) {
    Add-Error "Requirement aggregation CAN activation partition must cover each parent exactly once."
}
foreach ($parentId in $expectedCanParents) {
    $parent = $registry.tests | Where-Object test_id -eq $parentId | Select-Object -First 1
    if (@($parent.required_profiles) -notcontains 'P3' -or @($parent.requirement_ids) -notcontains 'P-CAN-001') {
        Add-Error "Requirement aggregation CAN parent $parentId must cover P-CAN-001 at P3."
    }
}
foreach ($proseField in @('not_applicable_rule', 'raw_replay_rule')) {
    if (Test-PlaceholderOrBlank $canRule.$proseField) {
        Add-Error "Requirement aggregation CAN $proseField must be reviewed text."
    }
}
if ($canRule.raw_replay_rule -notmatch 'T-CAN-07' -or $canRule.raw_replay_rule -notmatch 'never use ROS session semantics') {
    Add-Error "Requirement aggregation CAN raw replay rule must preserve the independent raw-CAN claim boundary."
}

$requiredRegistryFields = @(
    'test_id', 'spec_path', 'spec_version', 'status', 'validation_domain',
    'obligation', 'requirement_ids', 'required_profiles',
    'minimum_evidence_by_profile', 'case_ids_by_profile', 'hardware_gates',
    'official_gates', 'aggregation_rule', 'execution_state'
)
$requiredSpecFields = @(
    'test_id', 'version', 'status', 'execution_state', 'requirement_ids', 'claim', 'falsifier', 'profile',
    'preconditions', 'scenario_data_version', 'independent_oracle', 'variables',
    'sample_size', 'metrics_formula', 'threshold', 'allowed_exclusions',
    'observability', 'artifacts', 'hardware_gates', 'official_gates',
    'aggregation_rule', 'runnable_when'
)
$allowedDomains = @('TECHNICAL', 'SUBMISSION_ARTIFACT')
$allowedObligations = @('required', 'optional', 'conditional')
$allowedEvidence = @('DESIGN_ONLY', 'P1_SIM_VALIDATED', 'P2_J6_VALIDATED', 'P3_REAL_VALIDATED', 'SUB_ARTIFACT_VALIDATED', 'OFFICIAL_ACCEPTED')
$allowedStatuses = @('PLANNED', 'SPEC_WRITTEN', 'LINTED', 'RUNNABLE', 'EXECUTED')
$explicitCaseBindings = 0
$uniqueCaseIds = [System.Collections.Generic.HashSet[string]]::new()
$registryRequirementIds = [System.Collections.Generic.HashSet[string]]::new()

foreach ($entry in $registry.tests) {
    $entryFields = @($entry.PSObject.Properties.Name)
    foreach ($field in $requiredRegistryFields) {
        if ($entryFields -notcontains $field) {
            Add-Error "$($entry.test_id): registry field missing: $field"
        }
    }
    $isP1Spec = @($entry.required_profiles) -contains 'P1'
    $expectedStatus = if ($isP1Spec) { 'LINTED' } else { 'PLANNED' }
    if ($allowedStatuses -notcontains $entry.status) {
        Add-Error "$($entry.test_id): invalid registry status $($entry.status)."
    }
    elseif ($entry.status -ne $expectedStatus) {
        Add-Error "$($entry.test_id): expected registry status $expectedStatus, got $($entry.status)."
    }
    if ($entry.execution_state -ne 'NOT_EXECUTED') {
        Add-Error "$($entry.test_id): no execution evidence exists; execution_state must remain NOT_EXECUTED."
    }
    if ($allowedDomains -notcontains $entry.validation_domain) {
        Add-Error "$($entry.test_id): invalid validation_domain: $($entry.validation_domain)"
    }
    if ($allowedObligations -notcontains $entry.obligation) {
        Add-Error "$($entry.test_id): invalid obligation: $($entry.obligation)"
    }
    foreach ($arrayField in @('requirement_ids', 'required_profiles', 'hardware_gates', 'official_gates')) {
        if ($entry.$arrayField -isnot [System.Array]) {
            Add-Error "$($entry.test_id): registry field must always be an array: $arrayField"
        }
    }
    foreach ($requirementId in $entry.requirement_ids) {
        [void]$registryRequirementIds.Add([string]$requirementId)
    }

    $minimumProperties = @($entry.minimum_evidence_by_profile.PSObject.Properties)
    $caseProperties = @($entry.case_ids_by_profile.PSObject.Properties)
    foreach ($profile in $entry.required_profiles) {
        $minimum = $minimumProperties | Where-Object Name -eq $profile
        $cases = $caseProperties | Where-Object Name -eq $profile
        if ($null -eq $minimum) {
            Add-Error "$($entry.test_id): minimum evidence missing for required profile $profile."
        }
        elseif ($allowedEvidence -notcontains $minimum.Value) {
            Add-Error "$($entry.test_id): invalid evidence level $($minimum.Value) for $profile."
        }
        if ($null -eq $cases) {
            Add-Error "$($entry.test_id): case_ids_by_profile missing required profile $profile."
        }
        elseif ($isP1Spec -and @($cases.Value).Count -eq 0) {
            Add-Error "$($entry.test_id): LINTED P1 TestSpec has no explicit case for required profile $profile."
        }
    }
    foreach ($caseProperty in $caseProperties) {
        if ($caseProperty.Value -isnot [System.Array]) {
            Add-Error "$($entry.test_id): case list for $($caseProperty.Name) must always be an array."
        }
        foreach ($caseId in @($caseProperty.Value)) {
            $explicitCaseBindings++
            [void]$uniqueCaseIds.Add([string]$caseId)
            if ($caseId -match '[*?]' -or $caseId -match '\.\.') {
                Add-Error "$($entry.test_id): wildcard or range shorthand is forbidden: $caseId"
            }
            if ($caseId -notmatch '^(?:P[123]|SUB)-[A-Z0-9]+(?:-[A-Z0-9]+)*-\d{2}$') {
                Add-Error "$($entry.test_id): invalid explicit case_id: $caseId"
            }
        }
    }

    $resolvedSpecPath = Join-Path $RepoRoot ($entry.spec_path -replace '/', '\')
    if (-not (Test-Path -LiteralPath $resolvedSpecPath -PathType Leaf)) {
        Add-Error "$($entry.test_id): spec_path does not resolve: $($entry.spec_path)"
        continue
    }
    $spec = Read-JsonYaml $resolvedSpecPath
    if ($null -eq $spec) {
        continue
    }
    if ($spec.test_id -ne $entry.test_id) {
        Add-Error "$($entry.test_id): spec test_id mismatch: $($spec.test_id)"
    }
    if ($spec.status -ne $entry.status) {
        Add-Error "$($entry.test_id): registry/spec status mismatch: registry=$($entry.status), spec=$($spec.status)."
    }
    if ($spec.execution_state -ne $entry.execution_state) {
        Add-Error "$($entry.test_id): registry/spec execution_state mismatch."
    }
    if ($spec.version -ne $entry.spec_version) {
        Add-Error "$($entry.test_id): registry/spec version mismatch."
    }
    foreach ($field in @('validation_domain', 'obligation', 'minimum_evidence_by_profile', 'hardware_gates', 'official_gates', 'aggregation_rule')) {
        if (-not (Test-JsonEqual $entry.$field $spec.$field)) {
            Add-Error "$($entry.test_id): registry/spec canonical semantic field differs: $field"
        }
    }
    $expectedEvidence = [ordered]@{}
    foreach ($profile in @($entry.required_profiles)) {
        $expectedEvidence[$profile] = switch ($profile) {
            'P1' { if ($entry.test_id -in @('T-HIL-01', 'T-ML-01')) { 'DESIGN_ONLY' } else { 'P1_SIM_VALIDATED' } }
            'P2' { 'P2_J6_VALIDATED' }
            'P3' { 'P3_REAL_VALIDATED' }
            'SUB' { 'SUB_ARTIFACT_VALIDATED' }
        }
    }
    if (-not (Test-JsonEqual $entry.minimum_evidence_by_profile $expectedEvidence)) {
        Add-Error "$($entry.test_id): profile evidence level does not match the frozen profile rule."
    }
    $specFields = @($spec.PSObject.Properties.Name)
    foreach ($field in $requiredSpecFields) {
        if ($specFields -notcontains $field) {
            Add-Error "$($entry.test_id): BL-04 section 2 field missing: $field"
        }
    }
    foreach ($arrayField in @('requirement_ids', 'profile', 'preconditions', 'metrics_formula', 'allowed_exclusions', 'observability', 'artifacts', 'hardware_gates', 'official_gates', 'runnable_when')) {
        if ($spec.$arrayField -isnot [System.Array]) {
            Add-Error "$($entry.test_id): skeleton field must always be an array: $arrayField"
        }
    }
    foreach ($caseProperty in @($spec.case_ids_by_profile.PSObject.Properties)) {
        if ($caseProperty.Value -isnot [System.Array]) {
            Add-Error "$($entry.test_id): skeleton case list for $($caseProperty.Name) must always be an array."
        }
    }
    if ($isP1Spec) {
        $catalogProperty = $p1Catalog.tests.PSObject.Properties[$entry.test_id]
        if ($null -eq $catalogProperty) {
            Add-Error "$($entry.test_id): LINTED P1 TestSpec is missing from p1_linted_catalog.yaml."
            continue
        }
        $catalogEntry = $catalogProperty.Value
        $serializedSpec = $spec | ConvertTo-Json -Depth 30 -Compress
        if ($serializedSpec -match '(?i)\b(TODO|TBD|PLACEHOLDER|FILL[_ -]?ME)\b') {
            Add-Error "$($entry.test_id): LINTED TestSpec contains a placeholder token."
        }
        foreach ($field in @('claim', 'falsifier', 'scenario_data_version', 'independent_oracle', 'sample_size')) {
            if (Test-PlaceholderOrBlank $spec.$field) {
                Add-Error "$($entry.test_id): LINTED scalar field is blank or placeholder: $field"
            }
        }
        foreach ($field in @('preconditions', 'metrics_formula', 'allowed_exclusions', 'observability', 'artifacts', 'runnable_when')) {
            if (-not (Test-NonEmptyArray $spec.$field)) {
                Add-Error "$($entry.test_id): LINTED array field must be non-empty: $field"
            }
        }
        foreach ($dimension in @('independent', 'dependent', 'controlled')) {
            if (-not (Test-NonEmptyArray $spec.variables.$dimension)) {
                Add-Error "$($entry.test_id): LINTED variables.$dimension must be a non-empty array."
            }
        }
        foreach ($thresholdField in @('pass', 'warning', 'hard_fail', 'maturity')) {
            if (Test-PlaceholderOrBlank $spec.threshold.$thresholdField) {
                Add-Error "$($entry.test_id): LINTED threshold.$thresholdField is blank or placeholder."
            }
        }
        foreach ($field in @('claim', 'falsifier', 'scenario_data_version', 'independent_oracle', 'sample_size')) {
            if ($spec.$field -cne $catalogEntry.$field) {
                Add-Error "$($entry.test_id): generated $field differs from the controlled P1 catalog."
            }
        }
        $expectedPreconditions = @($p1Catalog.defaults.preconditions) + @($catalogEntry.preconditions)
        if (-not (Test-JsonEqual @($spec.preconditions) $expectedPreconditions)) {
            Add-Error "$($entry.test_id): generated preconditions differ from catalog defaults plus test metadata."
        }
        foreach ($field in @('variables', 'metrics_formula', 'threshold')) {
            if (-not (Test-JsonEqual $spec.$field $catalogEntry.$field)) {
                Add-Error "$($entry.test_id): generated $field differs from the controlled P1 catalog."
            }
        }
        foreach ($field in @('allowed_exclusions', 'observability', 'artifacts')) {
            if (-not (Test-JsonEqual @($spec.$field) @($p1Catalog.defaults.$field))) {
                Add-Error "$($entry.test_id): generated $field differs from the controlled P1 catalog defaults."
            }
        }
        if ((Compare-Object @($entry.requirement_ids) @($spec.requirement_ids)).Count -gt 0) {
            Add-Error "$($entry.test_id): registry/spec requirement_ids differ."
        }
        if ((Compare-Object @($entry.required_profiles) @($spec.profile)).Count -gt 0) {
            Add-Error "$($entry.test_id): registry/spec profile sets differ."
        }
        foreach ($profile in $entry.required_profiles) {
            $entryCases = @($entry.case_ids_by_profile.$profile)
            $specCases = @($spec.case_ids_by_profile.$profile)
            if ((Compare-Object $entryCases $specCases).Count -gt 0) {
                Add-Error "$($entry.test_id): registry/spec case IDs differ for $profile."
            }
        }
    }
}

$expectedCrossParentBindings = [ordered]@{
    'P1-SENSOR-TIME-01' = @(
        'T-TIME-01|P1', 'T-TIME-01|P2', 'T-TIME-01|P3',
        'T-IFACE-01|P1', 'T-IFACE-01|P2', 'T-IFACE-01|P3'
    )
    'P1-HAZ-FRESH-01' = @(
        'T-COND-01|P1', 'T-COND-01|P2', 'T-COND-01|P3',
        'T-COND-02|P1', 'T-COND-02|P2', 'T-COND-02|P3',
        'T-SAFE-02|P1', 'T-SAFE-02|P2', 'T-SAFE-02|P3'
    )
    'P1-HAZ-STALE-01' = @(
        'T-FAIL-01|P1', 'T-FAIL-01|P2', 'T-FAIL-01|P3',
        'T-SAFE-04|P1', 'T-SAFE-04|P2', 'T-SAFE-04|P3'
    )
}
foreach ($caseProperty in $expectedCrossParentBindings.GetEnumerator()) {
    $actualBindings = @(
        foreach ($entry in $registry.tests) {
            foreach ($profileProperty in @($entry.case_ids_by_profile.PSObject.Properties)) {
                if (@($profileProperty.Value) -contains $caseProperty.Key) {
                    "$($entry.test_id)|$($profileProperty.Name)"
                }
            }
        }
    )
    if (@(Compare-Object @($actualBindings | Sort-Object) @($caseProperty.Value | Sort-Object)).Count -gt 0) {
        Add-Error "Cross-parent case binding drift for $($caseProperty.Key)."
    }
}

$bl01Text = Get-Content -Raw -LiteralPath $Bl01Path
$expectedRequirementIds = @(
    [regex]::Matches($bl01Text, '\b(?:R|D|P)-[A-Z][A-Z0-9]*(?:-[A-Z][A-Z0-9]*)*-\d{3}\b') |
        ForEach-Object Value |
        Sort-Object -Unique
)
$coveredRequirementIds = @($registryRequirementIds | Sort-Object)
$requirementDiff = @(Compare-Object $expectedRequirementIds $coveredRequirementIds)
if ($expectedRequirementIds.Count -ne 75) {
    Add-Error "BL-01 requirement count is $($expectedRequirementIds.Count), expected 75."
}
if ($requirementDiff.Count -gt 0) {
    Add-Error "Requirement coverage differs from BL-01: $($requirementDiff | Out-String)"
}

$specFiles = @(Get-ChildItem -LiteralPath $SpecRoot -Filter 'T-*.yaml' -File)
if ($specFiles.Count -ne 65) {
    Add-Error "Expected exactly 65 T-*.yaml skeleton files, found $($specFiles.Count)."
}

$actualStageCounts = [ordered]@{
    PLANNED = @($registry.tests | Where-Object status -eq 'PLANNED').Count
    LINTED = @($registry.tests | Where-Object status -eq 'LINTED').Count
    RUNNABLE = @($registry.tests | Where-Object status -eq 'RUNNABLE').Count
    EXECUTED = @($registry.tests | Where-Object status -eq 'EXECUTED').Count
}
if (-not (Test-JsonEqual $registry.stage_counts $actualStageCounts)) {
    Add-Error "Registry stage_counts is stale or inconsistent with its entries."
}
if ($registry.case_statistics.current_profile_bindings -ne $explicitCaseBindings -or
    $registry.case_statistics.current_unique_case_ids -ne $uniqueCaseIds.Count) {
    Add-Error "Registry case_statistics is stale: declared bindings/cases=$($registry.case_statistics.current_profile_bindings)/$($registry.case_statistics.current_unique_case_ids), actual=$explicitCaseBindings/$($uniqueCaseIds.Count)."
}

Test-ControlledRegeneration

if ($Errors.Count -gt 0) {
    throw ($Errors -join [Environment]::NewLine)
}

[ordered]@{
    structure_status = 'STRUCTURE_PASS'
    p1_specification_status = 'LINTED'
    execution_status = 'NOT_EXECUTED'
    p1_entry_spec_gate = 'PASS'
    registry_entries = @($registry.tests).Count
    canonical_test_ids = $registryTestIds.Count
    testspec_files = $specFiles.Count
    requirement_ids_covered = $coveredRequirementIds.Count
    explicit_case_bindings = $explicitCaseBindings
    unique_case_ids = $uniqueCaseIds.Count
    json_compatible_yaml_files_parsed = 3 + $specFiles.Count
    planned_tests = @($registry.tests | Where-Object status -eq 'PLANNED').Count
    linted_tests = @($registry.tests | Where-Object status -eq 'LINTED').Count
    runnable_tests = @($registry.tests | Where-Object status -eq 'RUNNABLE').Count
    executed_tests = @($registry.tests | Where-Object status -eq 'EXECUTED').Count
} | ConvertTo-Json -Depth 5
