# TestSpec registry

This directory is the BL-05R1 verification-contract registry derived from BL-01 through BL-04. It does not mean that any robot function or test harness is implemented.

## What exists now

- `registry.yaml` contains exactly the 65 canonical `T-*` TestSpec IDs from BL-04.
- Each `T-*.yaml` file is an independent TestSpec containing every field required by BL-04 section 2.
- `p1_linted_catalog.yaml` is the controlled metadata source for the 41 TestSpecs that include P1.
- `requirement_aggregation.yaml` freezes cross-test rules that a flat requirement-to-test list cannot express.
- `generate_specs.ps1` is the controlled generator for the registry and skeleton files.
- `lint_registry.ps1` performs read-only structure, coverage, catalog-consistency, stage-count, and P1 specification checks.

All `.yaml` files use JSON syntax, which is a valid YAML subset. This lets the current Windows environment parse them without adding a YAML dependency.

## Current status and what it means

The registry is intentionally mixed:

- 41 TestSpecs that include P1 are `LINTED`;
- 24 non-P1 TestSpecs remain `PLANNED`;
- 0 TestSpecs are `RUNNABLE`;
- 0 TestSpecs are `EXECUTED`.

`LINTED` means the claim, falsifier, cases, scenario/data version, independent oracle, variables, sample size, formula, threshold, exclusions, observability, artifacts, and gates are reviewable and internally consistent. It does not mean that the harness, scenario assets, content hashes, or test results exist. A `PLANNED` non-P1 file may still contain `TODO` and empty cases; it cannot be used as evidence.

A TestSpec must not advance to `RUNNABLE` until, for every required profile:

1. all required case IDs are explicit, with no wildcard or range shorthand;
2. claim and falsifier are singular and frozen;
3. preconditions, scenario/data version and independent oracle are fixed;
4. variables, sample size, formula, thresholds and allowed exclusions are fixed before execution;
5. observability and evidence artifacts are complete enough to reproduce the conclusion;
6. hardware and official gates are closed or the run is explicitly `BLOCKED`;
7. the specification has passed schema, coverage and authority review.

An empty required case array or any remaining `TODO` keeps a TestSpec below `LINTED`. Missing harness/assets/hashes keeps a `LINTED` TestSpec below `RUNNABLE`. `PLANNED`, `LINTED`, `BLOCKED`, `NOT_SELECTED`, `INCONCLUSIVE` and `INVALID` must never be coerced to `PASS`.

## ID and evidence rules

- `T-*` is the canonical parent TestSpec ID.
- `P1-*`, `P2-*` and `P3-*` are explicit case IDs, not additional parent tests.
- A case may bind to more than one parent when it supplies distinct evidence, such as a watchdog case that also measures braking time.
- Re-running a P1-named case in P2/P3 is recorded under that target profile; the case name alone does not grant a higher evidence level.
- `minimum_evidence_by_profile` prevents P1 simulation evidence from satisfying P2 J6 or P3 real-vehicle claims.
- SUB-only artifact checks use `SUB_ARTIFACT_VALIDATED`; this is distinct from technical P1/P2/P3 evidence.
- `R-HIL-002` has the P1 precheck `P1-HIL-COMPAT-01` under `T-HIL-01`. It can expose model/platform compatibility risk, but it cannot satisfy the required P2 J6 evidence.

## Aggregation rules

The separate aggregation file currently freezes three non-flat relationships:

- HMI requires two genuinely different entrypoints: voice and APP/PWA. Both must use the same typed intent contract and authoritative supervisor state.
- `R-DOC-001` requires both report validation and end-to-end evidence traceability.
- CAN cases expand from the measured capability manifest for the matched board/firmware. Unsupported combinations need explicit evidence and cannot be claimed as supported.

## Lint rules

The linter checks:

- exactly 65 registry entries and 65 `T-*.yaml` files, matching BL-04 with no 66th test;
- all 75 BL-01 requirement and architecture IDs are covered with no orphan;
- every registry entry has domain, obligation, per-profile evidence, cases, gates and aggregation;
- every TestSpec contains all BL-04 section 2 fields;
- the P1 catalog exactly covers all 41 registry entries that include P1, and generated P1 fields still match that catalog;
- all P1 TestSpecs are `LINTED`, contain no placeholder, and have non-empty fields and explicit cases for every required profile;
- all non-P1 TestSpecs remain `PLANNED`;
- registry `stage_counts` and the 226 profile-case bindings / 129 unique case IDs match actual entries;
- the three reviewed aggregation rules retain their exact requirements, parents, operators, entrypoints, evidence sets, and CAN capability expansion;
- the cross-parent sensor-time and hazard cases retain their exact P1/P2/P3 bindings;
- every case binding is explicit and contains no wildcard/range shorthand;
- every referenced spec path exists and every YAML file parses as JSON-compatible YAML.

Run the checks from the repository root:

```powershell
& .\tests\specs\lint_registry.ps1
```

Regeneration is deterministic from the retained source script:

```powershell
& .\tests\specs\generate_specs.ps1
```

Do not hand-mark a generated TestSpec `RUNNABLE`, `EXECUTED`, or `PASS`. The next implementation step is to create and version the referenced P1 scenario, map, dataset, oracle, and harness artifacts, bind their content hashes to each case, and pass an independent promotion review.
