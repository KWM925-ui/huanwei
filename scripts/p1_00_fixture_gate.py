#!/usr/bin/env python3
"""Create or verify the deterministic P1-00 contract-binding fixture."""

from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import sys
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Callable


LOCK_RELATIVE_PATH = Path("tests/fixtures/p1_00/fixture_manifest.json")
SCENARIO_RELATIVE_PATH = Path("tests/fixtures/p1_00/scenario.json")
ORACLE_RELATIVE_PATH = Path("tests/fixtures/p1_00/oracle.json")
EXPECTED_TEST_REFERENCES = ["T-IFACE-01", "T-PROFILE-01", "T-TRACE-01"]
HASH_ALGORITHM = "sha256(canonical-json([{path,sha256}]))"


class BindingError(RuntimeError):
    pass


def load_json(path: Path) -> dict[str, Any]:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except Exception as exc:  # noqa: BLE001 - emit a single gate diagnostic
        raise BindingError(f"cannot parse {path}: {exc}") from exc
    if not isinstance(value, dict):
        raise BindingError(f"{path} must contain a JSON object")
    return value


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def canonical_tree(root: Path, paths: list[Path]) -> dict[str, Any]:
    entries = [
        {"path": path.relative_to(root).as_posix(), "sha256": sha256_file(path)}
        for path in sorted(paths, key=lambda item: item.relative_to(root).as_posix())
    ]
    payload = json.dumps(entries, ensure_ascii=True, sort_keys=True, separators=(",", ":"))
    return {
        "algorithm": HASH_ALGORITHM,
        "file_count": len(entries),
        "sha256": hashlib.sha256(payload.encode("ascii")).hexdigest(),
    }


def discover_idl(root: Path) -> list[Path]:
    package = root / "src/dg202604_interfaces"
    return [path for kind in ("msg", "srv", "action") for path in (package / kind).glob(f"*.{kind}")]


def discover_manifests(root: Path) -> list[Path]:
    return list((root / "config/interfaces").glob("*.yaml"))


def package_version(root: Path) -> str:
    path = root / "src/dg202604_interfaces/package.xml"
    try:
        version = ET.parse(path).getroot().findtext("version")
    except Exception as exc:  # noqa: BLE001
        raise BindingError(f"cannot read package version from {path}: {exc}") from exc
    if not version:
        raise BindingError(f"package version is missing in {path}")
    return version.strip()


def resolve_declared_path(root: Path, value: Any, field_name: str) -> Path:
    if not isinstance(value, str) or not value or Path(value).is_absolute():
        raise BindingError(f"{field_name} must be a non-empty workspace-relative path")
    resolved_root = root.resolve()
    resolved = (root / value).resolve()
    try:
        resolved.relative_to(resolved_root)
    except ValueError as exc:
        raise BindingError(f"{field_name} escapes the workspace: {value}") from exc
    if not resolved.is_file():
        raise BindingError(f"{field_name} does not exist: {value}")
    return resolved


def parse_canonical_uuid(value: Any, field_name: str) -> str:
    if not isinstance(value, str):
        raise BindingError(f"{field_name} must be a UUID string")
    try:
        parsed = uuid.UUID(value)
    except ValueError as exc:
        raise BindingError(f"{field_name} is not a valid UUID: {value}") from exc
    if str(parsed) != value:
        raise BindingError(f"{field_name} must use canonical lowercase UUID form")
    return value


def require_non_empty_string(value: Any, field_name: str) -> str:
    if not isinstance(value, str) or not value.strip() or value != value.strip():
        raise BindingError(f"{field_name} must be a non-empty string")
    return value


def create_lock(root: Path) -> dict[str, Any]:
    scenario = load_json(root / SCENARIO_RELATIVE_PATH)
    oracle = load_json(root / ORACLE_RELATIVE_PATH)
    require_equal(scenario.get("schema_version"), "1.0.0", "scenario schema version")
    scenario_id = require_non_empty_string(scenario.get("scenario_id"), "scenario.scenario_id")
    scenario_version = require_non_empty_string(scenario.get("scenario_version"), "scenario.scenario_version")
    require_equal(oracle.get("schema_version"), "1.0.0", "oracle schema version")
    oracle_id = require_non_empty_string(oracle.get("oracle_id"), "oracle.oracle_id")
    oracle_version = require_non_empty_string(oracle.get("oracle_version"), "oracle.oracle_version")
    entrypoint = require_non_empty_string(oracle.get("entrypoint"), "oracle.entrypoint")
    implementation_path = resolve_declared_path(
        root, oracle.get("implementation_path"), "oracle.implementation_path"
    )
    parse_canonical_uuid(scenario.get("session_id"), "scenario.session_id")
    return {
        "schema_version": "1.0.0",
        "fixture_id": "P1-00-MINIMAL-CONTRACT-BINDING",
        "fixture_version": "1.0.0",
        "scope": "MECHANISM_ONLY_NOT_FUNCTIONAL_TEST_EVIDENCE",
        "testspec_references": EXPECTED_TEST_REFERENCES,
        "contract": {
            "interface_package": "dg202604_interfaces",
            "package_version": package_version(root),
            "idl_source_tree": canonical_tree(root, discover_idl(root)),
            "machine_manifest_tree": canonical_tree(root, discover_manifests(root)),
        },
        "session": {"session_id": scenario["session_id"]},
        "scenario": {
            "path": SCENARIO_RELATIVE_PATH.as_posix(),
            "scenario_id": scenario_id,
            "scenario_version": scenario_version,
            "sha256": sha256_file(root / SCENARIO_RELATIVE_PATH),
        },
        "oracle": {
            "descriptor_path": ORACLE_RELATIVE_PATH.as_posix(),
            "descriptor_sha256": sha256_file(root / ORACLE_RELATIVE_PATH),
            "oracle_id": oracle_id,
            "oracle_version": oracle_version,
            "implementation_path": implementation_path.relative_to(root.resolve()).as_posix(),
            "implementation_sha256": sha256_file(implementation_path),
            "entrypoint": entrypoint,
        },
    }


def require_equal(actual: Any, expected: Any, label: str) -> None:
    if actual != expected:
        raise BindingError(f"{label} mismatch: expected={expected!r}, actual={actual!r}")


def load_oracle(path: Path, entrypoint: Any) -> Callable[[dict[str, Any]], dict[str, Any]]:
    if not isinstance(entrypoint, str) or not entrypoint:
        raise BindingError("oracle entrypoint must be a non-empty string")
    spec = importlib.util.spec_from_file_location("p1_00_bound_oracle", path)
    if spec is None or spec.loader is None:
        raise BindingError(f"cannot load oracle implementation: {path}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    function = getattr(module, entrypoint, None)
    if not callable(function):
        raise BindingError(f"oracle entrypoint is not callable: {entrypoint}")
    return function


def verify(root: Path, runtime_session_id: str) -> dict[str, Any]:
    lock = load_json(root / LOCK_RELATIVE_PATH)
    scenario_path = resolve_declared_path(root, lock.get("scenario", {}).get("path"), "scenario.path")
    oracle_descriptor_path = resolve_declared_path(
        root, lock.get("oracle", {}).get("descriptor_path"), "oracle.descriptor_path"
    )
    scenario = load_json(scenario_path)
    oracle = load_json(oracle_descriptor_path)

    require_equal(lock.get("schema_version"), "1.0.0", "fixture schema version")
    require_equal(lock.get("fixture_version"), "1.0.0", "fixture version")
    require_equal(lock.get("scope"), "MECHANISM_ONLY_NOT_FUNCTIONAL_TEST_EVIDENCE", "fixture scope")
    require_equal(lock.get("testspec_references"), EXPECTED_TEST_REFERENCES, "TestSpec references")
    require_non_empty_string(lock.get("fixture_id"), "fixture_id")

    contract = lock.get("contract", {})
    require_equal(contract.get("interface_package"), "dg202604_interfaces", "interface package")
    require_equal(contract.get("package_version"), package_version(root), "package version")
    require_equal(contract.get("idl_source_tree"), canonical_tree(root, discover_idl(root)), "IDL source tree hash")
    require_equal(
        contract.get("machine_manifest_tree"),
        canonical_tree(root, discover_manifests(root)),
        "machine manifest tree hash",
    )

    locked_session_id = parse_canonical_uuid(lock.get("session", {}).get("session_id"), "lock.session_id")
    require_equal(scenario.get("schema_version"), "1.0.0", "scenario schema version")
    scenario_id = require_non_empty_string(scenario.get("scenario_id"), "scenario.scenario_id")
    scenario_version = require_non_empty_string(scenario.get("scenario_version"), "scenario.scenario_version")
    scenario_session_id = parse_canonical_uuid(scenario.get("session_id"), "scenario.session_id")
    runtime_session_id = parse_canonical_uuid(runtime_session_id, "runtime.session_id")
    require_equal(scenario_session_id, locked_session_id, "scenario session binding")
    require_equal(runtime_session_id, locked_session_id, "runtime session binding")

    locked_scenario = lock.get("scenario", {})
    require_equal(locked_scenario.get("sha256"), sha256_file(scenario_path), "scenario content hash")
    locked_scenario_id = require_non_empty_string(locked_scenario.get("scenario_id"), "lock.scenario_id")
    locked_scenario_version = require_non_empty_string(
        locked_scenario.get("scenario_version"), "lock.scenario_version"
    )
    require_equal(locked_scenario_id, scenario_id, "scenario ID")
    require_equal(locked_scenario_version, scenario_version, "scenario version")

    locked_oracle = lock.get("oracle", {})
    require_equal(oracle.get("schema_version"), "1.0.0", "oracle schema version")
    oracle_id = require_non_empty_string(oracle.get("oracle_id"), "oracle.oracle_id")
    oracle_version = require_non_empty_string(oracle.get("oracle_version"), "oracle.oracle_version")
    entrypoint = require_non_empty_string(oracle.get("entrypoint"), "oracle.entrypoint")
    require_equal(
        locked_oracle.get("descriptor_sha256"),
        sha256_file(oracle_descriptor_path),
        "oracle descriptor hash",
    )
    locked_oracle_id = require_non_empty_string(locked_oracle.get("oracle_id"), "lock.oracle_id")
    locked_oracle_version = require_non_empty_string(
        locked_oracle.get("oracle_version"), "lock.oracle_version"
    )
    locked_entrypoint = require_non_empty_string(locked_oracle.get("entrypoint"), "lock.oracle.entrypoint")
    require_equal(locked_oracle_id, oracle_id, "oracle ID")
    require_equal(locked_oracle_version, oracle_version, "oracle version")
    require_equal(locked_entrypoint, entrypoint, "oracle entrypoint")
    require_equal(
        locked_oracle.get("implementation_path"),
        oracle.get("implementation_path"),
        "oracle implementation path",
    )
    implementation_path = resolve_declared_path(
        root, oracle.get("implementation_path"), "oracle.implementation_path"
    )
    require_equal(
        locked_oracle.get("implementation_sha256"),
        sha256_file(implementation_path),
        "oracle implementation hash",
    )

    oracle_result = load_oracle(implementation_path, entrypoint)(scenario)
    require_equal(oracle_result, scenario.get("expected_oracle_result"), "oracle result")
    return {
        "p1_00_fixture_status": "PASS",
        "fixture_scope": lock["scope"],
        "idl_file_count": contract["idl_source_tree"]["file_count"],
        "manifest_file_count": contract["machine_manifest_tree"]["file_count"],
        "session_binding": "PASS",
        "scenario_binding": "PASS",
        "oracle_binding": "PASS",
        "functional_tests_promoted": 0,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("workspace", nargs="?", default=".", type=Path)
    parser.add_argument("--session-id")
    parser.add_argument("--write-lock", action="store_true")
    args = parser.parse_args()
    root = args.workspace.resolve()
    try:
        if args.write_lock:
            lock = create_lock(root)
            lock_path = root / LOCK_RELATIVE_PATH
            lock_path.write_text(
                json.dumps(lock, ensure_ascii=True, indent=2, sort_keys=False) + "\n", encoding="utf-8"
            )
            print(f"wrote_lock={lock_path}")
            return 0
        if not args.session_id:
            raise BindingError("--session-id is required when verifying the fixture")
        for key, value in verify(root, args.session_id).items():
            print(f"{key}={value}")
        return 0
    except BindingError as exc:
        print("p1_00_fixture_status=FAIL")
        print(f"ERROR: {exc}")
        return 1
    except Exception as exc:  # noqa: BLE001 - keep machine-readable gate failure output
        print("p1_00_fixture_status=FAIL")
        print(f"ERROR: unexpected verifier failure: {exc}")
        return 1


if __name__ == "__main__":
    sys.exit(main())
