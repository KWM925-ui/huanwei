"""Load and verify the immutable P1 PC-SIL profile."""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any


EXPECTED_MANIFEST_SOURCES = (
    "config/interfaces/candidate_sources.yaml",
    "config/interfaces/lifecycle_profiles.yaml",
    "config/interfaces/qos_profiles.yaml",
    "config/interfaces/result_codes.yaml",
    "config/interfaces/tf_authority.yaml",
    "config/interfaces/topic_manifest.yaml",
)
LOCK_SCHEMA_VERSION = "1.0.0"


class ProfileError(RuntimeError):
    """The selected runtime profile is invalid or does not match its lock."""


@dataclass(frozen=True)
class ComponentRequirement:
    name: str
    capability_required: bool


@dataclass(frozen=True)
class ProfileConfig:
    """Immutable, hash-bound runtime settings consumed by every P1 node."""

    profile_id: str
    profile_name: str
    config_version: str
    config_hash: str
    use_sim_time: bool
    clock_mode: str
    clock_authority_topic: str
    clock_stall_timeout_ns: int
    readiness_publish_period_ns: int
    readiness_valid_for_ns: int
    readiness_max_origin_age_ns: int
    required_components: tuple[ComponentRequirement, ...]

    @classmethod
    def load(cls, workspace: Path, profile_path: Path, lock_path: Path) -> "ProfileConfig":
        root = workspace.resolve()
        resolved_profile = _resolve_workspace_file(root, profile_path, "profile path")
        resolved_lock = _resolve_workspace_file(root, lock_path, "profile lock path")
        profile = _load_json(resolved_profile)
        lock = _load_json(resolved_lock)
        _validate_profile(profile)
        _validate_lock(root, resolved_profile, profile, lock)
        return cls(
            profile_id=profile["profile_id"],
            profile_name=profile["profile_name"],
            config_version=profile["config_version"],
            config_hash=lock["config_hash"],
            use_sim_time=profile["clock_policy"]["use_sim_time"],
            clock_mode=profile["clock_policy"]["mode"],
            clock_authority_topic=profile["clock_policy"]["authority_topic"],
            clock_stall_timeout_ns=profile["clock_policy"]["stall_timeout_ms"] * 1_000_000,
            readiness_publish_period_ns=profile["readiness_policy"]["publish_period_ms"] * 1_000_000,
            readiness_valid_for_ns=profile["readiness_policy"]["valid_for_ms"] * 1_000_000,
            readiness_max_origin_age_ns=profile["readiness_policy"]["max_origin_age_ms"] * 1_000_000,
            required_components=tuple(
                ComponentRequirement(item["name"], item["capability_required"])
                for item in profile["readiness_policy"]["required_components"]
            ),
        )


def create_lock(workspace: Path, profile_path: Path) -> dict[str, Any]:
    root = workspace.resolve()
    resolved_profile = _resolve_workspace_file(root, profile_path, "profile path")
    profile = _load_json(resolved_profile)
    _validate_profile(profile)
    manifest_tree = _manifest_tree(root, profile["manifest_sources"])
    return {
        "schema_version": LOCK_SCHEMA_VERSION,
        "profile_path": resolved_profile.relative_to(root).as_posix(),
        "profile_sha256": _sha256_file(resolved_profile),
        "manifest_tree": manifest_tree,
        "config_hash": _config_hash(profile, manifest_tree),
    }


def _validate_lock(root: Path, profile_path: Path, profile: dict[str, Any], lock: dict[str, Any]) -> None:
    if lock.get("schema_version") != LOCK_SCHEMA_VERSION:
        raise ProfileError("profile lock schema version mismatch")
    if lock.get("profile_path") != profile_path.relative_to(root).as_posix():
        raise ProfileError("profile lock path mismatch")
    if lock.get("profile_sha256") != _sha256_file(profile_path):
        raise ProfileError("profile content hash mismatch")
    manifest_tree = _manifest_tree(root, profile["manifest_sources"])
    if lock.get("manifest_tree") != manifest_tree:
        raise ProfileError("interface manifest tree hash mismatch")
    if lock.get("config_hash") != _config_hash(profile, manifest_tree):
        raise ProfileError("effective profile config hash mismatch")


def _validate_profile(profile: dict[str, Any]) -> None:
    if profile.get("schema_version") != "1.0.0":
        raise ProfileError("profile schema version must be 1.0.0")
    for key in ("profile_id", "profile_name", "config_version"):
        _require_string(profile.get(key), key)
    if profile["profile_id"] != "P1" or profile["profile_name"] != "PC-SIL":
        raise ProfileError("only the P1 PC-SIL profile is valid for P1-01")
    if profile.get("runtime_switching_allowed") is not False:
        raise ProfileError("runtime profile switching must be disabled")
    if tuple(profile.get("manifest_sources", ())) != EXPECTED_MANIFEST_SOURCES:
        raise ProfileError("profile manifest source set or order drifted")

    clock = profile.get("clock_policy")
    if not isinstance(clock, dict):
        raise ProfileError("clock_policy must be an object")
    expected_clock = {
        "mode": "SIM_TIME",
        "use_sim_time": True,
        "authority_topic": "/clock",
        "logical_authority_count": 1,
        "startup_required_advances": 1,
        "maturity": "PROVISIONAL_P1",
    }
    for key, expected in expected_clock.items():
        if clock.get(key) != expected:
            raise ProfileError(f"P1 clock policy field {key} drifted")
    _require_positive_integer(clock.get("stall_timeout_ms"), "clock_policy.stall_timeout_ms")

    readiness = profile.get("readiness_policy")
    if not isinstance(readiness, dict):
        raise ProfileError("readiness_policy must be an object")
    for key in ("publish_period_ms", "valid_for_ms", "max_origin_age_ms"):
        _require_positive_integer(readiness.get(key), f"readiness_policy.{key}")
    if readiness["publish_period_ms"] != 200 or readiness["valid_for_ms"] != 600:
        raise ProfileError("P1 SystemReadiness period or valid-for budget drifted")
    if readiness["max_origin_age_ms"] != 200:
        raise ProfileError("P1 SystemReadiness max origin age drifted")
    components = readiness.get("required_components")
    if not isinstance(components, list) or not components:
        raise ProfileError("required_components must be a non-empty list")
    names: list[str] = []
    for item in components:
        if not isinstance(item, dict) or set(item) != {"name", "capability_required"}:
            raise ProfileError("each required component needs name and capability_required")
        names.append(_require_string(item["name"], "required component name"))
        if type(item["capability_required"]) is not bool:
            raise ProfileError("capability_required must be boolean")
    if len(names) != len(set(names)):
        raise ProfileError("required component names must be unique")


def _manifest_tree(root: Path, manifest_sources: list[str]) -> dict[str, Any]:
    entries = []
    for source in manifest_sources:
        path = _resolve_workspace_file(root, Path(source), "manifest source")
        entries.append({"path": path.relative_to(root).as_posix(), "sha256": _sha256_file(path)})
    payload = _canonical_json(entries)
    return {
        "algorithm": "sha256(canonical-json([{path,sha256}]))",
        "file_count": len(entries),
        "sha256": hashlib.sha256(payload).hexdigest(),
    }


def _config_hash(profile: dict[str, Any], manifest_tree: dict[str, Any]) -> str:
    return hashlib.sha256(_canonical_json({"profile": profile, "manifest_tree": manifest_tree})).hexdigest()


def _canonical_json(value: Any) -> bytes:
    return json.dumps(value, ensure_ascii=True, sort_keys=True, separators=(",", ":")).encode("ascii")


def _load_json(path: Path) -> dict[str, Any]:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except Exception as exc:  # noqa: BLE001
        raise ProfileError(f"cannot parse {path}: {exc}") from exc
    if not isinstance(value, dict):
        raise ProfileError(f"{path} must contain a JSON object")
    return value


def _resolve_workspace_file(root: Path, path: Path, label: str) -> Path:
    # Keep the lexical package path instead of resolving symlinks. ``colcon
    # --symlink-install`` intentionally points installed assets back to the
    # source tree, while the package-relative path still remains inside the
    # install share directory and is the path recorded by the lock file.
    resolved = path.absolute() if path.is_absolute() else (root / path).absolute()
    try:
        resolved.relative_to(root)
    except ValueError as exc:
        raise ProfileError(f"{label} escapes the workspace: {path}") from exc
    if not resolved.is_file():
        raise ProfileError(f"{label} does not exist: {path}")
    return resolved


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _require_string(value: Any, label: str) -> str:
    if not isinstance(value, str) or not value or value != value.strip():
        raise ProfileError(f"{label} must be a non-empty trimmed string")
    return value


def _require_positive_integer(value: Any, label: str) -> int:
    if type(value) is not int or value <= 0:
        raise ProfileError(f"{label} must be a positive integer")
    return value
