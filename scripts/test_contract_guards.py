#!/usr/bin/env python3
"""Negative tests proving BL-05R1 contract gates reject semantic drift."""

from __future__ import annotations

import json
import shutil
import subprocess
import sys
import tempfile
import unittest
import os
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[1]


def resolve_powershell() -> tuple[str, bool]:
    """返回 PowerShell 可执行文件和是否需要 WSL 路径转换。

    测试可能在原生 Windows 或 WSL2 中运行。WSL 调用 Windows PowerShell
    时，`/home/...` 是 Linux 路径，必须先转成 `\\wsl.localhost\\...`；同时
    显式使用 Bypass，避免当前用户策略把受控只读 linter 拦在测试入口外。
    """

    powershell = shutil.which("powershell") or shutil.which("powershell.exe")
    if powershell is None:
        raise AssertionError("PowerShell is required for the TestSpec linter")
    return powershell, os.name != "nt" and powershell.lower().endswith("powershell.exe")


def powershell_script_command(script: Path) -> list[str]:
    """构造跨 Windows/WSL 的只读 PowerShell 脚本命令。"""

    powershell, needs_wsl_path = resolve_powershell()
    script_arg = script
    if needs_wsl_path:
        converted = subprocess.run(
            ["wslpath", "-w", str(script)],
            check=False,
            capture_output=True,
            text=True,
        )
        if converted.returncode != 0 or not converted.stdout.strip():
            raise AssertionError(
                f"Unable to convert WSL script path for PowerShell: {script}\n"
                f"{converted.stderr}"
            )
        script_arg = converted.stdout.strip()
    return [powershell, "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", str(script_arg)]


class ContractGuardNegativeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        validation = subprocess.run(
            [sys.executable, str(REPO_ROOT / "scripts" / "validate_contracts.py"), str(REPO_ROOT)],
            check=False,
            capture_output=True,
            text=True,
        )
        if validation.returncode != 0:
            raise AssertionError(f"Baseline validator must pass before mutation tests:\n{validation.stdout}")
        lint = subprocess.run(
            powershell_script_command(REPO_ROOT / "tests" / "specs" / "lint_registry.ps1"),
            check=False,
            capture_output=True,
            text=True,
        )
        if lint.returncode != 0:
            raise AssertionError(f"Baseline linter must pass before mutation tests:\n{lint.stdout}\n{lint.stderr}")

    def setUp(self) -> None:
        self.temp_dir = tempfile.TemporaryDirectory(prefix="bl05r1_contract_guard_")
        self.workspace = Path(self.temp_dir.name)
        for directory in ("config", "docs", "scripts", "src", "tests"):
            shutil.copytree(REPO_ROOT / directory, self.workspace / directory)

    def tearDown(self) -> None:
        self.temp_dir.cleanup()

    def run_validator(self) -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            [sys.executable, str(self.workspace / "scripts" / "validate_contracts.py"), str(self.workspace)],
            check=False,
            capture_output=True,
            text=True,
        )

    def run_spec_linter(self) -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            powershell_script_command(self.workspace / "tests" / "specs" / "lint_registry.ps1"),
            check=False,
            capture_output=True,
            text=True,
        )

    @staticmethod
    def replace_once(path: Path, old: str, new: str) -> None:
        original = path.read_text(encoding="utf-8-sig")
        if original.count(old) != 1:
            raise AssertionError(f"Expected one mutation target in {path}: {old!r}")
        path.write_text(original.replace(old, new, 1), encoding="utf-8")

    @staticmethod
    def load_json(path: Path) -> dict:
        return json.loads(path.read_text(encoding="utf-8-sig"))

    @staticmethod
    def write_json(path: Path, value: dict) -> None:
        path.write_text(json.dumps(value, ensure_ascii=True, indent=2) + "\n", encoding="utf-8")

    def mutate_registry_and_spec(self, test_id: str, field: str, value: object) -> None:
        registry_path = self.workspace / "tests" / "specs" / "registry.yaml"
        spec_path = self.workspace / "tests" / "specs" / f"{test_id}.yaml"
        registry = self.load_json(registry_path)
        entry = next(item for item in registry["tests"] if item["test_id"] == test_id)
        entry[field] = value
        spec = self.load_json(spec_path)
        spec[field] = value
        self.write_json(registry_path, registry)
        self.write_json(spec_path, spec)

    def assert_validator_and_linter_reject_semantic_snapshot(self) -> None:
        validation = self.run_validator()
        self.assertNotEqual(validation.returncode, 0)
        self.assertIn("Verification contract semantic snapshot differs", validation.stdout)
        lint = self.run_spec_linter()
        self.assertNotEqual(lint.returncode, 0)
        self.assertIn("Generated TestSpec drift from controlled generator", lint.stdout + lint.stderr)

    def assert_validator_and_linter_reject_aggregation(self, expected_lint_text: str) -> None:
        validation = self.run_validator()
        self.assertNotEqual(validation.returncode, 0)
        self.assertIn("Verification contract semantic snapshot differs", validation.stdout)
        lint = self.run_spec_linter()
        self.assertNotEqual(lint.returncode, 0)
        self.assertIn(expected_lint_text, lint.stdout + lint.stderr)

    def test_validator_rejects_execute_mission_bound_drift(self) -> None:
        self.replace_once(
            self.workspace / "src" / "dg202604_interfaces" / "action" / "ExecuteMission.action",
            "MissionStepResult[<=128]",
            "MissionStepResult[<=127]",
        )
        result = self.run_validator()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("overall_contract_status=FAIL", result.stdout)
        self.assertIn("missing exact field dg202604_interfaces/MissionStepResult[<=128]", result.stdout)

    def test_validator_rejects_frozen_qos_drift(self) -> None:
        self.replace_once(
            self.workspace / "config" / "interfaces" / "qos_profiles.yaml",
            "    lifespan_ms: 20\n    application_valid_for_cap_ms: 100\n    max_origin_age_at_consumer_ms: 70",
            "    lifespan_ms: 21\n    application_valid_for_cap_ms: 100\n    max_origin_age_at_consumer_ms: 70",
        )
        result = self.run_validator()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("overall_contract_status=FAIL", result.stdout)
        self.assertIn("QoS vehicle_command_selected: lifespan_ms must be 20, got 21", result.stdout)

    def test_validator_rejects_raw_sensor_session_key_drift(self) -> None:
        self.replace_once(
            self.workspace / "config" / "interfaces" / "topic_manifest.yaml",
            "    registered_stream_id: camera_image_raw\n"
            "    sample_timing_correlation_key: [active_transport_session_id, registered_stream_id, payload_header_stamp, payload_header_frame_id]",
            "    registered_stream_id: camera_image_raw\n"
            "    sample_timing_correlation_key: [registered_stream_id, payload_header_stamp, payload_header_frame_id]",
        )
        result = self.run_validator()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("camera_image_raw: four-field payload correlation key is not frozen", result.stdout)

    def test_validator_rejects_hazard_stale_effect_drift(self) -> None:
        self.replace_once(
            self.workspace / "config" / "interfaces" / "qos_profiles.yaml",
            "      fresh_valid_observation_effect: APPLY_REGISTERED_TYPE_SEVERITY_GEOMETRY_POLICY\n"
            "      stale_or_missing_effect: REVOKE_READINESS_AND_SAFETY_PERMIT_AND_STOP\n"
            "      payload_degraded_cannot_satisfy_stream_freshness: true",
            "      fresh_valid_observation_effect: APPLY_REGISTERED_TYPE_SEVERITY_GEOMETRY_POLICY\n"
            "      stale_or_missing_effect: MODE_SPECIFIC_DEGRADE\n"
            "      payload_degraded_cannot_satisfy_stream_freshness: true",
        )
        result = self.run_validator()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("QoS hazard_safety_state: stale_or_missing_effect drifted", result.stdout)

    def test_linter_rejects_catalog_spec_drift(self) -> None:
        self.replace_once(
            self.workspace / "tests" / "specs" / "T-CMD-01.yaml",
            "The arbiter accepts only registered sources",
            "The arbiter MUTATED accepts only registered sources",
        )
        result = self.run_spec_linter()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("generated claim differs from the controlled P1 catalog", result.stdout + result.stderr)

    def test_linter_rejects_stale_stage_counts(self) -> None:
        self.replace_once(
            self.workspace / "tests" / "specs" / "registry.yaml",
            '"LINTED":  41',
            '"LINTED":  40',
        )
        result = self.run_spec_linter()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("Registry stage_counts is stale", result.stdout + result.stderr)

    def test_gates_reject_simultaneous_validation_domain_drift(self) -> None:
        self.mutate_registry_and_spec("T-CMD-01", "validation_domain", "SUBMISSION_ARTIFACT")
        self.assert_validator_and_linter_reject_semantic_snapshot()

    def test_gates_reject_simultaneous_hardware_gate_removal(self) -> None:
        self.mutate_registry_and_spec("T-IFACE-01", "hardware_gates", [])
        self.assert_validator_and_linter_reject_semantic_snapshot()

    def test_gates_reject_simultaneous_blocked_policy_weakening(self) -> None:
        registry_path = self.workspace / "tests" / "specs" / "registry.yaml"
        spec_path = self.workspace / "tests" / "specs" / "T-CMD-01.yaml"
        registry = self.load_json(registry_path)
        entry = next(item for item in registry["tests"] if item["test_id"] == "T-CMD-01")
        entry["aggregation_rule"]["blocked_policy"] = "COERCE_TO_PASS"
        spec = self.load_json(spec_path)
        spec["aggregation_rule"]["blocked_policy"] = "COERCE_TO_PASS"
        self.write_json(registry_path, registry)
        self.write_json(spec_path, spec)
        self.assert_validator_and_linter_reject_semantic_snapshot()

    def test_gates_reject_runnable_rule_weakening(self) -> None:
        spec_path = self.workspace / "tests" / "specs" / "T-CMD-01.yaml"
        spec = self.load_json(spec_path)
        spec["runnable_when"] = ["always runnable"]
        self.write_json(spec_path, spec)
        self.assert_validator_and_linter_reject_semantic_snapshot()

    def test_gates_reject_p3_evidence_downgrade(self) -> None:
        evidence = {"P1": "P1_SIM_VALIDATED", "P2": "P2_J6_VALIDATED", "P3": "P1_SIM_VALIDATED"}
        self.mutate_registry_and_spec("T-SAFE-01", "minimum_evidence_by_profile", evidence)
        self.assert_validator_and_linter_reject_semantic_snapshot()

    def test_gates_reject_requirement_mapping_swap_with_constant_coverage(self) -> None:
        registry_path = self.workspace / "tests" / "specs" / "registry.yaml"
        registry = self.load_json(registry_path)
        safe = next(item for item in registry["tests"] if item["test_id"] == "T-SAFE-01")
        ux = next(item for item in registry["tests"] if item["test_id"] == "T-UX-01")
        safe["requirement_ids"], ux["requirement_ids"] = ux["requirement_ids"], safe["requirement_ids"]
        self.write_json(registry_path, registry)
        for test_id, requirements in (("T-SAFE-01", safe["requirement_ids"]), ("T-UX-01", ux["requirement_ids"])):
            spec_path = self.workspace / "tests" / "specs" / f"{test_id}.yaml"
            spec = self.load_json(spec_path)
            spec["requirement_ids"] = requirements
            self.write_json(spec_path, spec)
        self.assert_validator_and_linter_reject_semantic_snapshot()

    def test_gates_reject_aggregation_hmi_weakening(self) -> None:
        path = self.workspace / "tests" / "specs" / "requirement_aggregation.yaml"
        aggregation = self.load_json(path)
        rule = next(item for item in aggregation["rules"] if item["rule_id"] == "AGG-HMI-TWO-ENTRYPOINTS")
        rule["operator"] = "ANY"
        rule["required_dimensions"]["entrypoints"] = [
            item for item in rule["required_dimensions"]["entrypoints"] if item["entrypoint_id"] == "VOICE"
        ]
        rule["required_dimensions"]["authoritative_state_source"] = "browser_local_state"
        self.write_json(path, aggregation)
        self.assert_validator_and_linter_reject_aggregation("Requirement aggregation HMI rule exact semantics drifted")

    def test_gates_reject_aggregation_parent_requirement_drift(self) -> None:
        path = self.workspace / "tests" / "specs" / "requirement_aggregation.yaml"
        aggregation = self.load_json(path)
        rule = next(item for item in aggregation["rules"] if item["rule_id"] == "AGG-DOC-MULTI-EVIDENCE")
        rule["parent_test_ids"] = ["T-REPORT-01", "T-DEMO-01"]
        self.write_json(path, aggregation)
        self.assert_validator_and_linter_reject_aggregation("does not cover R-DOC-001")

    def test_gates_reject_aggregation_can_activation_weakening(self) -> None:
        path = self.workspace / "tests" / "specs" / "requirement_aggregation.yaml"
        aggregation = self.load_json(path)
        rule = next(
            item for item in aggregation["rules"] if item["rule_id"] == "AGG-CAN-CAPABILITY-CONDITIONED"
        )
        rule["always_activate_when_can_is_vehicle_transport"].remove("T-CAN-07")
        self.write_json(path, aggregation)
        self.assert_validator_and_linter_reject_aggregation("Requirement aggregation CAN rule exact semantics drifted")

    def test_validator_rejects_session_authority_weakening(self) -> None:
        self.replace_once(
            self.workspace / "config" / "interfaces" / "topic_manifest.yaml",
            "    authority: session_manager\n"
            "    consumers: [sensor_wrappers, clock_monitor, system_manager, safety_monitor, evidence_recorder]",
            "    authority: sensor_sample_timing_sidecar\n"
            "    consumers: [sensor_wrappers, clock_monitor, system_manager, safety_monitor, evidence_recorder]",
        )
        result = self.run_validator()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("independent session authority drifted", result.stdout)

    def test_validator_rejects_cache_age_recheck_weakening(self) -> None:
        self.replace_once(
            self.workspace / "config" / "interfaces" / "qos_profiles.yaml",
            "      cache_window_must_cover_all_payload_sidecar_lifespans_and_hard_drop_ages: true\n"
            "      payload_and_sidecar_age_checked_on_arrival_pair_formation_and_consumption: true\n"
            "      cache_presence_never_extends_hard_drop_age: true",
            "      cache_window_must_cover_all_payload_sidecar_lifespans_and_hard_drop_ages: true\n"
            "      payload_and_sidecar_age_checked_on_arrival_pair_formation_and_consumption: false\n"
            "      cache_presence_never_extends_hard_drop_age: true",
        )
        result = self.run_validator()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("sensor_sample_timing_stream: payload_and_sidecar_age_checked_on_arrival_pair_formation_and_consumption drifted", result.stdout)

    def test_validator_rejects_pre_ready_bootstrap_delivery_weakening(self) -> None:
        self.replace_once(
            self.workspace / "config" / "interfaces" / "topic_manifest.yaml",
            "    pre_ready_session_proof_packets_quarantined: true",
            "    pre_ready_session_proof_packets_quarantined: false",
        )
        result = self.run_validator()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("p2_peer_session_bootstrap: atomic transport-agnostic binding drifted", result.stdout)

    def test_validator_rejects_handshake_confirmed_session_field_drift(self) -> None:
        self.replace_once(
            self.workspace / "src" / "dg202604_interfaces" / "srv" / "EstablishTransportSession.srv",
            "unique_identifier_msgs/UUID confirmed_channel_session_id",
            "unique_identifier_msgs/UUID client_proposed_channel_session_id",
        )
        result = self.run_validator()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("EstablishTransportSession.srv request: exact schema drifted", result.stdout)

    def test_validator_rejects_client_proposed_session_field(self) -> None:
        self.replace_once(
            self.workspace / "src" / "dg202604_interfaces" / "srv" / "EstablishTransportSession.srv",
            "unique_identifier_msgs/UUID confirmed_channel_session_id",
            "unique_identifier_msgs/UUID confirmed_channel_session_id\n"
            "unique_identifier_msgs/UUID client_proposed_channel_session_id",
        )
        result = self.run_validator()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("EstablishTransportSession.srv request: exact schema drifted", result.stdout)

    def test_validator_rejects_handshake_peer_identity_removal(self) -> None:
        self.replace_once(
            self.workspace / "src" / "dg202604_interfaces" / "srv" / "EstablishTransportSession.srv",
            "string<=64 requester_peer_id\n",
            "",
        )
        result = self.run_validator()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("EstablishTransportSession.srv request: exact schema drifted", result.stdout)

    def test_validator_rejects_transport_session_context_removal(self) -> None:
        self.replace_once(
            self.workspace / "src" / "dg202604_interfaces" / "msg" / "TransportSessionState.msg",
            "dg202604_interfaces/MessageContext context\n",
            "",
        )
        result = self.run_validator()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("TransportSessionState.msg: exact state schema drifted", result.stdout)

    def test_validator_rejects_transport_session_ready_constant_drift(self) -> None:
        self.replace_once(
            self.workspace / "src" / "dg202604_interfaces" / "msg" / "TransportSessionState.msg",
            "uint8 READY=2",
            "uint8 READY=9",
        )
        result = self.run_validator()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("TransportSessionState.msg: state constants drifted", result.stdout)

    def test_validator_rejects_timing_endpoint_ambiguity_acceptance(self) -> None:
        self.replace_once(
            self.workspace / "config" / "interfaces" / "topic_manifest.yaml",
            "    unmatched_duplicate_invalid_or_ambiguous_effect: REJECT_TIMING_AND_SAFETY_CRITICAL_SAMPLE",
            "    unmatched_duplicate_invalid_or_ambiguous_effect: ACCEPT_FIRST_MATCH",
        )
        result = self.run_validator()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("sensor_sample_timing: unmatched_duplicate_invalid_or_ambiguous_effect drifted", result.stdout)

    def test_validator_rejects_timing_endpoint_source_overwrite(self) -> None:
        self.replace_once(
            self.workspace / "config" / "interfaces" / "topic_manifest.yaml",
            "    receive_stamp_must_not_replace_source_stamp: true",
            "    receive_stamp_must_not_replace_source_stamp: false",
        )
        result = self.run_validator()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("sensor_sample_timing: receive_stamp_must_not_replace_source_stamp drifted", result.stdout)

    def test_validator_rejects_handshake_server_minter_weakening(self) -> None:
        self.replace_once(
            self.workspace / "config" / "interfaces" / "topic_manifest.yaml",
            "    server_mints_channel_session_id: true",
            "    server_mints_channel_session_id: false",
        )
        result = self.run_validator()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("establish_transport_session: authority/readiness semantics drifted", result.stdout)

    def test_validator_rejects_native_dds_forced_vendor_adapter(self) -> None:
        self.replace_once(
            self.workspace / "config" / "interfaces" / "lifecycle_profiles.yaml",
            "  transport_adapter:\n"
            "    management: lifecycle_native_or_managed_wrapper\n"
            "    deployment_group: transport_boundary\n"
            "    required_profiles: []",
            "  transport_adapter:\n"
            "    management: lifecycle_native_or_managed_wrapper\n"
            "    deployment_group: transport_boundary\n"
            "    required_profiles: [P2]",
        )
        result = self.run_validator()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("native DDS must not require a vendor adapter", result.stdout)

    def test_validator_rejects_run_id_authority_drift(self) -> None:
        self.replace_once(
            self.workspace / "config" / "interfaces" / "lifecycle_profiles.yaml",
            "  run_id:\n    sole_minter: session_manager",
            "  run_id:\n    sole_minter: system_manager",
        )
        result = self.run_validator()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("Lifecycle identity authority drifted", result.stdout)

    def test_validator_rejects_producer_boot_id_centralization(self) -> None:
        self.replace_once(
            self.workspace / "config" / "interfaces" / "lifecycle_profiles.yaml",
            "  producer_boot_id:\n    sole_minter: each_process_for_itself",
            "  producer_boot_id:\n    sole_minter: session_manager",
        )
        result = self.run_validator()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("Lifecycle identity authority drifted", result.stdout)


if __name__ == "__main__":
    unittest.main(verbosity=2)
