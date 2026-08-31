#!/usr/bin/env python3
"""Validate DG-202604 interface, graph, and TestSpec contracts."""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Iterable

try:
    import yaml
except ImportError as exc:  # pragma: no cover - environment diagnostic
    raise SystemExit("PyYAML is required to validate the machine-readable contracts") from exc


PROFILES = {"P1", "P2", "P3"}
TEST_PROFILES = {"P1", "P2", "P3", "SUB"}
IMPLEMENTED = "IMPLEMENTED_P0"
IMPLEMENTED_P1 = "IMPLEMENTED_P1"
DEFERRED = "DEFERRED_BATCH_2"
TEST_ID_PATTERN = re.compile(r"\bT-[A-Z][A-Z0-9]*(?:-[A-Z][A-Z0-9]*)*-\d{2}\b")
CASE_ID_PATTERN = re.compile(r"^(?:P[123]|SUB)-[A-Z0-9]+(?:-[A-Z0-9]+)*-\d{2}$")
REQUIREMENT_ID_PATTERN = re.compile(r"\b(?:D|P|R)-[A-Z][A-Z0-9]*(?:-[A-Z][A-Z0-9]*)*-\d{3}\b")
CUSTOM_TYPE_PATTERN = re.compile(r"\bdg202604_interfaces/(\w+)/(\w+)\b")
QUOTED_INTERFACE_PATTERN = re.compile(r'"((?:msg|srv|action)/[^"\s]+)"')
PLACEHOLDER_PATTERN = re.compile(r"\b(?:TODO|TBD|PLACEHOLDER|FILL[_ -]?ME)\b", re.IGNORECASE)
CANONICAL_TESTSPEC_DIGEST = "72052b680a608c2f066079355a9c0a83d4b4d75c41d71cdc3e678a807b58442c"


class ContractValidator:
    def __init__(self, root: Path) -> None:
        self.root = root
        self.errors: list[str] = []
        self.summary: dict[str, Any] = {}

    def error(self, message: str) -> None:
        self.errors.append(message)

    def load_yaml(self, relative_path: str) -> Any:
        path = self.root / relative_path
        try:
            with path.open("r", encoding="utf-8-sig") as stream:
                return yaml.safe_load(stream)
        except Exception as exc:  # noqa: BLE001 - report all parse failures together
            self.error(f"{relative_path}: cannot parse YAML: {exc}")
            return {}

    def validate(self) -> int:
        interface_files = self.validate_interfaces()
        self.validate_manifests(interface_files)
        self.validate_tests()

        self.summary["overall_contract_status"] = "PASS" if not self.errors else "FAIL"

        for key in sorted(self.summary):
            print(f"{key}={self.summary[key]}")
        print(f"errors={len(self.errors)}")
        for item in self.errors:
            print(f"ERROR: {item}")
        return 1 if self.errors else 0

    def validate_interfaces(self) -> set[str]:
        package = self.root / "src/dg202604_interfaces"
        # FollowTrajectory 是 P1 新增的内部 Action；数量必须和 CMake/接口
        # 清单同时冻结，防止只改一处导致后续门禁失真。
        kinds = {"msg": 67, "srv": 5, "action": 5}
        relative_files: set[str] = set()
        type_names: set[str] = set()

        for kind, expected in kinds.items():
            files = sorted((package / kind).glob(f"*.{kind}"))
            self.summary[f"idl_{kind}"] = len(files)
            if len(files) != expected:
                self.error(f"IDL {kind}: expected {expected}, found {len(files)}")
            for path in files:
                relative_files.add(f"{kind}/{path.name}")
                type_names.add(f"dg202604_interfaces/{kind}/{path.stem}")
                text = path.read_text(encoding="utf-8")
                for line_number, raw_line in enumerate(text.splitlines(), 1):
                    line = raw_line.split("#", 1)[0].strip()
                    if not line or "=" in line:
                        continue
                    if re.search(r"\b(?:string|wstring)(?!<=)", line):
                        self.error(f"{path.relative_to(self.root)}:{line_number}: unbounded string")
                    if "[]" in line:
                        self.error(f"{path.relative_to(self.root)}:{line_number}: unbounded sequence")

        cmake_path = package / "CMakeLists.txt"
        cmake_text = cmake_path.read_text(encoding="utf-8")
        cmake_files = set(QUOTED_INTERFACE_PATTERN.findall(cmake_text))
        if cmake_files != relative_files:
            missing = sorted(relative_files - cmake_files)
            extra = sorted(cmake_files - relative_files)
            self.error(f"CMake IDL inventory mismatch; missing={missing}, extra={extra}")

        for path in package.glob("*/*"):
            if path.suffix not in {".msg", ".srv", ".action"}:
                continue
            for kind, name in CUSTOM_TYPE_PATTERN.findall(path.read_text(encoding="utf-8")):
                reference = f"dg202604_interfaces/{kind}/{name}"
                if reference not in type_names:
                    self.error(f"{path.relative_to(self.root)}: unresolved custom type {reference}")

        readiness_path = package / "msg/SystemReadiness.msg"
        readiness_text = readiness_path.read_text(encoding="utf-8")
        for declaration in (
            "dg202604_interfaces/CapabilityMetadata vehicle_backend_capability_metadata",
            "dg202604_interfaces/CapabilityMetadata work_backend_capability_metadata",
            "dg202604_interfaces/CapabilityMetadata perception_backend_capability_metadata",
        ):
            if declaration not in self.idl_declarations(readiness_text):
                self.error(f"{readiness_path.relative_to(self.root)}: missing exact field {declaration}")

        timing_path = package / "msg/SensorSampleTiming.msg"
        timing_text = timing_path.read_text(encoding="utf-8")
        timing_declarations = self.idl_declarations(timing_text)
        for declaration in (
            "dg202604_interfaces/MessageContext context",
            "uint8 correlation_mode",
            "string<=64 stream_id",
            "bool has_device_sample_id",
            "unique_identifier_msgs/UUID device_sample_id",
            "uint64 sample_sequence",
            "builtin_interfaces/Time source_stamp",
            "string<=64 source_frame_id",
            "dg202604_interfaces/TimeQuality time_quality",
            "dg202604_interfaces/ResultStatus status",
        ):
            if declaration not in timing_declarations:
                self.error(f"{timing_path.relative_to(self.root)}: missing exact field {declaration}")
        if self.idl_constants(timing_text).get("CORRELATION_REGISTERED_STREAM_HEADER") != 1:
            self.error(f"{timing_path.relative_to(self.root)}: correlation constant must equal 1")

        session_state_path = package / "msg/TransportSessionState.msg"
        session_state_text = session_state_path.read_text(encoding="utf-8")
        expected_session_constants = {"CLOSED": 0, "DEGRADED": 1, "READY": 2, "NEGOTIATING": 3}
        expected_session_declarations = {
            "dg202604_interfaces/MessageContext context",
            "dg202604_interfaces/FreshnessMetadata freshness",
            "string<=64 local_peer_id",
            "string<=64 remote_peer_id",
            "uint8 state",
            "dg202604_interfaces/TransportBinding[<=64] bindings",
            "builtin_interfaces/Duration heartbeat_age",
            "uint64 sequence_gap_count",
            "uint64 duplicate_count",
            "uint64 out_of_order_count",
            "uint64 dropped_count",
            "bool rtt_valid",
            "builtin_interfaces/Duration rtt",
            "bool data_age_valid",
            "builtin_interfaces/Duration data_age",
            "dg202604_interfaces/TimeQuality time_quality",
            "dg202604_interfaces/ResultStatus status",
        }
        if self.idl_constants(session_state_text) != expected_session_constants:
            self.error(f"{session_state_path.relative_to(self.root)}: state constants drifted")
        if self.idl_declarations(session_state_text) != expected_session_declarations:
            self.error(f"{session_state_path.relative_to(self.root)}: exact state schema drifted")

        clock_status_path = package / "msg/ClockStatus.msg"
        clock_status_text = clock_status_path.read_text(encoding="utf-8")
        expected_clock_constants = {
            "WAITING_FOR_ADVANCE": 0,
            "HEALTHY": 1,
            "STALL_LATCHED": 2,
            "BACKJUMP_LATCHED": 3,
            "MODE_INVALID": 4,
        }
        expected_clock_declarations = {
            "dg202604_interfaces/MessageContext context",
            "dg202604_interfaces/FreshnessMetadata freshness",
            "uint8 state",
            "bool use_sim_time",
            "string<=64 clock_authority_topic",
            "uint32 logical_authority_count",
            "bool advanced_once",
            "bool steady_watchdog_healthy",
            "bool run_rotation_required",
            "bool channel_session_rotation_required",
            "bool cache_clear_required",
            "dg202604_interfaces/ResultStatus status",
        }
        if self.idl_constants(clock_status_text) != expected_clock_constants:
            self.error(f"{clock_status_path.relative_to(self.root)}: state constants drifted")
        if self.idl_declarations(clock_status_text) != expected_clock_declarations:
            self.error(f"{clock_status_path.relative_to(self.root)}: exact state schema drifted")

        handshake_path = package / "srv/EstablishTransportSession.srv"
        handshake_sections = handshake_path.read_text(encoding="utf-8").split("---")
        if len(handshake_sections) != 2:
            self.error(f"{handshake_path.relative_to(self.root)}: service must have request/response sections")
        else:
            request_declarations = self.idl_declarations(handshake_sections[0])
            response_declarations = self.idl_declarations(handshake_sections[1])
            expected_request_declarations = {
                "dg202604_interfaces/SchemaVersion schema_version",
                "uint8 phase",
                "unique_identifier_msgs/UUID request_id",
                "unique_identifier_msgs/UUID requester_boot_id",
                "unique_identifier_msgs/UUID expected_authority_run_id",
                "unique_identifier_msgs/UUID expected_authority_boot_id",
                "unique_identifier_msgs/UUID client_nonce",
                "unique_identifier_msgs/UUID confirmed_channel_session_id",
                "uint8 requested_profile",
                "string<=64 requester_peer_id",
                "string<=64 authority_peer_id",
                "string<=128 profile_config_hash",
                "string<=128 canonical_binding_set_hash",
                "builtin_interfaces/Time generated_stamp",
                "builtin_interfaces/Duration max_transport_age",
                "dg202604_interfaces/TransportBinding[<=64] requested_bindings",
            }
            expected_response_declarations = {
                "bool accepted",
                "uint8 phase",
                "unique_identifier_msgs/UUID request_id",
                "unique_identifier_msgs/UUID client_nonce",
                "unique_identifier_msgs/UUID authority_run_id",
                "unique_identifier_msgs/UUID authority_boot_id",
                "string<=128 accepted_binding_set_hash",
                "dg202604_interfaces/TransportSessionState session_state",
                "dg202604_interfaces/ResultStatus status",
            }
            if request_declarations != expected_request_declarations:
                self.error(f"{handshake_path.relative_to(self.root)} request: exact schema drifted")
            if response_declarations != expected_response_declarations:
                self.error(f"{handshake_path.relative_to(self.root)} response: exact schema drifted")
            request_constants = self.idl_constants(handshake_sections[0])
            response_constants = self.idl_constants(handshake_sections[1])
            if request_constants != {
                "REQUEST": 1,
                "CONFIRM": 2,
                "PROFILE_P1": 1,
                "PROFILE_P2": 2,
                "PROFILE_P3": 3,
            }:
                self.error(f"{handshake_path.relative_to(self.root)} request: phase/profile constants drifted")
            if response_constants != {"RESPONSE_REQUEST": 1, "RESPONSE_CONFIRM": 2}:
                self.error(f"{handshake_path.relative_to(self.root)} response: phase constants drifted")

        execute_path = package / "action/ExecuteMission.action"
        execute_sections = execute_path.read_text(encoding="utf-8").split("---")
        if len(execute_sections) != 3:
            self.error(f"{execute_path.relative_to(self.root)}: action must have goal/result/feedback sections")
        else:
            result_declarations = self.idl_declarations(execute_sections[1])
            for declaration in (
                "dg202604_interfaces/MissionStepResult[<=128] step_results",
                "dg202604_interfaces/IncompleteMissionArea[<=64] incomplete_areas",
                "dg202604_interfaces/IncompleteMissionTarget[<=256] incomplete_targets",
            ):
                if declaration not in result_declarations:
                    self.error(f"{execute_path.relative_to(self.root)} result: missing exact field {declaration}")

        # 三个领域 Action 先冻结 wire contract；执行器和 adapter 仍可保持 deferred。
        # 这里检查完整的三段 schema，防止实现阶段悄悄删掉身份、地图版本或安全终态。
        domain_action_specs = {
            "action/NavigateToPose.action": {
                "goal": {
                    "dg202604_interfaces/RequestContext request",
                    "unique_identifier_msgs/UUID mission_id",
                    "unique_identifier_msgs/UUID step_id",
                    "unique_identifier_msgs/UUID task_id",
                    "dg202604_interfaces/MissionPlanRef mission_plan",
                    "dg202604_interfaces/MapRef map",
                    "dg202604_interfaces/NavigateStep step",
                },
                "result": {
                    "uint8 outcome",
                    "dg202604_interfaces/ResultStatus status",
                    "bool has_final_pose",
                    "geometry_msgs/PoseStamped final_pose",
                    "bool has_error_metrics",
                    "float32 position_error_m",
                    "float32 yaw_error_rad",
                    "float32 path_length_m",
                    "uint32 replan_count",
                    "uint32 attempt_count",
                    "dg202604_interfaces/EvidenceRef[<=8] evidence_refs",
                },
                "feedback": {
                    "uint8 phase",
                    "float32 progress",
                    "float32 distance_remaining_m",
                    "uint32 replan_count",
                    "bool degraded",
                    "dg202604_interfaces/ResultCode latest_event",
                },
                "result_constants": {
                    "COMPLETED": 1,
                    "PARTIALLY_COMPLETED": 2,
                    "UNREACHABLE": 3,
                    "CANCELED": 4,
                    "STOPPED": 5,
                    "SAFETY_STOPPED": 6,
                    "FAILED": 7,
                },
                "feedback_constants": {
                    "PHASE_APPROACHING": 1,
                    "PHASE_TRACKING": 2,
                    "PHASE_FINAL_ALIGN": 3,
                    "PHASE_BLOCKED": 4,
                    "PHASE_STOPPING": 5,
                },
            },
            "action/ExecuteCoverage.action": {
                "goal": {
                    "dg202604_interfaces/RequestContext request",
                    "unique_identifier_msgs/UUID mission_id",
                    "unique_identifier_msgs/UUID step_id",
                    "unique_identifier_msgs/UUID task_id",
                    "dg202604_interfaces/MissionPlanRef mission_plan",
                    "dg202604_interfaces/MapRef map",
                    "dg202604_interfaces/CoverageCleanStep step",
                },
                "result": {
                    "uint8 outcome",
                    "dg202604_interfaces/ResultStatus status",
                    "float32 target_area_m2",
                    "float32 completed_area_m2",
                    "float32 reachable_area_m2",
                    "float32 omitted_area_m2",
                    "float32 duplicated_area_m2",
                    "dg202604_interfaces/IncompleteMissionArea[<=64] incomplete_areas",
                    "uint32 attempt_count",
                    "dg202604_interfaces/EvidenceRef[<=8] evidence_refs",
                },
                "feedback": {
                    "uint8 phase",
                    "float32 progress",
                    "float32 target_area_m2",
                    "float32 completed_area_m2",
                    "float32 reachable_area_m2",
                    "float32 omitted_area_m2",
                    "float32 duplicated_area_m2",
                    "string<=64 current_partition_id",
                    "uint32 replan_count",
                    "bool degraded",
                    "dg202604_interfaces/ResultCode latest_event",
                },
                "result_constants": {
                    "COMPLETED": 1,
                    "PARTIALLY_COMPLETED": 2,
                    "UNREACHABLE": 3,
                    "CANCELED": 4,
                    "STOPPED": 5,
                    "SAFETY_STOPPED": 6,
                    "FAILED": 7,
                },
                "feedback_constants": {
                    "PHASE_PLANNING": 1,
                    "PHASE_APPROACHING": 2,
                    "PHASE_COVERING": 3,
                    "PHASE_VERIFYING": 4,
                    "PHASE_STOPPING": 5,
                },
            },
            "action/CleanTarget.action": {
                "goal": {
                    "dg202604_interfaces/RequestContext request",
                    "unique_identifier_msgs/UUID mission_id",
                    "unique_identifier_msgs/UUID step_id",
                    "unique_identifier_msgs/UUID task_id",
                    "dg202604_interfaces/MissionPlanRef mission_plan",
                    "dg202604_interfaces/MapRef map",
                    "dg202604_interfaces/CleanTargetStep step",
                },
                "result": {
                    "uint8 outcome",
                    "dg202604_interfaces/ResultStatus status",
                    "bool has_verification_id",
                    "unique_identifier_msgs/UUID verification_id",
                    "uint8 verification_outcome",
                    "uint32 attempt_count",
                    "dg202604_interfaces/EvidenceRef[<=8] evidence_refs",
                },
                "feedback": {
                    "uint8 phase",
                    "float32 progress",
                    "uint32 retry_count",
                    "bool has_verification_id",
                    "unique_identifier_msgs/UUID verification_id",
                    "uint8 verification_outcome",
                    "dg202604_interfaces/ResultCode latest_event",
                },
                "result_constants": {
                    "CLEANED": 1,
                    "PARTIALLY_COMPLETED": 2,
                    "INCONCLUSIVE": 3,
                    "RETRY_EXHAUSTED": 4,
                    "CANCELED": 5,
                    "STOPPED": 6,
                    "SAFETY_STOPPED": 7,
                    "UNREACHABLE": 8,
                    "FAILED": 9,
                    "VERIFICATION_INCONCLUSIVE": 0,
                    "VERIFICATION_VERIFIED": 1,
                    "VERIFICATION_FAILED": 2,
                },
                "feedback_constants": {
                    "PHASE_APPROACHING": 1,
                    "PHASE_CLEANING": 2,
                    "PHASE_VERIFYING": 3,
                    "PHASE_STOPPING": 4,
                },
            },
        }
        # FollowTrajectory 与 NavigateToPose 共用完全相同的身份、地图、结果
        # 和反馈 schema；它是内部边界，不另造一份容易漂移的重复定义。
        domain_action_specs["action/FollowTrajectory.action"] = {
            **domain_action_specs["action/NavigateToPose.action"]
        }
        for relative_path, spec in domain_action_specs.items():
            action_path = package / relative_path
            if not action_path.exists():
                self.error(f"IDL action missing: {relative_path}")
                continue
            sections = action_path.read_text(encoding="utf-8").split("---")
            if len(sections) != 3:
                self.error(f"{relative_path}: action must have goal/result/feedback sections")
                continue
            section_names = ("goal", "result", "feedback")
            for section, section_name in zip(sections, section_names):
                actual = self.idl_declarations(section)
                expected = spec[section_name]
                if actual != expected:
                    self.error(
                        f"{relative_path} {section_name}: exact schema drifted; "
                        f"missing={sorted(expected - actual)}, extra={sorted(actual - expected)}"
                    )
            for section_name in ("result_constants", "feedback_constants"):
                section_index = 1 if section_name == "result_constants" else 2
                actual = self.idl_constants(sections[section_index])
                expected = spec[section_name]
                if actual != expected:
                    self.error(
                        f"{relative_path} {section_name}: constants drifted; "
                        f"expected={expected}, actual={actual}"
                    )

        for relative_path in (
            "msg/MissionStepResult.msg",
            "msg/IncompleteMissionArea.msg",
            "msg/IncompleteMissionTarget.msg",
        ):
            if relative_path not in relative_files:
                self.error(f"IDL inventory: required mission result type missing: {relative_path}")
            if relative_path not in cmake_files:
                self.error(f"CMake IDL inventory: required mission result type not registered: {relative_path}")

        try:
            ET.parse(package / "package.xml")
        except ET.ParseError as exc:
            self.error(f"package.xml: {exc}")

        self.summary["idl_total"] = len(relative_files)
        return type_names

    @staticmethod
    def idl_declarations(text: str) -> set[str]:
        declarations: set[str] = set()
        for raw_line in text.splitlines():
            line = raw_line.split("#", 1)[0].strip()
            if not line:
                continue
            # Constants assign after the identifier (for example `uint8 OK=1`).
            # A bounded field contains `=` inside its type (`Type[<=128] field`)
            # and must remain visible to exact semantic checks.
            if re.match(r"^\S+\s+\w+\s*=", line):
                continue
            declarations.add(" ".join(line.split()))
        return declarations

    def validate_manifests(self, interface_types: set[str]) -> None:
        topic = self.load_yaml("config/interfaces/topic_manifest.yaml")
        qos = self.load_yaml("config/interfaces/qos_profiles.yaml")
        tf = self.load_yaml("config/interfaces/tf_authority.yaml")
        lifecycle = self.load_yaml("config/interfaces/lifecycle_profiles.yaml")
        candidate_sources = self.load_yaml("config/interfaces/candidate_sources.yaml")
        result_codes = self.load_yaml("config/interfaces/result_codes.yaml")
        manifests = (topic, qos, tf, lifecycle, candidate_sources, result_codes)
        for manifest in manifests:
            source = manifest.get("source_baseline", {}) if isinstance(manifest, dict) else {}
            if source.get("version") != "v1.1-baseline":
                self.error(f"{manifest.get('manifest_id', 'unknown manifest')}: stale baseline version")
        parameter_source = qos.get("parameter_source", {})
        if parameter_source.get("document") != "DG-202604-BL-04" or parameter_source.get("version") != "v1.1-baseline":
            self.error("dg202604_qos_profiles: parameter_source must be DG-202604-BL-04 v1.1-baseline")

        transports = set(topic.get("transport_bindings", {}))
        qos_profiles = qos.get("profiles", {})
        endpoints = topic.get("endpoints", [])
        rpc_endpoints = topic.get("rpc_endpoints", [])
        self.summary["topic_endpoints"] = len(endpoints)
        self.summary["rpc_endpoints"] = len(rpc_endpoints)
        self.summary["transports"] = len(transports)
        self.summary["qos_profiles"] = len(qos_profiles)

        self.validate_endpoint_group(endpoints, "topic", interface_types, qos_profiles, transports)
        self.validate_endpoint_group(rpc_endpoints, "rpc", interface_types, qos_profiles, transports)
        self.validate_contract_registries(topic, candidate_sources, result_codes, endpoints)
        self.validate_qos_values(qos_profiles)
        self.validate_sensor_and_safety_contracts(topic, qos_profiles, tf, lifecycle)

        command_qos = qos.get("hard_invariants", {})
        constrained_names: list[str] = []
        for key in ("motion_permission_qos_profiles", "transport_lease_qos_profiles", "command_qos_profiles"):
            constrained_names.extend(command_qos.get(key, []))
        for name in constrained_names:
            profile = qos_profiles.get(name)
            if profile is None:
                self.error(f"QoS hard invariant references unknown profile {name}")
                continue
            if profile.get("durability") != "volatile" or profile.get("history") != "keep_last":
                self.error(f"QoS {name}: command/lease must be volatile keep_last")
            if profile.get("depth") != 1:
                self.error(f"QoS {name}: command/lease depth must be 1")
            if not self.is_finite_number(profile.get("deadline_ms")):
                self.error(f"QoS {name}: deadline must be finite")
            if not self.is_finite_number(profile.get("lifespan_ms")):
                self.error(f"QoS {name}: lifespan must be finite")
        self.summary["safety_qos_profiles"] = len(constrained_names)

        children: list[str] = []
        for edge in tf.get("dynamic_edges", []):
            children.append(edge.get("child"))
            if set(edge.get("publishers", {})) != PROFILES:
                self.error(f"TF {edge.get('id')}: publishers must cover P1/P2/P3")
        for edge in tf.get("static_edges", {}).get("edges", []):
            children.append(edge.get("child"))
        duplicates = sorted({child for child in children if children.count(child) > 1})
        if duplicates:
            self.error(f"TF child frames have multiple registered parents: {duplicates}")
        self.summary["tf_registered_children"] = len(children)

        components = lifecycle.get("components", {})
        self.summary["lifecycle_components"] = len(components)
        positions: dict[str, tuple[int, int]] = {}
        for phase in lifecycle.get("activation_phases", []):
            order = phase.get("order")
            for index, component in enumerate(phase.get("components", [])):
                if component not in components:
                    self.error(f"Lifecycle phase {phase.get('id')}: unknown component {component}")
                if component in positions:
                    self.error(f"Lifecycle component {component}: appears in multiple activation phases")
                positions[component] = (order, index)
        for name, component in components.items():
            for dependency in component.get("depends_on", []):
                if dependency not in components:
                    self.error(f"Lifecycle {name}: unknown dependency {dependency}")
                    continue
                if name in positions and dependency in positions and positions[dependency] >= positions[name]:
                    self.error(f"Lifecycle {name}: dependency {dependency} does not activate first")

    def validate_contract_registries(
        self,
        topic: dict[str, Any],
        candidate_sources: dict[str, Any],
        result_codes: dict[str, Any],
        endpoints: list[dict[str, Any]],
    ) -> None:
        expected_registry_paths = {
            "candidate_sources": "candidate_sources.yaml",
            "result_codes": "result_codes.yaml",
        }
        if topic.get("contract_registries") != expected_registry_paths:
            self.error(
                "topic_manifest contract_registries must bind the unique formal files "
                f"{expected_registry_paths}"
            )

        candidate_required = {
            "schema_version",
            "manifest_id",
            "source_baseline",
            "message_binding",
            "priority_classes",
            "identity_policy",
            "sources",
            "hard_invariants",
        }
        missing = candidate_required - set(candidate_sources)
        if missing:
            self.error(f"candidate_sources.yaml: missing top-level keys {sorted(missing)}")
        if candidate_sources.get("manifest_id") != "dg202604_candidate_source_registry":
            self.error("candidate_sources.yaml: unexpected manifest_id")
        if candidate_sources.get("source_baseline", {}).get("document") != "DG-202604-BL-03":
            self.error("candidate_sources.yaml: source baseline must be DG-202604-BL-03")

        expected_candidate_binding = {
            "topic": "vehicle/command_candidate",
            "type": "dg202604_interfaces/msg/VehicleCommandCandidate",
            "source_field": "metadata.context.source",
            "producer_boot_id_field": "metadata.context.producer_boot_id",
            "channel_session_id_field": "metadata.context.channel_session_id",
            "priority_field": "metadata.priority_class",
            "test_id_field": "metadata.context.test_id",
        }
        if candidate_sources.get("message_binding") != expected_candidate_binding:
            self.error("candidate_sources.yaml: message_binding does not match VehicleCommandCandidate fields")

        command_metadata = (
            self.root / "src/dg202604_interfaces/msg/CommandMetadata.msg"
        ).read_text(encoding="utf-8")
        command_constants = self.idl_constants(command_metadata)
        expected_priorities = {
            "BACKGROUND": (0, "PRIORITY_BACKGROUND"),
            "AUTONOMOUS": (10, "PRIORITY_AUTONOMOUS"),
            "TELEOP": (20, "PRIORITY_TELEOP"),
            "TEST": (30, "PRIORITY_TEST"),
        }
        priorities = candidate_sources.get("priority_classes", {})
        if set(priorities) != set(expected_priorities):
            self.error("candidate_sources.yaml: priority classes must be BACKGROUND/AUTONOMOUS/TELEOP/TEST")
        for name, (value, constant) in expected_priorities.items():
            binding = priorities.get(name, {})
            if binding.get("value") != value or binding.get("message_constant") != constant:
                self.error(f"candidate_sources.yaml: invalid priority binding for {name}")
            if command_constants.get(constant) != value:
                self.error(f"CommandMetadata.msg: {constant} must equal {value}")

        endpoint_by_id = {item.get("id"): item for item in endpoints}
        registered = set(endpoint_by_id.get("vehicle_command_candidate", {}).get("registered_authorities", []))
        sources = candidate_sources.get("sources", {})
        if set(sources) != registered:
            self.error(
                "candidate_sources.yaml: source keys must exactly match vehicle_command_candidate "
                f"registered_authorities; sources={sorted(sources)}, authorities={sorted(registered)}"
            )
        used_priorities: set[str] = set()
        for source_name, source in sources.items():
            if source.get("registered_authority_id") != source_name:
                self.error(f"candidate source {source_name}: registered_authority_id mismatch")
            if source.get("context_source") != source_name:
                self.error(f"candidate source {source_name}: context_source mismatch")
            profiles = source.get("profiles", {})
            if set(profiles) != PROFILES:
                self.error(f"candidate source {source_name}: profiles must cover P1/P2/P3")
            for profile_name, profile in profiles.items():
                if not isinstance(profile, dict) or not isinstance(profile.get("enabled"), bool):
                    self.error(f"candidate source {source_name}/{profile_name}: enabled must be boolean")
                if not profile.get("host") or not profile.get("node_fqn"):
                    self.error(f"candidate source {source_name}/{profile_name}: host and node_fqn are required")
            allowed = source.get("allowed_priority_classes", [])
            if not isinstance(allowed, list) or not allowed:
                self.error(f"candidate source {source_name}: allowed_priority_classes must be non-empty")
            for priority in allowed:
                used_priorities.add(priority)
                if priority not in priorities:
                    self.error(f"candidate source {source_name}: unknown priority {priority}")
        if not used_priorities.issubset(priorities):
            self.error("candidate_sources.yaml: not every used priority resolves")

        result_required = {
            "schema_version",
            "manifest_id",
            "source_baseline",
            "message_binding",
            "domains",
            "hard_invariants",
        }
        missing = result_required - set(result_codes)
        if missing:
            self.error(f"result_codes.yaml: missing top-level keys {sorted(missing)}")
        if result_codes.get("manifest_id") != "dg202604_result_code_catalog":
            self.error("result_codes.yaml: unexpected manifest_id")
        if result_codes.get("source_baseline", {}).get("document") != "DG-202604-BL-03":
            self.error("result_codes.yaml: source baseline must be DG-202604-BL-03")
        binding = result_codes.get("message_binding", {})
        expected_result_binding = {
            "type": "dg202604_interfaces/msg/ResultCode",
            "result_status_type": "dg202604_interfaces/msg/ResultStatus",
            "domain_field": "domain",
            "code_field": "code",
            "severity_field": "severity",
            "retryable_field": "retryable",
            "recovery_policy_field": "recovery_policy",
            "human_detail_type": "string<=256",
            "human_detail_field": "detail",
            "human_detail_may_drive_program_branch": False,
        }
        if binding != expected_result_binding:
            self.error("result_codes.yaml: message_binding does not match ResultCode/ResultStatus fields")

        result_constants = self.idl_constants(
            (self.root / "src/dg202604_interfaces/msg/ResultCode.msg").read_text(encoding="utf-8")
        )
        enums = result_codes.get("enum_binding", {})
        for enum_group in ("severity", "recovery_policy"):
            values_seen: set[int] = set()
            for name, enum in enums.get(enum_group, {}).items():
                value = enum.get("value")
                constant = enum.get("message_constant")
                if value in values_seen:
                    self.error(f"result_codes.yaml: duplicate {enum_group} value {value}")
                values_seen.add(value)
                if result_constants.get(constant) != value:
                    self.error(f"result_codes.yaml: {enum_group} {name} does not match {constant}")

        known_severity = set(enums.get("severity", {}))
        known_recovery = set(enums.get("recovery_policy", {}))
        domain_code_pairs: set[tuple[str, int]] = set()
        domains = result_codes.get("domains", {})
        for domain, domain_spec in domains.items():
            names: set[str] = set()
            codes = domain_spec.get("codes", {}) if isinstance(domain_spec, dict) else {}
            for raw_code, code_spec in codes.items():
                try:
                    code = int(raw_code)
                except (TypeError, ValueError):
                    self.error(f"result_codes.yaml: {domain} has non-integer code {raw_code!r}")
                    continue
                pair = (domain, code)
                if pair in domain_code_pairs:
                    self.error(f"result_codes.yaml: duplicate domain/code pair {pair}")
                domain_code_pairs.add(pair)
                name = code_spec.get("name")
                if not name or name in names:
                    self.error(f"result_codes.yaml: {domain} code names must be present and unique")
                names.add(name)
                if code_spec.get("severity") not in known_severity:
                    self.error(f"result_codes.yaml: {domain}/{code} has unknown severity")
                if code_spec.get("recovery_policy") not in known_recovery:
                    self.error(f"result_codes.yaml: {domain}/{code} has unknown recovery policy")
                if not isinstance(code_spec.get("retryable"), bool):
                    self.error(f"result_codes.yaml: {domain}/{code} retryable must be boolean")
        self.summary["candidate_sources"] = len(sources)
        self.summary["result_code_domains"] = len(domains)
        self.summary["result_codes"] = len(domain_code_pairs)

        for reason, pair in candidate_sources.get("rejection_result_codes", {}).items():
            resolved_pair = (pair.get("domain"), pair.get("code"))
            if resolved_pair not in domain_code_pairs:
                self.error(f"candidate_sources.yaml: rejection code {reason} does not resolve: {resolved_pair}")

    def validate_qos_values(self, qos_profiles: dict[str, Any]) -> None:
        expected: dict[str, dict[str, int]] = {
            "vehicle_command_candidate": {
                "deadline_ms": 40,
                "lifespan_ms": 50,
                "application_valid_for_cap_ms": 100,
                "max_origin_age_at_consumer_ms": 50,
            },
            "vehicle_command_selected": {
                "deadline_ms": 40,
                "lifespan_ms": 20,
                "application_valid_for_cap_ms": 100,
                "max_origin_age_at_consumer_ms": 70,
            },
            "vehicle_command_authorized": {
                "deadline_ms": 40,
                "lifespan_ms": 50,
                "application_valid_for_cap_ms": 100,
                "max_origin_age_at_consumer_ms": 120,
            },
            "safety_permit_lease": {
                "deadline_ms": 100,
                "lifespan_ms": 75,
                "application_valid_for_cap_ms": 200,
                "max_origin_age_at_consumer_ms": 75,
            },
            "execution_authorization_lease": {
                "deadline_ms": 200,
                "lifespan_ms": 150,
                "application_valid_for_cap_ms": 400,
                "max_origin_age_at_consumer_ms": 150,
            },
            "system_readiness_lease": {
                "deadline_ms": 400,
                "lifespan_ms": 200,
                "application_valid_for_cap_ms": 600,
                "max_origin_age_at_consumer_ms": 200,
            },
            "transport_session_lease": {
                "deadline_ms": 200,
                "lifespan_ms": 100,
                "application_valid_for_cap_ms": 300,
                "max_origin_age_at_consumer_ms": 100,
            },
            "clock_status_lease": {
                "deadline_ms": 200,
                "lifespan_ms": 100,
                "application_valid_for_cap_ms": 300,
                "max_origin_age_at_consumer_ms": 100,
            },
            "work_command_candidate": {
                "deadline_ms": 150,
                "lifespan_ms": 100,
                "application_valid_for_cap_ms": 300,
                "max_origin_age_at_consumer_ms": 100,
            },
            "work_command_authorized": {
                "deadline_ms": 150,
                "lifespan_ms": 100,
                "application_valid_for_cap_ms": 200,
                "max_origin_age_at_consumer_ms": 200,
            },
            "vehicle_state_control": {
                "deadline_ms": 60,
                "lifespan_ms": 50,
                "application_freshness_cap_ms": 100,
            },
        }
        for profile_name, expected_values in expected.items():
            profile = qos_profiles.get(profile_name)
            if not isinstance(profile, dict):
                self.error(f"QoS: missing BL-04 profile {profile_name}")
                continue
            for field, expected_value in expected_values.items():
                if profile.get(field) != expected_value:
                    self.error(
                        f"QoS {profile_name}: {field} must be {expected_value}, got {profile.get(field)}"
                    )
            if profile_name == "vehicle_state_control":
                if profile.get("depth") not in {3, 4, 5}:
                    self.error("QoS vehicle_state_control: depth must remain within BL-04 range 3-5")
            elif profile.get("depth") != 1:
                self.error(f"QoS {profile_name}: command/lease depth must be 1")

    def validate_sensor_and_safety_contracts(
        self,
        topic: dict[str, Any],
        qos_profiles: dict[str, Any],
        tf: dict[str, Any],
        lifecycle: dict[str, Any],
    ) -> None:
        endpoints = {item.get("id"): item for item in topic.get("endpoints", [])}
        transports = topic.get("transport_bindings", {})
        raw_expected = {
            "camera_image_raw": (
                "sensors/camera/image_raw",
                "sensor_msgs/msg/Image",
                "raw_camera_image_stream",
            ),
            "camera_info": (
                "sensors/camera/camera_info",
                "sensor_msgs/msg/CameraInfo",
                "raw_camera_info_stream",
            ),
            "lidar_pointcloud_raw": (
                "sensors/lidar/points",
                "sensor_msgs/msg/PointCloud2",
                "raw_pointcloud_stream",
            ),
            "imu_raw": ("sensors/imu/data", "sensor_msgs/msg/Imu", "raw_imu_stream"),
            "wheel_odometry_raw": (
                "sensors/wheel/odometry",
                "nav_msgs/msg/Odometry",
                "raw_odometry_stream",
            ),
            "sensor_sample_timing": (
                "sensors/sample_timing",
                "dg202604_interfaces/msg/SensorSampleTiming",
                "sensor_sample_timing_stream",
            ),
        }
        for endpoint_id, (name, type_name, qos_name) in raw_expected.items():
            endpoint = endpoints.get(endpoint_id)
            if not isinstance(endpoint, dict):
                self.error(f"topic_manifest: missing raw sensor endpoint {endpoint_id}")
                continue
            if (endpoint.get("name"), endpoint.get("type"), endpoint.get("qos_profile")) != (
                name,
                type_name,
                qos_name,
            ):
                self.error(f"topic_manifest {endpoint_id}: name/type/QoS binding mismatch")
            if endpoint.get("ground_truth_payload_forbidden") is not True:
                self.error(f"topic_manifest {endpoint_id}: ground-truth payload must be forbidden")
            if endpoint_id != "sensor_sample_timing":
                if endpoint.get("registered_stream_id") != endpoint_id:
                    self.error(f"topic_manifest {endpoint_id}: registered_stream_id must equal endpoint id")
                if endpoint.get("sample_timing_correlation_key") != [
                    "active_transport_session_id",
                    "registered_stream_id",
                    "payload_header_stamp",
                    "payload_header_frame_id",
                ]:
                    self.error(f"topic_manifest {endpoint_id}: four-field payload correlation key is not frozen")
                if endpoint.get("association_cache_window_ms") != 200:
                    self.error(f"topic_manifest {endpoint_id}: association_cache_window_ms must be 200")
            if endpoint_id != "sensor_sample_timing" and endpoint.get("sample_timing_sidecar") != "sensors/sample_timing":
                self.error(f"topic_manifest {endpoint_id}: SensorSampleTiming sidecar is required")
            p2_binding = endpoint.get("bindings", {}).get("P2", {})
            transport_name = p2_binding.get("transport") if isinstance(p2_binding, dict) else None
            if not isinstance(transport_name, str):
                self.error(f"topic_manifest {endpoint_id}: P2 must select one transport name")
                continue
            transport = transports.get(transport_name, {})
            if transport.get("kind") != "PROFILE_SELECTED_CROSS_HOST":
                self.error(f"topic_manifest {endpoint_id}: P2 transport must be profile-selected cross-host")
            if transport.get("logical_flow") != name or transport.get("payload_type") != type_name:
                self.error(f"transport {transport_name}: logical flow/payload does not match {endpoint_id}")
            if transport.get("exactly_one_implementation") is not True:
                self.error(f"transport {transport_name}: exactly one implementation must be selected")
            if transport.get("truth_payload_forbidden") is not True:
                self.error(f"transport {transport_name}: truth payload must be forbidden")
            if transport.get("derived_algorithm_output_forbidden") is not True:
                self.error(f"transport {transport_name}: derived algorithm output must be forbidden")

        invariants = topic.get("hard_invariants", {})
        for key in (
            "p2_pc_to_j6_derived_algorithm_outputs_forbidden",
            "p2_pc_to_j6_ground_truth_forbidden",
            "standard_sensor_payload_requires_correlated_sample_timing",
            "standard_sensor_timing_sidecar_fields_equal_payload_key",
            "standard_sensor_timing_key_unique_within_cache_window",
            "standard_sensor_timing_active_session_must_match_sidecar_context",
            "standard_sensor_timing_cache_window_covers_all_lifespans_and_hard_drop_ages",
            "standard_sensor_timing_cache_presence_never_extends_sample_age",
            "standard_sensor_timing_age_checked_on_arrival_pairing_and_consumption",
            "active_sensor_session_state_required_in_all_profiles",
            "timing_sidecar_cannot_self_authorize_session",
            "p2_session_bootstrap_is_transport_agnostic_and_atomic",
            "p2_session_bootstrap_is_only_pre_session_cross_host_flow",
            "p2_session_uuid_minted_only_by_j6_session_manager",
            "p2_pc_sidecars_require_confirmed_authoritative_session_state",
            "session_acceptance_does_not_imply_motion_readiness",
            "session_ready_requires_peer_confirm_and_manifest_startup_proof_first_messages",
            "pre_ready_session_proof_packets_never_reach_business_consumers",
            "startup_proof_ingress_set_is_manifest_registered_and_hashed",
            "p2_each_cross_host_flow_selects_exactly_one_transport",
        ):
            if invariants.get(key) is not True:
                self.error(f"topic_manifest hard invariant must be true: {key}")
        if invariants.get("standard_sensor_timing_correlation_mode") != "CORRELATION_REGISTERED_STREAM_HEADER":
            self.error("topic_manifest: standard sensor timing correlation mode is not frozen")
        if invariants.get("standard_sensor_timing_key_fields") != [
            "active_transport_session_id",
            "registered_stream_id",
            "payload_header_stamp",
            "payload_header_frame_id",
        ]:
            self.error("topic_manifest: payload timing key fields drifted")
        if invariants.get("standard_sensor_timing_sidecar_key_fields") != [
            "context_channel_session_id",
            "stream_id",
            "source_stamp",
            "source_frame_id",
        ]:
            self.error("topic_manifest: sidecar timing key fields drifted")
        if invariants.get("standard_sensor_timing_association_cache_window_ms") != 200:
            self.error("topic_manifest: association cache window must be 200 ms")
        if invariants.get("active_sensor_session_authority") != "session_manager":
            self.error("topic_manifest: active sensor session authority must be session_manager")

        timing_endpoint = endpoints.get("sensor_sample_timing", {})
        if timing_endpoint.get("registered_stream_ids") != [
            "camera_image_raw",
            "camera_info",
            "lidar_pointcloud_raw",
            "imu_raw",
            "wheel_odometry_raw",
        ]:
            self.error("topic_manifest sensor_sample_timing: registered stream IDs drifted")
        if timing_endpoint.get("correlation_key") != [
            "context_channel_session_id",
            "stream_id",
            "source_stamp",
            "source_frame_id",
        ]:
            self.error("topic_manifest sensor_sample_timing: sidecar correlation key drifted")
        if timing_endpoint.get("payload_field_equality") != {
            "context_channel_session_id": "active_transport_session_id",
            "stream_id": "manifest_registered_stream_id",
            "source_stamp": "payload_header_stamp",
            "source_frame_id": "payload_header_frame_id",
        }:
            self.error("topic_manifest sensor_sample_timing: payload equality mapping drifted")
        if timing_endpoint.get("association_cache_window_ms") != 200:
            self.error("topic_manifest sensor_sample_timing: association cache window must be 200 ms")
        if timing_endpoint.get("association_cache_window_starts_on_first_arrival") is not True:
            self.error("topic_manifest sensor_sample_timing: cache must start on first arrival")
        if timing_endpoint.get("cache_window_must_cover_all_payload_sidecar_lifespans_and_hard_drop_ages") is not True:
            self.error("topic_manifest sensor_sample_timing: cache coverage rule drifted")
        expected_timing_endpoint_safety = {
            "cache_window_uniqueness_required_per_stream": True,
            "sample_sequence_role": "SIDECAR_CONTINUITY_AUDIT_ONLY",
            "device_sample_id_role": "OPTIONAL_SUPPLEMENTAL_AUDIT_ONLY",
            "unmatched_duplicate_invalid_or_ambiguous_effect": "REJECT_TIMING_AND_SAFETY_CRITICAL_SAMPLE",
            "receive_stamp_must_not_replace_source_stamp": True,
            "ground_truth_payload_forbidden": True,
        }
        for key, expected in expected_timing_endpoint_safety.items():
            if timing_endpoint.get(key) != expected:
                self.error(f"topic_manifest sensor_sample_timing: {key} drifted")

        raw_qos_names = {
            "camera_image_raw": ("raw_camera_image_stream", 80),
            "camera_info": ("raw_camera_info_stream", 80),
            "lidar_pointcloud_raw": ("raw_pointcloud_stream", 80),
            "imu_raw": ("raw_imu_stream", 50),
            "wheel_odometry_raw": ("raw_odometry_stream", 50),
        }
        timing_qos = qos_profiles.get("sensor_sample_timing_stream", {})
        if timing_qos.get("lifespan_ms") != 80:
            self.error("QoS sensor_sample_timing_stream: lifespan_ms must be 80")
        expected_hard_drop_by_stream = {stream_id: age for stream_id, (_, age) in raw_qos_names.items()}
        if timing_qos.get("per_stream_hard_drop_max_transport_age_ms") != expected_hard_drop_by_stream:
            self.error("QoS sensor_sample_timing_stream: per-stream 50/80 ms hard-drop map drifted")
        for endpoint_id, (qos_name, hard_drop_age_ms) in raw_qos_names.items():
            profile = qos_profiles.get(qos_name, {})
            rules = profile.get("application_rules", {})
            if profile.get("hard_drop_max_transport_age_ms") != hard_drop_age_ms:
                self.error(f"QoS {qos_name}: hard-drop age must be {hard_drop_age_ms} ms")
            if profile.get("lifespan_ms") != hard_drop_age_ms:
                self.error(f"QoS {qos_name}: lifespan must equal the {hard_drop_age_ms} ms hard-drop age")
            if rules.get("correlation_mode") != "CORRELATION_REGISTERED_STREAM_HEADER":
                self.error(f"QoS {qos_name}: correlation mode drifted")
            if rules.get("correlation_key_fields") != [
                "active_transport_session_id",
                "registered_stream_id",
                "payload_header_stamp",
                "payload_header_frame_id",
            ]:
                self.error(f"QoS {qos_name}: payload correlation key drifted")
            if rules.get("association_cache_window_ms") != 200 or rules.get("key_unique_within_association_cache_window") is not True:
                self.error(f"QoS {qos_name}: association cache rule drifted")
            for key in (
                "association_cache_window_starts_on_first_arrival",
                "payload_and_sidecar_age_checked_on_arrival_pair_formation_and_consumption",
                "cache_presence_never_extends_hard_drop_age",
                "active_transport_session_must_equal_sidecar_context_channel_session_id",
            ):
                if rules.get(key) is not True:
                    self.error(f"QoS {qos_name}: {key} must remain true")
            if 200 < max(
                int(profile.get("lifespan_ms", 0)),
                int(profile.get("hard_drop_max_transport_age_ms", 0)),
                int(timing_qos.get("lifespan_ms", 0)),
            ):
                self.error(f"QoS {qos_name}: cache window is shorter than transport/lifespan bounds")
        timing_rules = timing_qos.get("application_rules", {})
        for key, expected in {
            "correlation_mode": "CORRELATION_REGISTERED_STREAM_HEADER",
            "correlation_key_fields": [
                "context_channel_session_id",
                "stream_id",
                "source_stamp",
                "source_frame_id",
            ],
            "association_cache_window_ms": 200,
            "context_channel_session_id_must_equal_active_transport_session_id": True,
            "key_unique_within_association_cache_window": True,
            "cache_window_must_cover_all_payload_sidecar_lifespans_and_hard_drop_ages": True,
            "association_cache_window_starts_on_first_arrival": True,
            "payload_and_sidecar_age_checked_on_arrival_pair_formation_and_consumption": True,
            "cache_presence_never_extends_hard_drop_age": True,
        }.items():
            if timing_rules.get(key) != expected:
                self.error(f"QoS sensor_sample_timing_stream: {key} drifted")

        tf_rule = tf.get("time_alignment_rules", {}).get("standard_sensor_timing_correlation", {})
        if tf_rule.get("payload_key_fields") != ["active_transport_session_id", "registered_stream_id", "header_stamp", "header_frame_id"]:
            self.error("TF timing rule: payload key fields drifted")
        if tf_rule.get("sidecar_key_fields") != ["context_channel_session_id", "stream_id", "source_stamp", "source_frame_id"]:
            self.error("TF timing rule: sidecar key fields drifted")
        if tf_rule.get("association_cache_window_ms") != 200 or tf_rule.get("active_session_exact_match_required") is not True:
            self.error("TF timing rule: session/cache invariants drifted")
        for key in (
            "association_cache_window_starts_on_first_arrival",
            "payload_and_sidecar_age_checked_on_arrival_pair_formation_and_consumption",
            "cache_presence_never_extends_hard_drop_age",
        ):
            if tf_rule.get(key) is not True:
                self.error(f"TF timing rule: {key} must remain true")
        if tf_rule.get("active_session_authority") != "session_manager" or tf_rule.get(
            "sidecar_may_self_authorize_session"
        ) is not False:
            self.error("TF timing rule: session_manager must remain the independent session authority")

        session_endpoint = endpoints.get("transport_session_state", {})
        if (
            session_endpoint.get("authority_policy") != "exactly_one_for_active_profile"
            or session_endpoint.get("authority") != "session_manager"
            or session_endpoint.get("active_session_source_for_sensor_correlation") is not True
            or session_endpoint.get("sidecar_may_self_authorize_session") is not False
        ):
            self.error("topic_manifest transport_session_state: independent session authority drifted")
        expected_session_bindings = {
            "P1": {
                "publisher": "session_manager_pc",
                "transport": "p1_pc_local_dds",
                "required": True,
                "session_origin": "LOCAL_DDS_RUN_SESSION",
            },
            "P2": {
                "publisher": "session_manager_j6",
                "transport": "p2_j6_local_dds",
                "additional_routes": ["p2_peer_session_bootstrap"],
                "required": True,
                "session_origin": "VERIFIED_HIL_PEER_SESSION_HANDSHAKE",
                "pc_sidecar_publish_requires_confirmed_state": True,
            },
            "P3": {
                "publisher": "session_manager_j6",
                "transport": "p3_j6_local_dds",
                "required": True,
                "session_origin": "LOCAL_DDS_OR_VERIFIED_DEVICE_PEER_SESSION_HANDSHAKE",
            },
        }
        if session_endpoint.get("bindings") != expected_session_bindings:
            self.error("topic_manifest transport_session_state: all-profile binding/origin drifted")

        clock_endpoint = endpoints.get("clock_status", {})
        if (
            clock_endpoint.get("type") != "dg202604_interfaces/msg/ClockStatus"
            or clock_endpoint.get("authority_policy") != "exactly_one"
            or clock_endpoint.get("authority") != "clock_monitor"
            or clock_endpoint.get("qos_profile") != "clock_status_lease"
            or clock_endpoint.get("active_session_source_for_validation") != "transport/session_state"
            or clock_endpoint.get("context_must_match_current_run_and_channel_session") is not True
            or clock_endpoint.get("stale_or_missing_effect") != "REVOKE_READINESS_AND_CONTROL_SESSION"
        ):
            self.error("topic_manifest clock_status: session-bound health contract drifted")

        bootstrap = transports.get("p2_peer_session_bootstrap", {})
        expected_bootstrap_fields = {
            "profile": "P2",
            "kind": "PROFILE_SELECTED_BIDIRECTIONAL_RPC_AND_STATE",
            "direction": "BIDIRECTIONAL",
            "authority_host": "J6",
            "peer_host": "PC",
            "allowed_implementations": ["ROS2_DDS_CROSS_HOST", "VENDOR_TRANSPORT_ADAPTER"],
            "exactly_one_implementation": True,
            "request_response_and_state_must_share_implementation": True,
            "bootstrap_allowed_before_session_ready": True,
            "pre_ready_business_payload_delivery_or_execution_forbidden": True,
            "pre_ready_session_proof_packets_quarantined": True,
            "pre_ready_final_command_or_work_command_forbidden": True,
            "allowed_logical_flows": ["transport/session/establish", "transport/session_state"],
            "startup_proof_required_ingress_flows": [
                "sensors/camera/image_raw",
                "sensors/camera/camera_info",
                "sensors/lidar/points",
                "sensors/imu/data",
                "sensors/wheel/odometry",
                "sensors/sample_timing",
                "vehicle/state",
                "vehicle/capabilities",
                "work/state",
                "work/capabilities",
                "energy/state",
                "/clock",
                "joint_states",
            ],
            "event_only_ingress_flows_not_required_for_startup_proof": [
                "vehicle/command_ack",
                "work/command_ack",
                "diagnostics/raw",
            ],
            "resolved": False,
            "readiness_when_unresolved": False,
        }
        if bootstrap != expected_bootstrap_fields:
            self.error("topic_manifest p2_peer_session_bootstrap: atomic transport-agnostic binding drifted")

        rpc_endpoints = {item.get("id"): item for item in topic.get("rpc_endpoints", [])}
        session_rpc = rpc_endpoints.get("establish_transport_session", {})
        if (
            session_rpc.get("type") != "dg202604_interfaces/srv/EstablishTransportSession"
            or session_rpc.get("server_authority") != "session_manager"
            or session_rpc.get("clients") != ["profile_session_peer"]
            or session_rpc.get("bootstrap_control_plane") is not True
            or session_rpc.get("server_mints_channel_session_id") is not True
            or session_rpc.get("accepted_response_does_not_imply_motion_readiness") is not True
            or session_rpc.get("ready_requires_confirm_and_manifest_startup_proof_first_messages") is not True
            or session_rpc.get("client_nonce_nonzero_and_unique_per_requester_boot_epoch") is not True
            or session_rpc.get("max_pending_sessions_per_requester_boot") != 1
            or session_rpc.get("confirm_matches_pending_request_except_phase_request_id_and_confirmed_uuid") is not True
            or session_rpc.get("pending_ttl_source") != "MIN_REQUEST_MAX_TRANSPORT_AGE_AND_SERVER_STEADY_CAP"
            or session_rpc.get("pending_ttl_uses_steady_clock") is not True
            or session_rpc.get("new_request_atomically_closes_prior_pending") is not True
            or session_rpc.get("expired_replaced_or_mismatched_confirm_effect") != "CLOSED_SESSION_MISMATCH"
        ):
            self.error("topic_manifest establish_transport_session: authority/readiness semantics drifted")
        expected_rpc_bindings = {
            "P1": {
                "server": "session_manager_pc",
                "client_routes": ["p1_pc_local_dds"],
                "response_routes": ["p1_pc_local_dds"],
                "required": False,
            },
            "P2": {
                "server": "session_manager_j6",
                "client_routes": ["p2_peer_session_bootstrap"],
                "response_routes": ["p2_peer_session_bootstrap"],
                "required": True,
            },
            "P3": {
                "server": "session_manager_j6",
                "client_routes": ["p3_j6_local_dds"],
                "response_routes": ["p3_j6_local_dds"],
                "required_when": "external_device_transport_selected",
            },
        }
        if session_rpc.get("bindings") != expected_rpc_bindings:
            self.error("topic_manifest establish_transport_session: profile bindings drifted")

        expected_identity_authority = {
            "run_id": {
                "sole_minter": "session_manager",
                "rotate_on": ["new_system_run", "system_reset", "clock_backward_jump", "profile_restart"],
            },
            "channel_session_id": {
                "sole_minter": "session_manager",
                "rotate_on": ["session_manager_restart", "transport_reconnect"],
            },
            "producer_boot_id": {
                "sole_minter": "each_process_for_itself",
                "rotate_on": ["process_start"],
            },
        }
        if lifecycle.get("identity_authority") != expected_identity_authority:
            self.error("Lifecycle identity authority drifted")

        session_component = lifecycle.get("components", {}).get("session_manager", {})
        if (
            session_component.get("required_profiles") != ["P1", "P2", "P3"]
            or session_component.get("depends_on") != ["profile_config"]
            or session_component.get("authoritative_output") != "transport/session_state"
            or session_component.get("identity_authority_ref") != "identity_authority"
            or session_component.get("sidecar_may_self_authorize_session") is not False
        ):
            self.error("Lifecycle session_manager: all-profile independent authority drifted")
        required_session_preconditions = {
            "local_producer_boot_id_and_authoritative_run_id_minted",
            "bootstrap_control_plane_is_only_pre_session_cross_host_flow",
            "old_session_cache_empty",
        }
        if not required_session_preconditions.issubset(set(session_component.get("activate_preconditions", []))):
            self.error("Lifecycle session_manager: bootstrap activation preconditions are incomplete")
        required_session_ready = {
            "local_session_minted_or_peer_request_and_confirm_completed",
            "active_channel_session_unique_for_profile_and_run",
            "first_identity_bound_incrementing_message_seen_for_each_manifest_designated_startup_proof_ingress_binding",
        }
        if not required_session_ready.issubset(set(session_component.get("ready_preconditions", []))):
            self.error("Lifecycle session_manager: READY preconditions are incomplete")
        if (
            session_component.get("sole_run_id_minter") is not True
            or session_component.get("sole_channel_session_id_minter") is not True
            or session_component.get("producer_boot_id_scope") != "session_manager_process_only"
            or session_component.get("accepted_rpc_does_not_imply_motion_readiness") is not True
        ):
            self.error("Lifecycle session_manager: mint/readiness authority drifted")
        system_manager = lifecycle.get("components", {}).get("system_manager", {})
        if system_manager.get("restart_effect") != [
            "request_identity_rotation_from_session_manager",
            "full_readiness_recheck",
            "no_automatic_motion_resume",
        ]:
            self.error("Lifecycle system_manager: identity rotation authority drifted")
        session_peer = lifecycle.get("components", {}).get("session_peer", {})
        if (
            session_peer.get("required_profiles") != ["P2"]
            or session_peer.get("conditional_profiles") != {"P3": "external_device_transport_selected"}
            or session_peer.get("depends_on") != ["profile_config", "session_manager"]
            or session_peer.get("authority") is not False
            or session_peer.get("pc_sidecar_publish_before_confirmed_state") != "forbidden"
        ):
            self.error("Lifecycle session_peer: non-authoritative conditional profile contract drifted")
        transport_adapter = lifecycle.get("components", {}).get("transport_adapter", {})
        if transport_adapter.get("required_profiles") != [] or transport_adapter.get("conditional_profiles") != {
            "P2": "vendor_transport_selected",
            "P3": "external_vendor_transport_enabled",
        }:
            self.error("Lifecycle transport_adapter: native DDS must not require a vendor adapter")
        for dependent_name in ("system_manager", "sensor_wrappers"):
            dependent = lifecycle.get("components", {}).get(dependent_name, {})
            if "session_manager" not in dependent.get("depends_on", []):
                self.error(f"Lifecycle {dependent_name}: must depend on session_manager")

        hazard_endpoint = endpoints.get("hazards", {})
        if hazard_endpoint.get("fresh_valid_observation_effect") != "APPLY_REGISTERED_TYPE_SEVERITY_GEOMETRY_POLICY":
            self.error("topic_manifest hazards: fresh observation policy drifted")
        if hazard_endpoint.get("stale_or_missing_effect") != "REVOKE_READINESS_AND_SAFETY_PERMIT_AND_STOP":
            self.error("topic_manifest hazards: stale/missing effect drifted")
        if hazard_endpoint.get("payload_degraded_cannot_satisfy_stream_freshness") is not True:
            self.error("topic_manifest hazards: DEGRADED payload must not satisfy freshness")
        hazard_qos = qos_profiles.get("hazard_safety_state", {})
        hazard_rules = hazard_qos.get("application_rules", {})
        for key, expected in {
            "fresh_valid_observation_effect": "APPLY_REGISTERED_TYPE_SEVERITY_GEOMETRY_POLICY",
            "stale_or_missing_effect": "REVOKE_READINESS_AND_SAFETY_PERMIT_AND_STOP",
            "payload_degraded_cannot_satisfy_stream_freshness": True,
        }.items():
            if hazard_rules.get(key) != expected:
                self.error(f"QoS hazard_safety_state: {key} drifted")
        hazard_component = lifecycle.get("components", {}).get("hazard_fusion", {})
        if hazard_component.get("failure_effect") != "REVOKE_READINESS_AND_SAFETY_PERMIT_AND_STOP":
            self.error("Lifecycle hazard_fusion: stale/missing effect drifted")
        if hazard_component.get("fresh_valid_observation_effect") != "APPLY_REGISTERED_TYPE_SEVERITY_GEOMETRY_POLICY":
            self.error("Lifecycle hazard_fusion: fresh observation policy drifted")
        if hazard_component.get("payload_degraded_cannot_satisfy_stream_freshness") is not True:
            self.error("Lifecycle hazard_fusion: DEGRADED payload must not satisfy freshness")
        sensor_component = lifecycle.get("components", {}).get("sensor_wrappers", {})
        required_sensor_preconditions = {
            "active_transport_session_matches_timing_context",
            "association_cache_window_covers_payload_sidecar_lifespans_and_hard_drop_age",
            "sample_age_checked_on_arrival_pair_formation_and_consumption",
            "cache_presence_does_not_extend_hard_drop_age",
        }
        if not required_sensor_preconditions.issubset(set(sensor_component.get("activate_preconditions", []))):
            self.error("Lifecycle sensor_wrappers: session/cache correlation preconditions are incomplete")

        safety_endpoints = {
            "localization_state": ("localization_safety_state", True),
            "obstacle_tracks": ("obstacle_safety_state", True),
            "hazards": ("hazard_safety_state", True),
            "vehicle_command_candidate": ("vehicle_command_candidate", False),
            "vehicle_command_selected": ("vehicle_command_selected", False),
            "vehicle_command_authorized": ("vehicle_command_authorized", False),
            "safety_permit": ("safety_permit_lease", False),
            "execution_authorization": ("execution_authorization_lease", False),
            "system_readiness": ("system_readiness_lease", False),
            "transport_session_state": ("transport_session_lease", False),
            "clock_status": ("clock_status_lease", True),
            "cleaning_command_candidate": ("work_command_candidate", False),
            "cleaning_command_authorized": ("work_command_authorized", False),
            "vehicle_state": ("vehicle_state_control", False),
        }
        for endpoint_id, (qos_name, requires_flag) in safety_endpoints.items():
            endpoint = endpoints.get(endpoint_id, {})
            if endpoint.get("qos_profile") != qos_name:
                self.error(f"topic_manifest {endpoint_id}: must use safety QoS {qos_name}")
            if requires_flag and endpoint.get("safety_freshness_required") is not True:
                self.error(f"topic_manifest {endpoint_id}: safety_freshness_required must be true")
            profile = qos_profiles.get(qos_name, {})
            for field in ("deadline_ms", "lifespan_ms"):
                if not self.is_finite_number(profile.get(field)):
                    self.error(f"QoS {qos_name}: safety endpoint requires finite {field}")

    @staticmethod
    def idl_constants(text: str) -> dict[str, int]:
        constants: dict[str, int] = {}
        for raw_line in text.splitlines():
            line = raw_line.split("#", 1)[0].strip()
            match = re.fullmatch(r"\w+\s+(\w+)=(\d+)", line)
            if match:
                constants[match.group(1)] = int(match.group(2))
        return constants

    def validate_endpoint_group(
        self,
        endpoints: list[dict[str, Any]],
        group: str,
        interface_types: set[str],
        qos_profiles: dict[str, Any],
        transports: set[str],
    ) -> None:
        ids = [item.get("id") for item in endpoints]
        names = [item.get("name") for item in endpoints]
        if len(ids) != len(set(ids)):
            self.error(f"{group} endpoint IDs are not unique")
        if len(names) != len(set(names)):
            self.error(f"{group} endpoint names are not unique")

        for endpoint in endpoints:
            identity = endpoint.get("id", "unknown")
            status = endpoint.get("implementation_status")
            if status not in {IMPLEMENTED, IMPLEMENTED_P1, DEFERRED}:
                self.error(f"{group} {identity}: invalid implementation_status {status}")
            if endpoint.get("qos_profile") not in qos_profiles:
                self.error(f"{group} {identity}: unresolved QoS {endpoint.get('qos_profile')}")
            bindings = endpoint.get("bindings", {})
            if set(bindings) != PROFILES:
                self.error(f"{group} {identity}: bindings must cover P1/P2/P3")
            for transport in self.find_transport_references(bindings):
                if transport not in transports:
                    self.error(f"{group} {identity}: unresolved transport {transport}")

            type_name = endpoint.get("type", "")
            if status in {IMPLEMENTED, IMPLEMENTED_P1} and type_name.startswith("dg202604_interfaces/"):
                if type_name not in interface_types:
                    self.error(f"{group} {identity}: implemented type does not exist: {type_name}")
            if status == DEFERRED:
                if not endpoint.get("deferred_reason") or not endpoint.get("target_gate"):
                    self.error(f"{group} {identity}: deferred endpoint needs reason and target_gate")

    def find_transport_references(self, value: Any, key: str | None = None) -> Iterable[str]:
        route_keys = {"transport", "additional_routes", "client_routes", "response_routes"}
        if isinstance(value, dict):
            for child_key, child_value in value.items():
                yield from self.find_transport_references(child_value, child_key)
        elif isinstance(value, list):
            for child in value:
                yield from self.find_transport_references(child, key)
        elif key in route_keys and isinstance(value, str):
            yield value

    def validate_requirement_aggregation(
        self,
        aggregation: Any,
        registry_by_id: dict[str, dict[str, Any]],
        known_requirements: set[str],
    ) -> None:
        if not isinstance(aggregation, dict):
            self.error("Requirement aggregation root must be a mapping")
            return
        if set(aggregation) != {"schema_version", "version", "status", "rules"}:
            self.error("Requirement aggregation root fields drifted")
        if aggregation.get("schema_version") != "1.0":
            self.error("Requirement aggregation schema_version must be 1.0")
        if aggregation.get("version") != "0.3-review" or aggregation.get("status") != "LINTED":
            self.error("Requirement aggregation must be 0.3-review/LINTED")

        rules = aggregation.get("rules")
        if not isinstance(rules, list):
            self.error("Requirement aggregation rules must be a list")
            return
        rules_by_id = {
            rule.get("rule_id"): rule
            for rule in rules
            if isinstance(rule, dict) and isinstance(rule.get("rule_id"), str)
        }
        expected_rule_ids = {
            "AGG-HMI-TWO-ENTRYPOINTS",
            "AGG-DOC-MULTI-EVIDENCE",
            "AGG-CAN-CAPABILITY-CONDITIONED",
        }
        if len(rules) != 3 or set(rules_by_id) != expected_rule_ids:
            self.error("Requirement aggregation must contain exactly the three reviewed rules")

        for rule_id, rule in rules_by_id.items():
            requirement_ids = rule.get("requirement_ids")
            parent_test_ids = rule.get("parent_test_ids")
            for field, values in (("requirement_ids", requirement_ids), ("parent_test_ids", parent_test_ids)):
                if (
                    not isinstance(values, list)
                    or not values
                    or any(not isinstance(value, str) or not value for value in values)
                    or len(values) != len(set(values))
                ):
                    self.error(f"Requirement aggregation {rule_id}: {field} must be a non-empty unique string list")
            if isinstance(requirement_ids, list):
                unknown = set(requirement_ids) - known_requirements
                if unknown:
                    self.error(f"Requirement aggregation {rule_id}: unknown requirements {sorted(unknown)}")
            if isinstance(parent_test_ids, list):
                for parent_id in parent_test_ids:
                    parent = registry_by_id.get(parent_id)
                    if not isinstance(parent, dict):
                        self.error(f"Requirement aggregation {rule_id}: unknown parent TestSpec {parent_id}")
                        continue
                    if isinstance(requirement_ids, list) and not set(requirement_ids).issubset(
                        set(parent.get("requirement_ids", []))
                    ):
                        self.error(
                            f"Requirement aggregation {rule_id}: parent {parent_id} does not cover the aggregated requirement"
                        )
            for prose_field in ("pass_rule", "failure_rule"):
                if self.is_blank_scalar(rule.get(prose_field)) or self.contains_placeholder(rule.get(prose_field)):
                    self.error(f"Requirement aggregation {rule_id}: {prose_field} must be reviewed text")

        hmi = rules_by_id.get("AGG-HMI-TWO-ENTRYPOINTS", {})
        expected_hmi_dimensions = {
            "entrypoints": [
                {"entrypoint_id": "VOICE", "required": True},
                {
                    "entrypoint_id": "APP_OR_PWA",
                    "required": True,
                    "official_gate": "Q6_PWA_ACCEPTANCE",
                },
            ],
            "shared_intent_contract": True,
            "authoritative_state_source": "mission_supervisor",
            "brain_machine_interface_required": False,
        }
        if (
            hmi.get("requirement_ids") != ["R-HMI-001"]
            or hmi.get("parent_test_ids") != ["T-HMI-01"]
            or hmi.get("operator") != "ALL"
            or hmi.get("required_dimensions") != expected_hmi_dimensions
        ):
            self.error("Requirement aggregation HMI rule exact semantics drifted")

        doc = rules_by_id.get("AGG-DOC-MULTI-EVIDENCE", {})
        expected_doc_evidence = [
            "report_structure_and_page_checks",
            "claim_to_requirement_and_test_trace",
            "sampled_report_number_to_raw_artifact_trace",
            "evidence_level_and_gap_disclosure",
        ]
        if (
            doc.get("requirement_ids") != ["R-DOC-001"]
            or doc.get("parent_test_ids") != ["T-REPORT-01", "T-TRACE-01"]
            or doc.get("operator") != "ALL"
            or doc.get("required_evidence") != expected_doc_evidence
        ):
            self.error("Requirement aggregation DOC rule exact semantics drifted")
        for parent_id in ("T-REPORT-01", "T-TRACE-01"):
            if "SUB" not in registry_by_id.get(parent_id, {}).get("required_profiles", []):
                self.error(f"Requirement aggregation DOC parent {parent_id} must require SUB")

        can = rules_by_id.get("AGG-CAN-CAPABILITY-CONDITIONED", {})
        can_parents = [f"T-CAN-{index:02d}" for index in range(9)]
        expected_activation = [
            "matched_board_sku_revision_bsp_oe_image_and_library_hashes_recorded",
            "actual_channel_and_frame_capability_manifest_recorded",
            "Q10_CAN_FIRMWARE_CHANNELS_AND_WIRING_closed_or_explicitly_blocked",
        ]
        expected_always = ["T-CAN-00", "T-CAN-04", "T-CAN-06", "T-CAN-07", "T-CAN-08"]
        expected_expansion = [
            {
                "capability": "each_declared_physical_channel",
                "test_ids": ["T-CAN-01", "T-CAN-03", "T-CAN-05"],
            },
            {
                "capability": "each_declared_frame_format_and_dlc_combination",
                "test_ids": ["T-CAN-02"],
            },
        ]
        if (
            can.get("requirement_ids") != ["P-CAN-001"]
            or can.get("parent_test_ids") != can_parents
            or can.get("operator") != "ALL_ACTIVATED"
            or can.get("activation_preconditions") != expected_activation
            or can.get("always_activate_when_can_is_vehicle_transport") != expected_always
            or can.get("expand_from_declared_capabilities") != expected_expansion
        ):
            self.error("Requirement aggregation CAN rule exact semantics drifted")
        expanded = {
            test_id
            for item in can.get("expand_from_declared_capabilities", [])
            if isinstance(item, dict)
            for test_id in item.get("test_ids", [])
        }
        always = set(can.get("always_activate_when_can_is_vehicle_transport", []))
        if always & expanded or always | expanded != set(can_parents):
            self.error("Requirement aggregation CAN activation partition must cover each parent exactly once")
        for parent_id in can_parents:
            parent = registry_by_id.get(parent_id, {})
            if "P3" not in parent.get("required_profiles", []) or "P-CAN-001" not in parent.get(
                "requirement_ids", []
            ):
                self.error(f"Requirement aggregation CAN parent {parent_id} must cover P-CAN-001 at P3")
        for prose_field in ("not_applicable_rule", "raw_replay_rule"):
            if self.is_blank_scalar(can.get(prose_field)) or self.contains_placeholder(can.get(prose_field)):
                self.error(f"Requirement aggregation CAN {prose_field} must be reviewed text")
        raw_replay_rule = str(can.get("raw_replay_rule", ""))
        if "T-CAN-07" not in raw_replay_rule or "never use ROS session semantics" not in raw_replay_rule:
            self.error("Requirement aggregation CAN raw replay rule must preserve the independent raw-CAN claim boundary")

        self.summary["aggregation_rules"] = len(rules)
        self.summary["aggregation_status"] = aggregation.get("status")

    def validate_tests(self) -> None:
        error_count_before = len(self.errors)
        registry = self.load_yaml("tests/specs/registry.yaml")
        aggregation = self.load_yaml("tests/specs/requirement_aggregation.yaml")
        tests = registry.get("tests", [])
        if not isinstance(tests, list):
            self.error("Test registry tests must be a list")
            tests = []
        bl04_text = (self.root / "docs/baseline/04_verification_matrix_and_parameter_budget.md").read_text(
            encoding="utf-8"
        )
        expected_ids = set(TEST_ID_PATTERN.findall(bl04_text))
        registry_ids = {item.get("test_id") for item in tests if isinstance(item, dict)}
        self.summary["canonical_tests"] = len(registry_ids)
        self.summary["registry_entries"] = len(tests)
        if len(expected_ids) != 65 or len(tests) != 65 or registry_ids != expected_ids:
            self.error(
                f"Test registry mismatch: BL-04={len(expected_ids)}, entries={len(tests)}, "
                f"unique={len(registry_ids)}, "
                f"missing={sorted(expected_ids - registry_ids)}, extra={sorted(registry_ids - expected_ids)}"
            )
        if registry.get("status") != "MIXED":
            self.error("Test registry status must be MIXED for LINTED P1 and PLANNED non-P1 specs")

        digest = hashlib.sha256()
        digest_paths = [
            self.root / "tests/specs/registry.yaml",
            self.root / "tests/specs/p1_linted_catalog.yaml",
            self.root / "tests/specs/requirement_aggregation.yaml",
            *sorted((self.root / "tests/specs").glob("T-*.yaml")),
        ]
        for path in digest_paths:
            try:
                with path.open("r", encoding="utf-8-sig") as stream:
                    value = yaml.safe_load(stream)
                canonical = json.dumps(value, sort_keys=True, ensure_ascii=True, separators=(",", ":"))
                digest.update(path.name.encode("ascii"))
                digest.update(b"\0")
                digest.update(canonical.encode("utf-8"))
                digest.update(b"\0")
            except Exception as exc:  # noqa: BLE001 - aggregate validation errors
                self.error(f"TestSpec semantic snapshot cannot read {path.name}: {exc}")
        actual_digest = digest.hexdigest()
        if actual_digest != CANONICAL_TESTSPEC_DIGEST:
            self.error(
                "Verification contract semantic snapshot differs from the reviewed BL-05R1 output; "
                f"expected={CANONICAL_TESTSPEC_DIGEST}, actual={actual_digest}"
            )

        bl01_text = (self.root / "docs/baseline/01_requirements_traceability_matrix.md").read_text(
            encoding="utf-8"
        )
        known_requirements = set(REQUIREMENT_ID_PATTERN.findall(bl01_text))
        registry_by_id = {
            item.get("test_id"): item
            for item in tests
            if isinstance(item, dict) and isinstance(item.get("test_id"), str)
        }
        self.validate_requirement_aggregation(aggregation, registry_by_id, known_requirements)
        covered_requirements: set[str] = set()
        unique_case_ids: set[str] = set()
        case_bindings: dict[str, set[tuple[str, str]]] = {}
        explicit_case_bindings = 0
        execution_states: list[str] = []
        allowed_statuses = {"PLANNED", "SPEC_WRITTEN", "LINTED", "RUNNABLE", "EXECUTED"}
        allowed_evidence = {
            "DESIGN_ONLY",
            "P1_SIM_VALIDATED",
            "P2_J6_VALIDATED",
            "P3_REAL_VALIDATED",
            "SUB_ARTIFACT_VALIDATED",
            "OFFICIAL_ACCEPTED",
        }
        required_registry_fields = {
            "test_id",
            "spec_path",
            "spec_version",
            "status",
            "execution_state",
            "validation_domain",
            "obligation",
            "requirement_ids",
            "required_profiles",
            "minimum_evidence_by_profile",
            "case_ids_by_profile",
            "hardware_gates",
            "official_gates",
            "aggregation_rule",
        }
        required_spec_fields = {
            "test_id",
            "version",
            "status",
            "execution_state",
            "validation_domain",
            "obligation",
            "requirement_ids",
            "claim",
            "falsifier",
            "profile",
            "minimum_evidence_by_profile",
            "case_ids_by_profile",
            "preconditions",
            "scenario_data_version",
            "independent_oracle",
            "variables",
            "sample_size",
            "metrics_formula",
            "threshold",
            "allowed_exclusions",
            "observability",
            "artifacts",
            "hardware_gates",
            "official_gates",
            "aggregation_rule",
            "runnable_when",
        }

        for entry in tests:
            if not isinstance(entry, dict):
                self.error("Test registry entry must be a mapping")
                continue
            test_id = entry.get("test_id")
            missing_registry_fields = sorted(required_registry_fields - set(entry))
            if missing_registry_fields:
                self.error(f"Registry {test_id}: missing fields {missing_registry_fields}")
            profiles_list = entry.get("required_profiles", [])
            profiles = set(profiles_list) if isinstance(profiles_list, list) else set()
            if not profiles or not profiles.issubset(TEST_PROFILES):
                self.error(f"Registry {test_id}: invalid or empty required_profiles")
            is_p1_spec = "P1" in profiles
            expected_status = "LINTED" if is_p1_spec else "PLANNED"
            status = entry.get("status")
            if status not in allowed_statuses:
                self.error(f"Registry {test_id}: invalid status {status}")
            elif status != expected_status:
                self.error(f"Registry {test_id}: expected {expected_status}, got {status}")
            execution_state = entry.get("execution_state")
            execution_states.append(execution_state)
            if execution_state != "NOT_EXECUTED":
                self.error(f"Registry {test_id}: no execution evidence exists; must be NOT_EXECUTED")
            for gate_key in ("hardware_gates", "official_gates"):
                if not isinstance(entry.get(gate_key), list):
                    self.error(f"Registry {test_id}: {gate_key} must be a list")
            requirements_list = entry.get("requirement_ids", [])
            if not isinstance(requirements_list, list) or not requirements_list:
                self.error(f"Registry {test_id}: requirement_ids must be a non-empty list")
                requirements_list = []
            requirements = set(requirements_list)
            covered_requirements.update(requirements)
            unknown = requirements - known_requirements
            if unknown:
                self.error(f"Registry {test_id}: unknown requirement IDs {sorted(unknown)}")
            evidence = entry.get("minimum_evidence_by_profile", {})
            cases_by_profile = entry.get("case_ids_by_profile", {})
            evidence_profiles = set(evidence) if isinstance(evidence, dict) else set()
            case_profiles = set(cases_by_profile) if isinstance(cases_by_profile, dict) else set()
            if profiles != evidence_profiles or profiles != case_profiles:
                self.error(f"Registry {test_id}: profile/evidence/case keys differ")
            for profile, level in evidence.items() if isinstance(evidence, dict) else []:
                if level not in allowed_evidence:
                    self.error(f"Registry {test_id}: invalid evidence level {level} for {profile}")
                expected_level = {
                    "P1": "DESIGN_ONLY" if test_id in {"T-HIL-01", "T-ML-01"} else "P1_SIM_VALIDATED",
                    "P2": "P2_J6_VALIDATED",
                    "P3": "P3_REAL_VALIDATED",
                    "SUB": "SUB_ARTIFACT_VALIDATED",
                }.get(profile)
                if level != expected_level:
                    self.error(
                        f"Registry {test_id}: {profile} evidence must be {expected_level}, got {level}"
                    )
            for profile, values in cases_by_profile.items() if isinstance(cases_by_profile, dict) else []:
                if not isinstance(values, list):
                    self.error(f"Registry {test_id}: case binding for {profile} must be a list")
                    continue
                if is_p1_spec and not values:
                    self.error(f"Registry {test_id}: LINTED spec needs explicit cases for {profile}")
                explicit_case_bindings += len(values)
                for case_id in values:
                    unique_case_ids.add(case_id)
                    if not isinstance(case_id, str) or not CASE_ID_PATTERN.fullmatch(case_id):
                        self.error(f"Registry {test_id}: invalid explicit case ID {case_id!r}")
                    else:
                        case_bindings.setdefault(case_id, set()).add((test_id, profile))

            relative_spec_path = entry.get("spec_path", "")
            spec_path = self.root / relative_spec_path
            if not spec_path.is_file():
                self.error(f"Registry {test_id}: missing spec {spec_path}")
                continue
            spec = self.load_yaml(str(spec_path.relative_to(self.root)))
            if not isinstance(spec, dict):
                self.error(f"TestSpec {test_id}: root must be a mapping")
                continue
            missing_fields = sorted(required_spec_fields - set(spec))
            if missing_fields:
                self.error(f"TestSpec {test_id}: missing fields {missing_fields}")
            if spec.get("test_id") != test_id:
                self.error(f"TestSpec {test_id}: test_id mismatch")
            if spec.get("status") != status:
                self.error(f"TestSpec {test_id}: registry/spec status mismatch")
            if spec.get("version") != entry.get("spec_version"):
                self.error(f"TestSpec {test_id}: registry/spec version mismatch")
            if spec.get("execution_state") != execution_state:
                self.error(f"TestSpec {test_id}: registry/spec execution_state mismatch")
            for field in (
                "validation_domain",
                "obligation",
                "minimum_evidence_by_profile",
                "hardware_gates",
                "official_gates",
                "aggregation_rule",
            ):
                if spec.get(field) != entry.get(field):
                    self.error(f"TestSpec {test_id}: registry/spec canonical semantic field differs: {field}")
            if set(spec.get("requirement_ids", [])) != requirements:
                self.error(f"TestSpec {test_id}: registry/spec requirement_ids differ")
            if set(spec.get("profile", [])) != profiles:
                self.error(f"TestSpec {test_id}: registry/spec profile sets differ")
            if spec.get("minimum_evidence_by_profile") != evidence:
                self.error(f"TestSpec {test_id}: registry/spec evidence bindings differ")
            if spec.get("case_ids_by_profile") != cases_by_profile:
                self.error(f"TestSpec {test_id}: registry/spec case bindings differ")
            for gate_key in ("hardware_gates", "official_gates"):
                if not isinstance(spec.get(gate_key), list):
                    self.error(f"TestSpec {test_id}: {gate_key} must be a list")
            for list_field in (
                "requirement_ids",
                "profile",
                "preconditions",
                "metrics_formula",
                "allowed_exclusions",
                "observability",
                "artifacts",
                "hardware_gates",
                "official_gates",
                "runnable_when",
            ):
                if not isinstance(spec.get(list_field), list):
                    self.error(f"TestSpec {test_id}: {list_field} must be a list")

            if is_p1_spec:
                if self.contains_placeholder(spec):
                    self.error(f"TestSpec {test_id}: LINTED spec contains TODO/TBD/placeholder")
                for scalar_field in (
                    "claim",
                    "falsifier",
                    "scenario_data_version",
                    "independent_oracle",
                    "sample_size",
                ):
                    if self.is_blank_scalar(spec.get(scalar_field)):
                        self.error(f"TestSpec {test_id}: LINTED scalar is blank: {scalar_field}")
                for list_field in (
                    "preconditions",
                    "metrics_formula",
                    "allowed_exclusions",
                    "observability",
                    "artifacts",
                    "runnable_when",
                ):
                    if not isinstance(spec.get(list_field), list) or not spec.get(list_field):
                        self.error(f"TestSpec {test_id}: LINTED list must be non-empty: {list_field}")
                variables = spec.get("variables", {})
                for dimension in ("independent", "dependent", "controlled"):
                    values = variables.get(dimension) if isinstance(variables, dict) else None
                    if not isinstance(values, list) or not values:
                        self.error(f"TestSpec {test_id}: variables.{dimension} must be non-empty")
                threshold = spec.get("threshold", {})
                for threshold_field in ("pass", "warning", "hard_fail", "maturity"):
                    value = threshold.get(threshold_field) if isinstance(threshold, dict) else None
                    if self.is_blank_scalar(value):
                        self.error(f"TestSpec {test_id}: threshold.{threshold_field} must be specified")

        self.summary["requirement_ids_covered"] = len(covered_requirements)
        self.summary["explicit_case_bindings"] = explicit_case_bindings
        self.summary["unique_case_ids"] = len(unique_case_ids)
        expected_cross_parent_bindings = {
            "P1-SENSOR-TIME-01": {
                (test_id, profile)
                for test_id in ("T-TIME-01", "T-IFACE-01")
                for profile in ("P1", "P2", "P3")
            },
            "P1-HAZ-FRESH-01": {
                (test_id, profile)
                for test_id in ("T-COND-01", "T-COND-02", "T-SAFE-02")
                for profile in ("P1", "P2", "P3")
            },
            "P1-HAZ-STALE-01": {
                (test_id, profile)
                for test_id in ("T-FAIL-01", "T-SAFE-04")
                for profile in ("P1", "P2", "P3")
            },
        }
        for case_id, expected_bindings in expected_cross_parent_bindings.items():
            actual_bindings = case_bindings.get(case_id, set())
            if actual_bindings != expected_bindings:
                self.error(
                    f"Cross-parent case binding drift for {case_id}: "
                    f"expected={sorted(expected_bindings)}, actual={sorted(actual_bindings)}"
                )
        if len(covered_requirements) != 75:
            self.error(f"Expected 75 covered BL-01 requirement IDs, found {len(covered_requirements)}")

        stage_counts = {
            status: sum(1 for entry in tests if isinstance(entry, dict) and entry.get("status") == status)
            for status in ("PLANNED", "LINTED", "RUNNABLE", "EXECUTED")
        }
        if registry.get("stage_counts") != stage_counts:
            self.error(
                f"Test registry stage_counts mismatch: declared={registry.get('stage_counts')}, actual={stage_counts}"
            )
        if stage_counts != {"PLANNED": 24, "LINTED": 41, "RUNNABLE": 0, "EXECUTED": 0}:
            self.error(f"Test stage counts do not match BL-05R1 review boundary: {stage_counts}")
        self.summary["planned_tests"] = stage_counts["PLANNED"]
        self.summary["linted_tests"] = stage_counts["LINTED"]
        self.summary["runnable_tests"] = stage_counts["RUNNABLE"]
        self.summary["executed_tests"] = stage_counts["EXECUTED"]

        tests_valid = len(self.errors) == error_count_before
        self.summary["testspec_structure_status"] = "STRUCTURE_PASS" if tests_valid else "STRUCTURE_FAIL"
        self.summary["p1_specification_status"] = "LINTED" if tests_valid else "INVALID"
        self.summary["execution_status"] = (
            "NOT_EXECUTED" if execution_states and set(execution_states) == {"NOT_EXECUTED"} else "INVALID"
        )
        self.summary["p1_entry_spec_gate"] = "PASS" if tests_valid else "FAIL"

    @classmethod
    def contains_placeholder(cls, value: Any) -> bool:
        if isinstance(value, str):
            return PLACEHOLDER_PATTERN.search(value) is not None
        if isinstance(value, dict):
            return any(cls.contains_placeholder(key) or cls.contains_placeholder(child) for key, child in value.items())
        if isinstance(value, list):
            return any(cls.contains_placeholder(child) for child in value)
        return False

    @staticmethod
    def is_blank_scalar(value: Any) -> bool:
        return not isinstance(value, str) or not value.strip() or PLACEHOLDER_PATTERN.search(value) is not None

    @staticmethod
    def is_finite_number(value: Any) -> bool:
        return isinstance(value, (int, float)) and not isinstance(value, bool)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("workspace", nargs="?", default=".", type=Path)
    args = parser.parse_args()
    return ContractValidator(args.workspace.resolve()).validate()


if __name__ == "__main__":
    sys.exit(main())
