"""P1-04 evidence recorder.

The recorder observes the runtime and writes append-only event evidence.  It
does not publish commands, readiness, permits, or lifecycle transitions, so a
recorder failure cannot become a control dependency.  Large sensor payloads
are intentionally outside this first P1 recorder; the registered low-rate
state, authorization, safety, TF, clock, and diagnostic streams are captured
with a digest and a bounded JSON representation.
"""

from __future__ import annotations

import hashlib
import json
import signal
import threading
import time
import uuid
from collections import OrderedDict
from pathlib import Path
from typing import Any

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from dg202604_interfaces.msg import (
    AuthorizedCleaningCommand,
    AuthorizedVehicleCommand,
    ClockStatus,
    ExecutionAuthorization,
    SafetyPermit,
    SafetyState,
    SystemReadiness,
    TransportSessionState,
    VehicleCapabilities,
    VehicleCommandAck,
    VehicleState,
    WorkDeviceCapabilities,
    WorkDeviceState,
    WorkCommandAck,
)
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_check_compatible
from rclpy.serialization import serialize_message
from rosgraph_msgs.msg import Clock as ClockMessage
from rosidl_runtime_py.convert import message_to_ordereddict
from std_msgs.msg import Bool, UInt64
from tf2_msgs.msg import TFMessage

from ..core.profile import ProfileConfig
from .common import clock_qos, package_profile_paths, stream_qos


MAX_PAYLOAD_CHARS = 20_000
GRAPH_SNAPSHOT_VERSION = "1.0.0"


def _utc_ns() -> int:
    return time.time_ns()


def _json_safe(value: Any) -> Any:
    """Convert ROS generated values into JSON without leaking repr noise."""

    if isinstance(value, OrderedDict):
        return {str(key): _json_safe(item) for key, item in value.items()}
    if isinstance(value, dict):
        return {str(key): _json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(item) for item in value]
    if isinstance(value, bytes):
        return value.hex()
    if isinstance(value, (str, int, float, bool)) or value is None:
        return value
    return str(value)


def _write_json(path: Path, value: dict[str, Any]) -> None:
    """Atomically replace a JSON artifact so an interrupted run is readable."""

    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(
        json.dumps(value, ensure_ascii=True, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    temporary.replace(path)


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _message_type(message: object) -> str:
    module = message.__class__.__module__
    package = module.split(".")[0]
    return f"{package}/msg/{message.__class__.__name__}"


def _ros_time_ns(message: object) -> int:
    """Extract a ROS timestamp where the message has one, otherwise return 0."""

    if isinstance(message, ClockMessage):
        return int(message.clock.sec) * 1_000_000_000 + int(message.clock.nanosec)
    for owner in (message, getattr(message, "header", None)):
        stamp = getattr(owner, "stamp", None)
        if stamp is not None:
            return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    return 0


def _endpoint_snapshot(info: object) -> dict[str, Any]:
    qos = getattr(info, "qos_profile", None)
    qos_fields = {}
    if qos is not None:
        for field in (
            "history",
            "depth",
            "reliability",
            "durability",
            "deadline",
            "lifespan",
            "liveliness",
            "liveliness_lease_duration",
            "avoid_ros_namespace_conventions",
        ):
            value = getattr(qos, field, None)
            qos_fields[field] = str(value) if field.endswith("duration") or field in {"deadline", "lifespan"} else value
    return {
        "node_name": getattr(info, "node_name", ""),
        "node_namespace": getattr(info, "node_namespace", ""),
        "topic_type": getattr(info, "topic_type", ""),
        "endpoint_type": str(getattr(info, "endpoint_type", "")),
        "gid": bytes(getattr(info, "endpoint_gid", b"")).hex(),
        "qos": qos_fields,
    }


class EvidenceRecorder(Node):
    """Observe registered P1 streams and write bounded evidence artifacts."""

    def __init__(self) -> None:
        super().__init__("evidence_recorder")
        self.declare_parameter("output_dir", "")
        self.declare_parameter("max_events", 10000)
        self.declare_parameter("snapshot_period_s", 2.0)
        requested = str(self.get_parameter("output_dir").value)
        if requested:
            self.output_dir = Path(requested).expanduser()
        else:
            self.output_dir = Path("/tmp") / f"dg202604_evidence_{_utc_ns()}"
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.max_events = int(self.get_parameter("max_events").value)
        if self.max_events <= 0:
            raise ValueError("max_events must be positive")
        self._lock = threading.Lock()
        self._event_count = 0
        self._dropped_events = 0
        self._closed = False
        self._tf_edges: dict[str, dict[str, Any]] = {}
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._run_id = uuid.uuid4()
        self._events_path = self.output_dir / "events.jsonl"
        self._manifest_path = self.output_dir / "run_manifest.json"
        self._graph_path = self.output_dir / "ros_graph_qos_snapshot.json"
        self._timeline_path = self.output_dir / "fault_injection_timeline.json"
        self._manifest = self._build_manifest()
        _write_json(self._manifest_path, self._manifest)
        self._events_path.touch()
        _write_json(self._timeline_path, {"schema_version": "1.0.0", "events": []})
        # Keep the recorder's own subscription registry separate from rclpy's
        # internal ``Node._subscriptions`` list.  Reusing that private name
        # makes shutdown try to remove the same waitable twice.
        self._recorded_subscriptions = []
        self._create_subscriptions()
        period = float(self.get_parameter("snapshot_period_s").value)
        if period <= 0.0:
            raise ValueError("snapshot_period_s must be positive")
        self._snapshot_timer = self.create_timer(period, self._write_graph_snapshot)
        self._write_graph_snapshot()

    def _build_manifest(self) -> dict[str, Any]:
        share, profile_path, lock_path = package_profile_paths()
        config_paths = sorted((share / "config/interfaces").glob("*.yaml"))
        config_paths.extend(sorted((share / "config/profiles").glob("*.json")))
        hashes = {}
        for path in config_paths:
            try:
                hashes[str(path.relative_to(share))] = _sha256_file(path)
            except OSError as exc:
                hashes[str(path.relative_to(share))] = f"ERROR:{exc}"
        profile = ProfileConfig.load(share, profile_path, lock_path)
        return {
            "schema_version": "1.0.0",
            "evidence_run_id": str(self._run_id),
            "status": "IN_PROGRESS",
            "profile_id": profile.profile_id,
            "profile": profile.profile_name,
            "config_version": profile.config_version,
            "config_hash": profile.config_hash,
            "configuration_hashes": hashes,
            "package_share": str(share),
            "started_wall_time_ns": _utc_ns(),
            "topics_recorded": sorted(topic for topic, _, _ in _RECORDED_TOPICS),
            "artifacts": [
                "run_manifest.json",
                "events.jsonl",
                "ros_graph_qos_snapshot.json",
                "fault_injection_timeline.json",
            ],
            "recorder_is_control_independent": True,
        }

    def _create_subscriptions(self) -> None:
        for topic, message_type, qos in _RECORDED_TOPICS:
            self._recorded_subscriptions.append(
                self.create_subscription(
                    message_type,
                    topic,
                    lambda message, recorded_topic=topic: self._record(
                        recorded_topic, message
                    ),
                    qos,
                )
            )

    def _record(self, topic: str, message: object) -> None:
        with self._lock:
            if self._closed:
                return
            if self._event_count >= self.max_events:
                self._dropped_events += 1
                return
            if isinstance(message, TFMessage):
                self._observe_tf(topic, message)
            try:
                payload = _json_safe(message_to_ordereddict(message))
                encoded = json.dumps(payload, ensure_ascii=True, sort_keys=True, separators=(",", ":"))
            except Exception as exc:  # noqa: BLE001 - evidence must retain conversion failures
                payload = {"conversion_error": str(exc)}
                encoded = json.dumps(payload, ensure_ascii=True, sort_keys=True)
            truncated = len(encoded) > MAX_PAYLOAD_CHARS
            if truncated:
                encoded = encoded[:MAX_PAYLOAD_CHARS]
                payload = {"truncated_json": encoded}
            try:
                wire_bytes = serialize_message(message)
                wire_error = ""
            except Exception as exc:  # noqa: BLE001 - retain failed wire serialization
                wire_bytes = encoded.encode("utf-8")
                wire_error = str(exc)
            event = {
                "event_index": self._event_count,
                "wall_time_ns": _utc_ns(),
                "steady_time_ns": self._steady_clock.now().nanoseconds,
                "ros_time_ns": _ros_time_ns(message),
                "topic": topic,
                "type": _message_type(message),
                "wire_sha256": hashlib.sha256(wire_bytes).hexdigest(),
                "wire_size": len(wire_bytes),
                "wire_serialization_error": wire_error,
                "payload_truncated": truncated,
                "payload": payload,
            }
            with self._events_path.open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(event, ensure_ascii=True, sort_keys=True) + "\n")
                stream.flush()
            self._event_count += 1

    def _observe_tf(self, topic: str, message: TFMessage) -> None:
        """Build an edge inventory; duplicate parents remain explicit evidence."""

        for transform in message.transforms:
            child = transform.child_frame_id.strip()
            parent = transform.header.frame_id.strip()
            if not child or not parent:
                continue
            stamp_ns = (
                int(transform.header.stamp.sec) * 1_000_000_000
                + int(transform.header.stamp.nanosec)
            )
            edge = self._tf_edges.setdefault(
                child,
                {
                    "parents": set(),
                    "topics": set(),
                    "sample_count": 0,
                    "first_stamp_ns": stamp_ns,
                    "last_stamp_ns": stamp_ns,
                },
            )
            edge["parents"].add(parent)
            edge["topics"].add(topic)
            edge["sample_count"] += 1
            edge["first_stamp_ns"] = min(edge["first_stamp_ns"], stamp_ns)
            edge["last_stamp_ns"] = max(edge["last_stamp_ns"], stamp_ns)

    def _write_graph_snapshot(self) -> None:
        """Record graph authority and endpoint QoS without changing the graph."""

        try:
            topics = []
            for name, types in self.get_topic_names_and_types():
                publisher_info = self.get_publishers_info_by_topic(name)
                subscription_info = self.get_subscriptions_info_by_topic(name)
                publishers = [_endpoint_snapshot(item) for item in publisher_info]
                subscriptions = [_endpoint_snapshot(item) for item in subscription_info]
                compatibility = []
                for publisher in publisher_info:
                    for subscription in subscription_info:
                        result, reason = qos_check_compatible(
                            publisher.qos_profile, subscription.qos_profile
                        )
                        compatibility.append(
                            {
                                "publisher": publisher.node_name,
                                "subscription": subscription.node_name,
                                "result": str(result),
                                "reason": reason,
                            }
                        )
                topics.append(
                    {
                        "name": name,
                        "types": sorted(types),
                        "publishers": publishers,
                        "subscriptions": subscriptions,
                        "qos_compatibility": compatibility,
                    }
                )
            nodes = [
                {"name": name, "namespace": namespace}
                for name, namespace in self.get_node_names_and_namespaces()
            ]
            services = [
                {"name": name, "types": sorted(types)}
                for name, types in self.get_service_names_and_types()
            ]
            snapshot = {
                "schema_version": GRAPH_SNAPSHOT_VERSION,
                "captured_wall_time_ns": _utc_ns(),
                "nodes": sorted(nodes, key=lambda item: (item["namespace"], item["name"])),
                "topics": sorted(topics, key=lambda item: item["name"]),
                "services": sorted(services, key=lambda item: item["name"]),
                "tf_topics_observed": [item for item in topics if item["name"] in {"/tf", "/tf_static"}],
                "tf_authority_snapshot": self._tf_authority_snapshot(),
                "qos_compatibility": self._qos_compatibility_snapshot(topics),
                "manifest_audit": self._audit_registered_graph(topics),
                "errors": [],
            }
        except Exception as exc:  # noqa: BLE001 - graph audit failure is evidence, not control failure
            snapshot = {
                "schema_version": GRAPH_SNAPSHOT_VERSION,
                "captured_wall_time_ns": _utc_ns(),
                "nodes": [],
                "topics": [],
                "services": [],
                "tf_topics_observed": [],
                "tf_authority_snapshot": {"status": "ERROR", "errors": [str(exc)]},
                "qos_compatibility": {"status": "ERROR", "errors": [str(exc)]},
                "manifest_audit": {"status": "ERROR", "errors": [str(exc)]},
                "errors": [str(exc)],
            }
        _write_json(self._graph_path, snapshot)

    @staticmethod
    def _qos_compatibility_snapshot(topics: list[dict[str, Any]]) -> dict[str, Any]:
        """Summarize publisher/subscription QoS pair checks for human review."""

        pairs = [
            {"topic": topic["name"], **pair}
            for topic in topics
            for pair in topic.get("qos_compatibility", [])
        ]
        incompatible = [
            pair for pair in pairs
            if pair.get("result") not in {"QoSCompatibility.OK", "OK", "0"}
        ]
        if not pairs:
            status = "NO_PUBLISHER_SUBSCRIPTION_PAIRS"
        elif incompatible:
            status = "INCOMPATIBLE"
        else:
            status = "PASS"
        return {
            "status": status,
            "pair_count": len(pairs),
            "incompatible_pair_count": len(incompatible),
            "pairs": pairs,
        }

    def _tf_authority_snapshot(self) -> dict[str, Any]:
        edges = []
        duplicate_children = []
        for child, value in sorted(self._tf_edges.items()):
            parents = sorted(value["parents"])
            if len(parents) > 1:
                duplicate_children.append(child)
            edges.append(
                {
                    "child": child,
                    "parents": parents,
                    "topics": sorted(value["topics"]),
                    "sample_count": value["sample_count"],
                    "first_stamp_ns": value["first_stamp_ns"],
                    "last_stamp_ns": value["last_stamp_ns"],
                }
            )
        if duplicate_children:
            status = "DUPLICATE_PARENT"
        elif edges:
            status = "OBSERVED_NO_DUPLICATE_PARENT"
        else:
            status = "NO_TF_OBSERVED"
        return {
            "status": status,
            "edges": edges,
            "duplicate_parent_children": duplicate_children,
        }

    def _audit_registered_graph(self, topics: list[dict[str, Any]]) -> dict[str, Any]:
        """Compare observed P1 endpoints to the frozen manifest without gating control."""

        import yaml

        share, _, _ = package_profile_paths()
        manifest = yaml.safe_load(
            (share / "config/interfaces/topic_manifest.yaml").read_text(encoding="utf-8")
        )
        observed = {item["name"]: item for item in topics}
        profile_id = str(self._manifest.get("profile_id", "P1"))
        checks = []
        errors = []
        not_observed = []
        for endpoint in manifest.get("endpoints", []):
            name = "/" + endpoint["name"].lstrip("/")
            item = observed.get(name)
            publishers = item.get("publishers", []) if item else []
            publisher_names = sorted({p.get("node_name", "") for p in publishers})
            if item is None or not publishers:
                checks.append({
                    "name": name,
                    "status": "NOT_OBSERVED",
                    "reason": "topic_missing" if item is None else "no_publishers",
                })
                not_observed.append(name)
                continue
            expected_type = endpoint.get("type", "")
            type_ok = expected_type in item.get("types", [])
            binding = endpoint.get("bindings", {}).get(profile_id, {})
            expected_publisher = str(binding.get("publisher", ""))
            declared_aliases = binding.get("observed_publisher_aliases", [])
            if not isinstance(declared_aliases, list) or not all(
                isinstance(alias, str) and alias.strip() for alias in declared_aliases
            ):
                raise ValueError(
                    f"{name}: observed_publisher_aliases must be a list of non-empty strings"
                )
            # Bindings use deployment role names with a host suffix (for
            # example ``sim_work_backend_pc``), while ROS graph node names are
            # concrete process names (``sim_work_backend``). Compare both,
            # plus only the concrete aliases explicitly declared by the
            # binding. This keeps external processes such as Gazebo auditable
            # without accepting arbitrary node-name drift.
            expected_candidates = {
                expected_publisher,
                expected_publisher.removesuffix("_pc"),
                expected_publisher.removesuffix("_j6"),
                *declared_aliases,
            }
            publisher_ok = not expected_publisher or any(
                publisher in expected_candidates for publisher in publisher_names
            )
            if not type_ok:
                status = "TYPE_MISMATCH"
                reason = "observed type does not match manifest"
            elif not publisher_ok:
                status = "AUTHORITY_MISMATCH"
                reason = "observed publisher does not match active-profile binding"
            else:
                status = "PASS"
                reason = "type and active-profile publisher match"
            if status != "PASS":
                errors.append(
                    {
                        "name": name,
                        "expected_type": expected_type,
                        "observed_types": item.get("types", []),
                        "expected_publisher": expected_publisher,
                        "observed_publishers": publisher_names,
                        "status": status,
                    }
                )
            checks.append({"name": name, "status": status, "reason": reason})
        return {
            "status": "MISMATCH" if errors else ("NOT_OBSERVED" if not_observed else "PASS"),
            "active_profile_id": profile_id,
            "checked_endpoint_count": len(checks),
            "not_observed_count": len(not_observed),
            "mismatch_count": len(errors),
            "errors": errors,
            "checks": checks,
        }

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True
            self._write_graph_snapshot()
            self._manifest["status"] = "CLOSED"
            self._manifest["closed_wall_time_ns"] = _utc_ns()
            self._manifest["event_count"] = self._event_count
            self._manifest["dropped_events"] = self._dropped_events
            self._manifest["artifact_hashes"] = {
                path.name: _sha256_file(path)
                for path in (self._events_path, self._graph_path, self._timeline_path)
                if path.exists()
            }
            _write_json(self._manifest_path, self._manifest)


_RECORDED_TOPICS = (
    ("/clock", ClockMessage, clock_qos()),
    ("/transport/session_state", TransportSessionState, stream_qos(depth=5)),
    ("/system/clock_status", ClockStatus, stream_qos(depth=5)),
    ("/system/readiness", SystemReadiness, stream_qos(depth=5)),
    ("/mission/execution_authorization", ExecutionAuthorization, stream_qos(depth=5)),
    ("/safety/permit", SafetyPermit, stream_qos(depth=5)),
    ("/safety/state", SafetyState, stream_qos(depth=5)),
    ("/vehicle/state", VehicleState, stream_qos(depth=20)),
    ("/vehicle/capabilities", VehicleCapabilities, stream_qos(depth=5)),
    ("/vehicle/command_ack", VehicleCommandAck, stream_qos(depth=20)),
    ("/vehicle/command_authorized", AuthorizedVehicleCommand, stream_qos(depth=20)),
    ("/work/state", WorkDeviceState, stream_qos(depth=20)),
    ("/work/capabilities", WorkDeviceCapabilities, stream_qos(depth=5)),
    ("/work/command_ack", WorkCommandAck, stream_qos(depth=20)),
    ("/work/cleaning_command_authorized", AuthorizedCleaningCommand, stream_qos(depth=20)),
    ("/tf", TFMessage, stream_qos(depth=20)),
    ("/tf_static", TFMessage, stream_qos(depth=5)),
    ("/diagnostics/raw", DiagnosticArray, stream_qos(depth=50)),
    ("/sim/executor/vehicle_active", Bool, stream_qos(depth=5)),
    ("/sim/executor/work_enabled", Bool, stream_qos(depth=5)),
    ("/sim/executor/vehicle_watchdog_trips", UInt64, stream_qos(depth=5)),
    ("/sim/executor/work_watchdog_trips", UInt64, stream_qos(depth=5)),
)


def main(args=None) -> None:
    rclpy.init(args=args)
    recorder = EvidenceRecorder()
    stop_requested = threading.Event()

    def request_stop(signum, frame) -> None:  # noqa: ARG001
        # Defer file and graph work to the normal main loop. Signal handlers
        # only set a flag, which avoids re-entering rclpy or JSON I/O.
        stop_requested.set()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    try:
        while rclpy.ok() and not stop_requested.is_set():
            rclpy.spin_once(recorder, timeout_sec=0.2)
    finally:
        # Close while the ROS context is still alive so the final graph/QoS
        # snapshot is meaningful, then tear the node and context down.
        recorder.close()
        recorder.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
