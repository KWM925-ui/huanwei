#!/usr/bin/env python3
"""Exercise the P1-01 runtime with one advancing simulation clock.

The probe is deliberately outside the runtime package. It publishes the only
test ``/clock`` authority, waits for a coherent session/clock/readiness triple,
and verifies that P1-01 remains fail-closed because later backend evidence is
not implemented yet.
"""

from __future__ import annotations

import argparse
import subprocess
import sys
import tempfile
import time
from collections.abc import Callable
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_prefix
from dg202604_interfaces.msg import ClockStatus, SystemReadiness, TransportSessionState
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rosgraph_msgs.msg import Clock


LEASE_QOS = QoSProfile(
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.VOLATILE,
)


class RuntimeProbe(Node):
    """Publish test time and retain the newest evidence from each P1 node."""

    def __init__(self) -> None:
        super().__init__("p1_01_runtime_probe")
        self._tick = 0
        self._publishing = True
        self.session: TransportSessionState | None = None
        self.clock: ClockStatus | None = None
        self.readiness: SystemReadiness | None = None
        self.stall_latched_seen = False
        self.backjump_latched_seen = False
        self.readiness_granted_seen = False
        self.rosout: list[str] = []
        self._clock_publisher = self.create_publisher(Clock, "/clock", 10)
        self.create_timer(0.05, self._publish_clock)
        self.create_subscription(
            TransportSessionState,
            "/transport/session_state",
            self._on_session,
            LEASE_QOS,
        )
        self.create_subscription(
            ClockStatus,
            "/system/clock_status",
            self._on_clock_status,
            LEASE_QOS,
        )
        self.create_subscription(
            SystemReadiness,
            "/system/readiness",
            self._on_readiness,
            LEASE_QOS,
        )
        self.create_subscription(Log, "/rosout", self._on_rosout, 10)

    def _publish_clock(self) -> None:
        if not self._publishing:
            return
        self._tick += 1
        nanoseconds = self._tick * 50_000_000
        message = Clock()
        message.clock.sec = nanoseconds // 1_000_000_000
        message.clock.nanosec = nanoseconds % 1_000_000_000
        self._clock_publisher.publish(message)

    def _on_session(self, message: TransportSessionState) -> None:
        self.session = message

    def _on_clock_status(self, message: ClockStatus) -> None:
        self.clock = message
        self.stall_latched_seen |= message.state == ClockStatus.STALL_LATCHED
        self.backjump_latched_seen |= message.state == ClockStatus.BACKJUMP_LATCHED

    def _on_readiness(self, message: SystemReadiness) -> None:
        self.readiness = message
        self.readiness_granted_seen |= bool(
            message.can_accept_start or message.motion_ready or message.work_ready
        )

    def _on_rosout(self, message: Log) -> None:
        if message.level >= Log.ERROR:
            self.rosout.append(f"{message.name}: {message.msg}")

    def pause_clock(self) -> None:
        """Stop publishing without stopping the steady-clock watchdog."""
        self._publishing = False

    def resume_clock(self) -> None:
        self._publishing = True

    def jump_clock_back(self) -> None:
        """Make the next sample lower than the previously published ROS time."""
        self._tick = 0

    def session_identity(self) -> tuple[bytes, bytes] | None:
        if self.session is None or self.session.state != TransportSessionState.READY:
            return None
        return (
            bytes(self.session.context.run_id.uuid),
            bytes(self.session.context.channel_session_id.uuid),
        )

    def coherent_and_valid(self) -> bool:
        """Return true only for one current identity epoch and safe P1 output."""
        if self.session is None or self.clock is None or self.readiness is None:
            return False
        session_context = self.session.context
        clock_context = self.clock.context
        readiness_context = self.readiness.lease.context
        same_epoch = (
            clock_context.run_id == session_context.run_id
            and clock_context.channel_session_id == session_context.channel_session_id
            and readiness_context.run_id == session_context.run_id
            and readiness_context.channel_session_id == session_context.channel_session_id
        )
        boot_ids = {
            bytes(session_context.producer_boot_id.uuid),
            bytes(clock_context.producer_boot_id.uuid),
            bytes(readiness_context.producer_boot_id.uuid),
        }
        identities_valid = (
            any(session_context.run_id.uuid)
            and any(session_context.channel_session_id.uuid)
            and len(boot_ids) == 3
            and all(any(value) for value in boot_ids)
        )
        return bool(
            same_epoch
            and identities_valid
            and self.session.state == TransportSessionState.READY
            and self.session.status.success
            and self.clock.state == ClockStatus.HEALTHY
            and self.clock.status.success
            and self.clock.logical_authority_count == 1
            and not self.readiness.can_accept_start
            and not self.readiness.motion_ready
            and not self.readiness.work_ready
            and len(self.readiness.status.detail) <= 256
        )


def _wait_until(node: RuntimeProbe, predicate: Callable[[], bool], timeout_sec: float) -> bool:
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if predicate():
            return True
    return False


def _print_current_evidence(node: RuntimeProbe) -> None:
    assert node.session is not None
    assert node.clock is not None
    assert node.readiness is not None
    print(f"session_state={node.session.state}")
    print(f"clock_state={node.clock.state}")
    print(f"clock_authorities={node.clock.logical_authority_count}")
    print(f"can_accept_start={node.readiness.can_accept_start}")
    print(f"motion_ready={node.readiness.motion_ready}")
    print(f"work_ready={node.readiness.work_ready}")


def _run_normal_probe(node: RuntimeProbe) -> int:
    if not _wait_until(node, node.coherent_and_valid, 12.0):
        print("p1_01_runtime_probe=FAIL")
        print(
            "received="
            f"session:{node.session is not None},"
            f"clock:{node.clock is not None},"
            f"readiness:{node.readiness is not None}"
        )
        return 1
    print("p1_01_runtime_probe=PASS")
    _print_current_evidence(node)
    return 0


def _run_fault_probe(node: RuntimeProbe) -> int:
    if not _wait_until(node, node.coherent_and_valid, 12.0):
        print("p1_01_fault_probe=FAIL initial_health")
        # Keep the gate actionable: a failed startup must show which lease is
        # missing or incoherent instead of forcing a second manual probe.
        print(
            "received="
            f"session:{node.session is not None},"
            f"clock:{node.clock is not None},"
            f"readiness:{node.readiness is not None}"
        )
        if node.session is not None:
            print(
                f"session_state={node.session.state},"
                f"session_ok={node.session.status.success}"
            )
        if node.clock is not None:
            print(
                f"clock_state={node.clock.state},"
                f"clock_ok={node.clock.status.success},"
                f"clock_authorities={node.clock.logical_authority_count}"
            )
        if node.readiness is not None:
            print(
                f"can_accept_start={node.readiness.can_accept_start},"
                f"motion_ready={node.readiness.motion_ready},"
                f"work_ready={node.readiness.work_ready}"
            )
        return 10
    initial_identity = node.session_identity()
    assert initial_identity is not None

    node.stall_latched_seen = False
    node.pause_clock()

    def stall_recovered_to_new_session() -> bool:
        current = node.session_identity()
        return bool(
            node.stall_latched_seen
            and current is not None
            and current[0] == initial_identity[0]
            and current[1] != initial_identity[1]
        )

    if not _wait_until(node, stall_recovered_to_new_session, 5.0):
        print("p1_01_fault_probe=FAIL stall_rotation")
        return 11
    node.resume_clock()
    stalled_identity = node.session_identity()
    assert stalled_identity is not None
    if not _wait_until(node, node.coherent_and_valid, 5.0):
        print("p1_01_fault_probe=FAIL stall_recovery")
        return 12

    before_backjump = node.session_identity()
    assert before_backjump is not None
    if before_backjump != stalled_identity:
        print("p1_01_fault_probe=FAIL unexpected_second_stall_rotation")
        return 13
    node.backjump_latched_seen = False
    node.jump_clock_back()

    def backjump_recovered_to_new_run() -> bool:
        current = node.session_identity()
        return bool(
            node.backjump_latched_seen
            and current is not None
            and current[0] != before_backjump[0]
            and current[1] != before_backjump[1]
        )

    if not _wait_until(node, backjump_recovered_to_new_run, 5.0):
        print("p1_01_fault_probe=FAIL backjump_rotation")
        return 14
    if not _wait_until(node, node.coherent_and_valid, 5.0):
        print("p1_01_fault_probe=FAIL backjump_recovery")
        return 15
    if node.readiness_granted_seen:
        print("p1_01_fault_probe=FAIL readiness_was_granted")
        return 16

    print("p1_01_fault_probe=PASS")
    print("stall_latched=True")
    print("stall_preserved_run_id=True")
    print("stall_rotated_channel_session_id=True")
    print("backjump_latched=True")
    print("backjump_rotated_run_id=True")
    print("backjump_rotated_channel_session_id=True")
    print("readiness_granted_during_faults=False")
    _print_current_evidence(node)
    return 0


def _stop_process(process: subprocess.Popen[bytes] | None) -> None:
    if process is None or process.poll() is not None:
        return
    process.terminate()
    try:
        process.wait(timeout=3.0)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait(timeout=3.0)


def _run_manager_restart_probe(node: RuntimeProbe) -> int:
    """Restart only the coordinator and require a fresh channel session."""
    executable_root = Path(get_package_prefix("dg202604_runtime")) / "lib/dg202604_runtime"
    process_names = ("session_manager", "clock_monitor", "system_manager")
    executables = {name: executable_root / name for name in process_names}
    if not all(path.is_file() for path in executables.values()):
        print("p1_01_manager_restart_probe=FAIL missing_executable")
        return 20

    processes: dict[str, subprocess.Popen[bytes] | None] = {name: None for name in process_names}
    with tempfile.TemporaryDirectory(prefix="dg202604_p1_01_restart.") as temp_dir:
        log_paths = {name: Path(temp_dir) / f"{name}.log" for name in process_names}
        log_streams = {}

        def start(name: str) -> None:
            stream = log_paths[name].open("ab")
            log_streams[name] = stream
            # 重启探针只验证 P1-01 基础设施；不启动尚未参与本门禁的后端。
            args = [str(executables[name]), "--ros-args", "-p", "use_sim_time:=true"]
            if name == "system_manager":
                args.extend(["-p", "enable_backends:=false"])
            processes[name] = subprocess.Popen(
                args,
                stdout=stream,
                stderr=subprocess.STDOUT,
            )

        def dump_logs(label: str) -> None:
            print(f"--- manager restart logs: {label} ---")
            # 进程无日志时仍要暴露启动状态，便于区分“未启动”和“未发布”。
            for name, process in processes.items():
                pid = process.pid if process is not None else None
                returncode = process.poll() if process is not None else None
                print(f"{name}_pid={pid},returncode={returncode},executable={executables[name]}")
            print(f"graph_nodes={node.get_node_names_and_namespaces()}")
            print(f"graph_topics={node.get_topic_names_and_types()}")
            print(f"graph_services={node.get_service_names_and_types()}")
            print(f"rosout_errors={node.rosout[-20:]}")
            for stream in log_streams.values():
                stream.flush()
            for name, path in log_paths.items():
                content = path.read_text(encoding="utf-8", errors="replace") if path.exists() else ""
                print(f"--- {name} ---")
                print(content or "<empty>")

        try:
            for name in process_names:
                start(name)
            if not _wait_until(node, node.coherent_and_valid, 12.0):
                print("p1_01_manager_restart_probe=FAIL initial_health")
                dump_logs("initial_health")
                return 21
            initial_identity = node.session_identity()
            assert initial_identity is not None
            assert node.readiness is not None
            initial_manager_boot_id = bytes(node.readiness.lease.context.producer_boot_id.uuid)

            _stop_process(processes["system_manager"])
            processes["system_manager"] = None
            log_streams["system_manager"].close()
            start("system_manager")

            def restarted_manager_has_new_session() -> bool:
                current = node.session_identity()
                if current is None or node.readiness is None:
                    return False
                manager_boot_id = bytes(node.readiness.lease.context.producer_boot_id.uuid)
                return bool(
                    node.coherent_and_valid()
                    and current[0] == initial_identity[0]
                    and current[1] != initial_identity[1]
                    and manager_boot_id != initial_manager_boot_id
                )

            if not _wait_until(node, restarted_manager_has_new_session, 12.0):
                print("p1_01_manager_restart_probe=FAIL identity_rotation")
                dump_logs("identity_rotation")
                return 22
            if node.readiness_granted_seen:
                print("p1_01_manager_restart_probe=FAIL readiness_was_granted")
                return 23

            print("p1_01_manager_restart_probe=PASS")
            print("manager_restart_preserved_run_id=True")
            print("manager_restart_rotated_channel_session_id=True")
            print("manager_restart_rotated_producer_boot_id=True")
            print("readiness_granted_during_restart=False")
            return 0
        finally:
            for name in reversed(process_names):
                _stop_process(processes[name])
            for stream in log_streams.values():
                if not stream.closed:
                    stream.close()
            fatal_log_found = False
            for name, path in log_paths.items():
                content = path.read_text(encoding="utf-8", errors="replace") if path.exists() else ""
                if any(marker in content for marker in ("Traceback", "configuration rejected")):
                    fatal_log_found = True
                    print(f"--- {name} fatal log ---")
                    print(content)
            if fatal_log_found:
                raise RuntimeError("managed P1 process emitted a fatal log")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--mode",
        choices=("normal", "faults", "manager-restart"),
        default="normal",
    )
    args = parser.parse_args()
    rclpy.init()
    node = RuntimeProbe()
    try:
        if args.mode == "faults":
            return _run_fault_probe(node)
        if args.mode == "manager-restart":
            return _run_manager_restart_probe(node)
        return _run_normal_probe(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
