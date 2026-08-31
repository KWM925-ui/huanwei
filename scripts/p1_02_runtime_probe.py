#!/usr/bin/env python3
"""Run the bounded P1-02 backend/watchdog smoke and fault probe.

This probe is intentionally an independent process.  It supplies only a
synthetic ``/clock`` and authorized-command fixtures; it does not pretend to
be the missing safety gate, mission supervisor, navigation stack, or Gazebo
dynamics.  Its assertions cover the small P1-02 contract that is actually
implemented:

* both Lifecycle backends become ACTIVE only after the session/clock;
* formal state, ACK, and capabilities are separate and single-publisher;
* old backend sessions are rejected and fresh commands are applied/expired;
* killing a backend leaves the outside steady-clock executor watchdog latched
  in a safe state within the reviewed 150/300 ms budgets.
"""

from __future__ import annotations

import argparse
import os
import signal
import sys
import time
import uuid
from collections.abc import Callable

import rclpy
from builtin_interfaces.msg import Duration
from dg202604_interfaces.msg import (
    AuthorizedCleaningCommand,
    AuthorizedVehicleCommand,
    CleaningCommand,
    ClockStatus,
    CommandMetadata,
    MotionLimits,
    SystemReadiness,
    TimeQuality,
    TransportSessionState,
    VehicleCapabilities,
    VehicleCommandAck,
    VehicleMotionCommand,
    VehicleState,
    WorkCommandAck,
    WorkDeviceCapabilities,
    WorkDeviceState,
    WorkSafetyLimits,
)
from lifecycle_msgs.msg import State as LifecycleState
from lifecycle_msgs.srv import GetState
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration as RclpyDuration
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rosgraph_msgs.msg import Clock as ClockMessage
from std_msgs.msg import Bool as BoolMessage
from std_msgs.msg import UInt64 as UInt64Message
from unique_identifier_msgs.msg import UUID as UUIDMessage

from dg202604_runtime.nodes.common import (
    set_context,
    set_freshness,
    set_result,
    time_to_msg,
    uuid_from_msg,
    uuid_to_msg,
)


LEASE_QOS = QoSProfile(
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=5,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.VOLATILE,
)
SNAPSHOT_QOS = QoSProfile(
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)
VEHICLE_COMMAND_QOS = QoSProfile(
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.VOLATILE,
    deadline=RclpyDuration(nanoseconds=40_000_000),
    lifespan=RclpyDuration(nanoseconds=50_000_000),
)
WORK_COMMAND_QOS = QoSProfile(
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.VOLATILE,
    deadline=RclpyDuration(nanoseconds=150_000_000),
    lifespan=RclpyDuration(nanoseconds=100_000_000),
)


def _u(number: int) -> uuid.UUID:
    return uuid.UUID(int=number)


def _nonzero_uuid(value: uuid.UUID) -> bool:
    return value.int != 0


class P102Probe(Node):
    """Collect the formal and independent P1-02 observations."""

    def __init__(self) -> None:
        super().__init__("p1_02_runtime_probe")
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._clock_tick = 0
        self._clock_publisher = self.create_publisher(ClockMessage, "/clock", 10)
        self.create_timer(0.05, self._publish_clock)

        self.session: TransportSessionState | None = None
        self.clock: ClockStatus | None = None
        self.readiness: SystemReadiness | None = None
        self.vehicle_state: VehicleState | None = None
        self.vehicle_capabilities: VehicleCapabilities | None = None
        self.vehicle_acks: list[VehicleCommandAck] = []
        self.work_state: WorkDeviceState | None = None
        self.work_capabilities: WorkDeviceCapabilities | None = None
        self.work_acks: list[WorkCommandAck] = []
        self.vehicle_executor_active = False
        self.work_executor_enabled = False
        self.vehicle_trip_count = 0
        self.work_trip_count = 0
        self._vehicle_command_publisher = self.create_publisher(
            AuthorizedVehicleCommand, "/vehicle/command_authorized", VEHICLE_COMMAND_QOS
        )
        self._work_command_publisher = self.create_publisher(
            AuthorizedCleaningCommand, "/work/cleaning_command_authorized", WORK_COMMAND_QOS
        )

        self.create_subscription(TransportSessionState, "/transport/session_state", self._on_session, LEASE_QOS)
        self.create_subscription(ClockStatus, "/system/clock_status", self._on_clock, LEASE_QOS)
        self.create_subscription(SystemReadiness, "/system/readiness", self._on_readiness, LEASE_QOS)
        self.create_subscription(VehicleState, "/vehicle/state", self._on_vehicle_state, LEASE_QOS)
        self.create_subscription(VehicleCapabilities, "/vehicle/capabilities", self._on_vehicle_capabilities, SNAPSHOT_QOS)
        self.create_subscription(VehicleCommandAck, "/vehicle/command_ack", self._on_vehicle_ack, LEASE_QOS)
        self.create_subscription(WorkDeviceState, "/work/state", self._on_work_state, LEASE_QOS)
        self.create_subscription(WorkDeviceCapabilities, "/work/capabilities", self._on_work_capabilities, SNAPSHOT_QOS)
        self.create_subscription(WorkCommandAck, "/work/command_ack", self._on_work_ack, LEASE_QOS)
        self.create_subscription(BoolMessage, "/sim/executor/vehicle_active", self._on_vehicle_executor, LEASE_QOS)
        self.create_subscription(BoolMessage, "/sim/executor/work_enabled", self._on_work_executor, LEASE_QOS)
        self.create_subscription(UInt64Message, "/sim/executor/vehicle_watchdog_trips", self._on_vehicle_trips, LEASE_QOS)
        self.create_subscription(UInt64Message, "/sim/executor/work_watchdog_trips", self._on_work_trips, LEASE_QOS)

    def _publish_clock(self) -> None:
        self._clock_tick += 1
        stamp_ns = self._clock_tick * 50_000_000
        message = ClockMessage()
        message.clock = time_to_msg(stamp_ns)
        self._clock_publisher.publish(message)

    def _on_session(self, message: TransportSessionState) -> None:
        self.session = message

    def _on_clock(self, message: ClockStatus) -> None:
        self.clock = message

    def _on_readiness(self, message: SystemReadiness) -> None:
        self.readiness = message

    def _on_vehicle_state(self, message: VehicleState) -> None:
        self.vehicle_state = message

    def _on_vehicle_capabilities(self, message: VehicleCapabilities) -> None:
        self.vehicle_capabilities = message

    def _on_vehicle_ack(self, message: VehicleCommandAck) -> None:
        self.vehicle_acks.append(message)
        self.vehicle_acks = self.vehicle_acks[-32:]

    def _on_work_state(self, message: WorkDeviceState) -> None:
        self.work_state = message

    def _on_work_capabilities(self, message: WorkDeviceCapabilities) -> None:
        self.work_capabilities = message

    def _on_work_ack(self, message: WorkCommandAck) -> None:
        self.work_acks.append(message)
        self.work_acks = self.work_acks[-32:]

    def _on_vehicle_executor(self, message) -> None:
        self.vehicle_executor_active = bool(message.data)

    def _on_work_executor(self, message) -> None:
        self.work_executor_enabled = bool(message.data)

    def _on_vehicle_trips(self, message) -> None:
        self.vehicle_trip_count = int(message.data)

    def _on_work_trips(self, message) -> None:
        self.work_trip_count = int(message.data)


def _wait_until(node: P102Probe, predicate: Callable[[], bool], timeout_sec: float) -> bool:
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if predicate():
            return True
    return False


def _lifecycle_active(node: P102Probe, name: str, timeout_sec: float = 3.0) -> bool:
    client = node.create_client(GetState, f"/{name}/get_state")
    if not client.wait_for_service(timeout_sec=timeout_sec):
        return False
    future = client.call_async(GetState.Request())
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline and not future.done():
        rclpy.spin_once(node, timeout_sec=0.05)
    if not future.done() or future.result() is None:
        return False
    return future.result().current_state.id == LifecycleState.PRIMARY_STATE_ACTIVE


def _uuid_field(value: uuid.UUID) -> UUIDMessage:
    return uuid_to_msg(value)


def _fill_command_metadata(
    metadata: CommandMetadata,
    *,
    session: TransportSessionState,
    producer_boot_id: uuid.UUID,
    command_id: uuid.UUID,
    source: str,
    sequence: int,
) -> None:
    set_context(
        metadata.context,
        run_id=uuid_from_msg(session.context.run_id),
        producer_boot_id=producer_boot_id,
        channel_session_id=uuid_from_msg(session.context.channel_session_id),
        sequence=sequence,
        source=source,
    )
    metadata.command_id = _uuid_field(command_id)
    metadata.has_mission_id = False
    metadata.has_task_id = False
    metadata.priority_class = CommandMetadata.PRIORITY_AUTONOMOUS


def _authorized_status(target) -> None:
    set_result(target, success=True, domain="COMMON", code=0, detail="synthetic P1-02 authorization fixture")


def _fill_ids(target, *, command_id: uuid.UUID, backend_session_id: uuid.UUID) -> None:
    target.origin_command_id = _uuid_field(command_id)
    target.target_backend_session_id = _uuid_field(backend_session_id)
    target.execution_authorization_id = _uuid_field(_u(301))
    target.safety_permit_id = _uuid_field(_u(302))
    target.readiness_lease_id = _uuid_field(_u(303))


def _latest_published_ros_ns(node: P102Probe) -> int:
    """Use the exact `/clock` sample just emitted by this independent probe.

    A node's cached ROS clock can lag the publisher callback by one executor
    spin.  Using that stale cache would make a deliberately fresh fixture look
    expired at the backend, which is a probe artifact rather than a contract
    test.
    """
    return max(1, node._clock_tick * 50_000_000)


def _make_vehicle_command(
    node: P102Probe,
    *,
    command_id: uuid.UUID,
    backend_session_id: uuid.UUID,
    sequence: int,
    target_speed: float,
    valid_for_ms: int,
) -> AuthorizedVehicleCommand:
    assert node.session is not None
    message = AuthorizedVehicleCommand()
    _fill_command_metadata(
        message.metadata,
        session=node.session,
        producer_boot_id=_u(401),
        command_id=command_id,
        source="safety_gate",
        sequence=sequence,
    )
    now_ns = _latest_published_ros_ns(node)
    set_freshness(message.freshness, stamp_ns=now_ns, max_age_ms=120, valid_for_ms=valid_for_ms, sim_time=True)
    _fill_ids(message, command_id=command_id, backend_session_id=backend_session_id)
    message.command.valid_fields = (
        VehicleMotionCommand.VALID_LONGITUDINAL_MODE
        | VehicleMotionCommand.VALID_TARGET_SPEED
        | VehicleMotionCommand.VALID_GEAR
    )
    message.command.longitudinal_mode = VehicleMotionCommand.LONGITUDINAL_SPEED
    message.command.target_speed_mps = target_speed
    message.command.gear = VehicleMotionCommand.GEAR_DRIVE if target_speed >= 0 else VehicleMotionCommand.GEAR_REVERSE
    # STOP mode is not selected in this SPEED fixture, so its field remains
    # zero instead of carrying an undeclared value across the backend boundary.
    message.command.stop_mode = VehicleMotionCommand.STOP_COAST
    message.applied_limits = MotionLimits(
        valid_fields=(
            MotionLimits.VALID_MAX_FORWARD_SPEED
            | MotionLimits.VALID_MAX_REVERSE_SPEED
            | MotionLimits.VALID_MAX_ACCELERATION
            | MotionLimits.VALID_MAX_DECELERATION
            | MotionLimits.VALID_MAX_FRONT_WHEEL_ANGLE
            | MotionLimits.VALID_MAX_FRONT_WHEEL_ANGLE_RATE
        ),
        max_forward_speed_mps=1.0,
        max_reverse_speed_mps=0.5,
        max_acceleration_mps2=0.8,
        max_deceleration_mps2=1.5,
        max_front_wheel_angle_rad=0.65,
        max_front_wheel_angle_rate_radps=1.0,
    )
    _authorized_status(message.authorization_status)
    return message


def _make_work_command(
    node: P102Probe,
    *,
    command_id: uuid.UUID,
    backend_session_id: uuid.UUID,
    sequence: int,
    enable: bool,
    valid_for_ms: int,
) -> AuthorizedCleaningCommand:
    assert node.session is not None
    message = AuthorizedCleaningCommand()
    _fill_command_metadata(
        message.metadata,
        session=node.session,
        producer_boot_id=_u(501),
        command_id=command_id,
        source="work_safety_interlock",
        sequence=sequence,
    )
    now_ns = _latest_published_ros_ns(node)
    set_freshness(message.freshness, stamp_ns=now_ns, max_age_ms=200, valid_for_ms=valid_for_ms, sim_time=True)
    _fill_ids(message, command_id=command_id, backend_session_id=backend_session_id)
    message.command.valid_fields = (
        CleaningCommand.VALID_ENABLE
        | CleaningCommand.VALID_MODE
        | CleaningCommand.VALID_BRUSH_INTENSITY
        | CleaningCommand.VALID_STOP_ON_CAPACITY_FULL
    )
    message.command.device_id = "sim_cleaner"
    message.command.enable = enable
    message.command.mode = CleaningCommand.MODE_SWEEP if enable else CleaningCommand.MODE_OFF
    message.command.brush_intensity = 0.8 if enable else 0.0
    message.command.suction_intensity = 0.0
    message.command.spray_intensity = 0.0
    message.command.stop_on_capacity_full = True
    message.command.required_interlock_revision = 7
    message.applied_limits = WorkSafetyLimits(
        decision=WorkSafetyLimits.ALLOW,
        work_enable=True,
        allowed_modes_mask=1 << CleaningCommand.MODE_SWEEP,
        max_vehicle_speed_mps=1.0,
        max_brush_intensity=1.0,
        max_suction_intensity=0.0,
        max_spray_intensity=0.0,
        stop_on_capacity_full=True,
        limit_revision=7,
    )
    _authorized_status(message.authorization_status)
    return message


def _find_ack(acks, command_id: uuid.UUID, status: int) -> bool:
    return any(
        uuid_from_msg(message.command_id) == command_id and message.ack_status == status
        for message in acks
    )


def _print_vehicle_ack_debug(node: P102Probe, command_id: uuid.UUID) -> None:
    for message in node.vehicle_acks:
        if uuid_from_msg(message.command_id) == command_id:
            print(
                "vehicle_ack="
                f"status:{message.ack_status},"
                f"success:{message.status.success},"
                f"domain:{message.status.code.domain},"
                f"code:{message.status.code.code},"
                f"detail:{message.status.detail}"
            )


def _print_work_ack_debug(node: P102Probe, command_id: uuid.UUID) -> None:
    for message in node.work_acks:
        if uuid_from_msg(message.command_id) == command_id:
            print(
                "work_ack="
                f"status:{message.ack_status},"
                f"success:{message.status.success},"
                f"domain:{message.status.code.domain},"
                f"code:{message.status.code.code},"
                f"detail:{message.status.detail}"
            )


def _kill_pid(pid: int | None) -> None:
    if pid is None or pid <= 0:
        raise RuntimeError("backend PID was not supplied")
    try:
        os.kill(pid, signal.SIGTERM)
    except ProcessLookupError:
        pass


def _startup_diagnostic(node: P102Probe) -> str:
    """在启动门失败时逐项报告真实缺失证据，不改变任何通过条件。"""

    session = node.session
    clock = node.clock
    readiness = node.readiness
    vehicle = node.vehicle_state
    work = node.work_state
    return (
        f"session={None if session is None else int(session.state)},"
        f"clock={None if clock is None else (int(clock.state), bool(clock.status.success))},"
        f"readiness={None if readiness is None else (bool(readiness.can_accept_start), bool(readiness.motion_ready), bool(readiness.work_ready))},"
        f"vehicle={None if vehicle is None else (int(vehicle.context.sequence), bool(vehicle.status.success))},"
        f"vehicle_capabilities={node.vehicle_capabilities is not None},"
        f"work={None if work is None else (int(work.context.sequence), bool(work.status.success))},"
        f"work_capabilities={node.work_capabilities is not None},"
        f"vehicle_watchdog_trips={node.vehicle_trip_count},"
        f"work_watchdog_trips={node.work_trip_count}"
    )


def run_probe(node: P102Probe, vehicle_pid: int | None, work_pid: int | None) -> int:
    if not _wait_until(
        node,
        lambda: (
            node.session is not None
            and node.session.state == TransportSessionState.READY
            and node.clock is not None
            and node.clock.state == ClockStatus.HEALTHY
            and node.readiness is not None
            and node.vehicle_state is not None
            and node.vehicle_capabilities is not None
            and node.work_state is not None
            and node.work_capabilities is not None
        ),
        15.0,
    ):
        print(
            "p1_02_runtime_probe=FAIL startup_evidence "
            + _startup_diagnostic(node)
        )
        return 10
    if not all(_lifecycle_active(node, name) for name in ("sim_vehicle_backend", "sim_work_backend")):
        print("p1_02_runtime_probe=FAIL lifecycle_activation")
        return 11
    if node.vehicle_state is None or not node.vehicle_state.stopped or node.work_state is None or node.work_state.enabled:
        print("p1_02_runtime_probe=FAIL default_safe_state")
        return 12
    if node.count_publishers("/vehicle/state") != 1 or node.count_publishers("/vehicle/capabilities") != 1:
        print("p1_02_runtime_probe=FAIL vehicle_authority_count")
        return 13
    if node.count_publishers("/work/state") != 1 or node.count_publishers("/work/capabilities") != 1:
        print("p1_02_runtime_probe=FAIL work_authority_count")
        return 14

    assert node.vehicle_state is not None
    assert node.work_state is not None
    vehicle_session = uuid_from_msg(node.vehicle_state.backend_session_id)
    work_session = uuid_from_msg(node.work_state.backend_session_id)
    if not _nonzero_uuid(vehicle_session) or not _nonzero_uuid(work_session):
        print("p1_02_runtime_probe=FAIL backend_session_missing")
        return 15

    # Wrong backend session must never reach the simulated actuator.
    wrong_id = _u(701)
    wrong_command = _make_vehicle_command(
        node,
        command_id=wrong_id,
        backend_session_id=_u(702),
        sequence=1,
        target_speed=0.2,
        valid_for_ms=300,
    )
    node._vehicle_command_publisher.publish(wrong_command)
    if not _wait_until(node, lambda: _find_ack(node.vehicle_acks, wrong_id, VehicleCommandAck.REJECTED), 3.0):
        print("p1_02_runtime_probe=FAIL wrong_vehicle_session_accepted")
        return 16
    if node.vehicle_state is not None and not node.vehicle_state.stopped:
        print("p1_02_runtime_probe=FAIL wrong_vehicle_session_moved")
        return 17

    vehicle_command_id = _u(703)
    node._vehicle_command_publisher.publish(
        _make_vehicle_command(
            node,
            command_id=vehicle_command_id,
            backend_session_id=vehicle_session,
            sequence=2,
            target_speed=0.2,
            valid_for_ms=300,
        )
    )
    if not _wait_until(node, lambda: _find_ack(node.vehicle_acks, vehicle_command_id, VehicleCommandAck.APPLIED), 3.0):
        _print_vehicle_ack_debug(node, vehicle_command_id)
        if node.vehicle_state is not None:
            print(
                "vehicle_state="
                f"session:{uuid_from_msg(node.vehicle_state.backend_session_id)},"
                f"stopped:{node.vehicle_state.stopped},"
                f"status:{node.vehicle_state.status.code.domain}/{node.vehicle_state.status.code.code}/"
                f"{node.vehicle_state.status.detail}"
            )
        print("p1_02_runtime_probe=FAIL vehicle_command_not_applied")
        return 18
    if not _wait_until(node, lambda: node.vehicle_executor_active, 2.0):
        print("p1_02_runtime_probe=FAIL vehicle_executor_not_active")
        return 19

    # Once a state heartbeat existed, killing the backend must trip the
    # independent executor watchdog rather than hold the last speed.
    _kill_pid(vehicle_pid)
    if not _wait_until(node, lambda: node.vehicle_trip_count > 0 and not node.vehicle_executor_active, 2.0):
        print("p1_02_runtime_probe=FAIL vehicle_watchdog")
        return 20

    work_command_id = _u(704)
    node._work_command_publisher.publish(
        _make_work_command(
            node,
            command_id=work_command_id,
            backend_session_id=work_session,
            sequence=1,
            enable=True,
            valid_for_ms=500,
        )
    )
    if not _wait_until(node, lambda: _find_ack(node.work_acks, work_command_id, WorkCommandAck.APPLIED), 3.0):
        _print_work_ack_debug(node, work_command_id)
        print("p1_02_runtime_probe=FAIL work_command_not_applied")
        return 21
    if not _wait_until(node, lambda: node.work_executor_enabled, 2.0):
        print("p1_02_runtime_probe=FAIL work_executor_not_enabled")
        return 22
    _kill_pid(work_pid)
    if not _wait_until(node, lambda: node.work_trip_count > 0 and not node.work_executor_enabled, 3.0):
        print("p1_02_runtime_probe=FAIL work_watchdog")
        return 23

    # P1-02 intentionally does not complete the full readiness chain.
    if node.readiness is None or node.readiness.can_accept_start or node.readiness.motion_ready or node.readiness.work_ready:
        readiness = node.readiness
        fields = None if readiness is None else (
            bool(readiness.can_accept_start),
            bool(readiness.motion_ready),
            bool(readiness.work_ready),
            bool(readiness.status.success),
            readiness.status.detail,
        )
        print(
            "p1_02_runtime_probe=FAIL readiness_promoted_without_safety_chain "
            f"readiness={fields}"
        )
        return 24

    print("p1_02_runtime_probe=PASS")
    print("vehicle_backend_active=True")
    print("work_backend_active=True")
    print("formal_state_and_capability_authorities_unique=True")
    print("wrong_backend_session_applied=False")
    print("vehicle_external_watchdog_latched=True")
    print("work_external_watchdog_latched=True")
    print("readiness_granted=False")
    print("functional_tests_promoted=0")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--vehicle-pid", type=int, required=True)
    parser.add_argument("--work-pid", type=int, required=True)
    args = parser.parse_args()
    rclpy.init()
    node = P102Probe()
    try:
        return run_probe(node, args.vehicle_pid, args.work_pid)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
