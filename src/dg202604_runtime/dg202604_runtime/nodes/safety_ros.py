"""Shared ROS 2 adapters for the P1-03 safety-chain nodes.

This module is deliberately limited to wire-format conversion, receipt-time
tracking, and reviewed QoS constants.  Arbitration, reset, and final admission
decisions remain in :mod:`dg202604_runtime.core.safety`, so PC-SIL, J6-HIL,
and the real backend do not grow separate safety policies.
"""

from __future__ import annotations

import copy
import uuid
from dataclasses import dataclass

from dg202604_interfaces.msg import (
    CleaningCommand,
    CleaningCommandCandidate,
    ExecutionAuthorization,
    FreshnessMetadata,
    MotionLimits,
    SafetyPermit,
    SelectedVehicleCommand,
    SystemReadiness,
    VehicleCommandCandidate,
    VehicleMotionCommand,
    VehicleState,
    WorkSafetyLimits,
)
from rclpy.qos import QoSProfile

from ..core.backend import (
    MotionLimitValues,
    SessionEpoch,
    VehicleCommandValues,
    WorkCommandValues,
    WorkLimitValues,
)
from ..core.identity_clock import ZERO_UUID
from ..core.safety import (
    CandidateValues,
    LeaseEvidence,
    PermitEvidence,
    SelectedVehicleValues,
)
from .common import (
    duration_to_ns,
    freshness_time_quality_valid,
    lease_qos,
    schema_version_tuple,
    stream_qos,
    time_from_msg,
    uuid_from_msg,
)


SYSTEM_READINESS_QOS = lease_qos(deadline_ms=400, lifespan_ms=200)
EXECUTION_AUTHORIZATION_QOS = lease_qos(deadline_ms=200, lifespan_ms=150)
SAFETY_PERMIT_QOS = lease_qos(deadline_ms=100, lifespan_ms=75)
TRANSPORT_SESSION_QOS = lease_qos(deadline_ms=200, lifespan_ms=100)
CLOCK_STATUS_QOS = lease_qos(deadline_ms=200, lifespan_ms=100)

VEHICLE_CANDIDATE_QOS = stream_qos(depth=1, deadline_ms=40, lifespan_ms=50)
VEHICLE_SELECTED_QOS = stream_qos(depth=1, deadline_ms=40, lifespan_ms=20)
VEHICLE_AUTHORIZED_QOS = stream_qos(depth=1, deadline_ms=40, lifespan_ms=50)
WORK_CANDIDATE_QOS = stream_qos(depth=1, deadline_ms=150, lifespan_ms=100)
WORK_AUTHORIZED_QOS = stream_qos(depth=1, deadline_ms=150, lifespan_ms=100)

VEHICLE_STATE_QOS = stream_qos(depth=5, deadline_ms=60, lifespan_ms=50)
WORK_STATE_QOS = stream_qos(depth=5)
LOCALIZATION_STATE_QOS = stream_qos(depth=5, deadline_ms=60, lifespan_ms=50)
OBSTACLE_STATE_QOS = stream_qos(depth=5, deadline_ms=150, lifespan_ms=100)
HAZARD_STATE_QOS = stream_qos(depth=5, deadline_ms=150, lifespan_ms=100)


def _latest_safety_state_qos(
    *, deadline_ms: int, lifespan_ms: int
) -> QoSProfile:
    """为只关心当前快照的安全消费者构造 depth=1 的可靠订阅 QoS。

    发布端仍保持 BL-04 冻结的 depth=5；订阅端缩短本地历史只用于丢弃尚未
    执行的旧快照，可靠性、deadline、lifespan 和应用层 freshness 均不变。
    因此调度拥塞不能再让旧帧排队触发误停车，也不会延长任何状态有效期。
    """

    return stream_qos(depth=1, deadline_ms=deadline_ms, lifespan_ms=lifespan_ms)


VEHICLE_STATE_LATEST_QOS = _latest_safety_state_qos(
    deadline_ms=60, lifespan_ms=50
)
WORK_STATE_LATEST_QOS = _latest_safety_state_qos(deadline_ms=0, lifespan_ms=0)
LOCALIZATION_STATE_LATEST_QOS = _latest_safety_state_qos(
    deadline_ms=60, lifespan_ms=50
)
OBSTACLE_STATE_LATEST_QOS = _latest_safety_state_qos(
    deadline_ms=150, lifespan_ms=100
)
HAZARD_STATE_LATEST_QOS = _latest_safety_state_qos(
    deadline_ms=150, lifespan_ms=100
)


@dataclass(frozen=True)
class ReceivedMessage:
    """One DDS message plus both local receipt clocks."""

    message: object
    received_ros_ns: int
    received_steady_ns: int


def capture(message: object, *, received_ros_ns: int, received_steady_ns: int) -> ReceivedMessage:
    """Deep-copy callback data so a later callback cannot mutate cached evidence."""

    return ReceivedMessage(copy.deepcopy(message), received_ros_ns, received_steady_ns)


def healthy_vehicle_state_can_wait_for_clock(
    message: VehicleState,
    now_ros_ns: int,
) -> bool:
    """判断健康车辆状态是否只因跨 topic 顺序而领先本地仿真时钟。

    该函数只判断消息本身的健康和时间质量，不判断当前 session/backend
    身份；调用方必须在暂存前完成自己的身份匹配。故障、执行器不可用或
    MODE_FAULT 绝不能进入等待槽，必须立即让正式安全缓存失效。
    """

    freshness = message.freshness
    return bool(
        time_from_msg(freshness.generated_stamp) > now_ros_ns
        and message.status.success
        and message.drive_available
        and message.steering_available
        and message.brake_available
        and message.motion_mode != VehicleState.MODE_FAULT
        and not message.faults
        and freshness_time_quality_valid(freshness)
    )


def epoch_matches(context, expected_epoch: SessionEpoch) -> bool:
    return (
        uuid_from_msg(context.run_id) == expected_epoch.run_id
        and uuid_from_msg(context.channel_session_id) == expected_epoch.channel_session_id
    )


def readiness_lease(received: ReceivedMessage | None) -> LeaseEvidence | None:
    if received is None or not isinstance(received.message, SystemReadiness):
        return None
    message = received.message
    return _lease_from_wire(
        "system_readiness",
        message.lease,
        received,
        status_success=bool(
            message.status.success
            and message.can_accept_start
            and message.motion_ready
            and message.work_ready
        ),
    )


def execution_lease(received: ReceivedMessage | None) -> LeaseEvidence | None:
    if received is None or not isinstance(received.message, ExecutionAuthorization):
        return None
    message = received.message
    return _lease_from_wire(
        "execution_authorization",
        message.lease,
        received,
        # revoke_status describes a reset/revoke operation, not the validity
        # of an otherwise active lease.  A producer may leave it at the ROS
        # default while ``revoked=false``; that must not turn a valid
        # execution authorization into a false denial.
        status_success=bool(not message.lease.revoked),
        allowed_sources=tuple(message.allowed_sources),
    )


def permit_evidence(received: ReceivedMessage | None) -> PermitEvidence | None:
    if received is None or not isinstance(received.message, SafetyPermit):
        return None
    message = received.message
    lease = _lease_from_wire(
        "safety_permit",
        message.lease,
        received,
        status_success=bool(not message.lease.revoked),
    )
    return PermitEvidence(
        lease=lease,
        decision=int(message.decision),
        motion_limits=motion_limits_from_msg(message.motion_limits),
        work_limits=work_limits_from_msg(message.work_limits),
    )


def vehicle_candidate_values(received: ReceivedMessage) -> CandidateValues:
    message = received.message
    if not isinstance(message, VehicleCommandCandidate):
        raise TypeError("expected VehicleCommandCandidate")
    context = message.metadata.context
    return CandidateValues(
        source=context.source,
        priority=int(message.metadata.priority_class),
        producer_boot_id=uuid_from_msg(context.producer_boot_id),
        epoch=SessionEpoch(
            uuid_from_msg(context.run_id),
            uuid_from_msg(context.channel_session_id),
        ),
        sequence=int(context.sequence),
        command_id=uuid_from_msg(message.metadata.command_id),
        backend_session_id=uuid_from_msg(message.target_backend_session_id),
        execution_authorization_id=uuid_from_msg(message.execution_authorization_id),
        generated_ros_ns=time_from_msg(message.freshness.generated_stamp),
        max_transport_age_ns=duration_to_ns(message.freshness.max_transport_age),
        valid_for_ns=duration_to_ns(message.freshness.valid_for),
        received_ros_ns=received.received_ros_ns,
        received_steady_ns=received.received_steady_ns,
        payload=vehicle_values_from_msg(message.command),
        time_quality_valid=freshness_time_quality_valid(message.freshness),
        test_id=context.test_id if context.has_test_id else "",
        schema_version=schema_version_tuple(context),
        controller_status_success=bool(message.controller_status.success),
    )


def selected_vehicle_values(received: ReceivedMessage) -> tuple[SelectedVehicleCommand, SelectedVehicleValues]:
    """Normalize a selected vehicle command and retain its wire message.

    The core gate uses the same freshness and identity fields as the arbiter;
    returning the wire object alongside the value object lets the ROS node copy
    payload/mission metadata without recreating command semantics.
    """

    message = received.message
    if not isinstance(message, SelectedVehicleCommand):
        raise TypeError("expected SelectedVehicleCommand")
    context = message.metadata.context
    values = SelectedVehicleValues(
        producer_boot_id=uuid_from_msg(context.producer_boot_id),
        epoch=SessionEpoch(
            uuid_from_msg(context.run_id),
            uuid_from_msg(context.channel_session_id),
        ),
        sequence=int(context.sequence),
        command_id=uuid_from_msg(message.metadata.command_id),
        origin_command_id=uuid_from_msg(message.origin_command_id),
        selected_source=message.selected_source,
        backend_session_id=uuid_from_msg(message.target_backend_session_id),
        execution_authorization_id=uuid_from_msg(message.execution_authorization_id),
        generated_ros_ns=time_from_msg(message.freshness.generated_stamp),
        max_transport_age_ns=duration_to_ns(message.freshness.max_transport_age),
        valid_for_ns=duration_to_ns(message.freshness.valid_for),
        received_ros_ns=received.received_ros_ns,
        received_steady_ns=received.received_steady_ns,
        payload=vehicle_values_from_msg(message.command),
        time_quality_valid=freshness_time_quality_valid(message.freshness),
        schema_version=schema_version_tuple(context),
    )
    return message, values


def work_candidate_values(received: ReceivedMessage) -> CandidateValues:
    message = received.message
    if not isinstance(message, CleaningCommandCandidate):
        raise TypeError("expected CleaningCommandCandidate")
    context = message.metadata.context
    return CandidateValues(
        source=context.source,
        priority=int(message.metadata.priority_class),
        producer_boot_id=uuid_from_msg(context.producer_boot_id),
        epoch=SessionEpoch(
            uuid_from_msg(context.run_id),
            uuid_from_msg(context.channel_session_id),
        ),
        sequence=int(context.sequence),
        command_id=uuid_from_msg(message.metadata.command_id),
        backend_session_id=uuid_from_msg(message.target_backend_session_id),
        execution_authorization_id=uuid_from_msg(message.execution_authorization_id),
        generated_ros_ns=time_from_msg(message.freshness.generated_stamp),
        max_transport_age_ns=duration_to_ns(message.freshness.max_transport_age),
        valid_for_ns=duration_to_ns(message.freshness.valid_for),
        received_ros_ns=received.received_ros_ns,
        received_steady_ns=received.received_steady_ns,
        payload=work_values_from_msg(message.command),
        time_quality_valid=freshness_time_quality_valid(message.freshness),
        test_id=context.test_id if context.has_test_id else "",
        schema_version=schema_version_tuple(context),
        controller_status_success=bool(message.controller_status.success),
    )


def vehicle_values_from_msg(message: VehicleMotionCommand) -> VehicleCommandValues:
    return VehicleCommandValues(
        valid_fields=int(message.valid_fields),
        longitudinal_mode=int(message.longitudinal_mode),
        target_speed_mps=float(message.target_speed_mps),
        target_acceleration_mps2=float(message.target_acceleration_mps2),
        acceleration_limit_mps2=float(message.acceleration_limit_mps2),
        deceleration_limit_mps2=float(message.deceleration_limit_mps2),
        front_wheel_angle_rad=float(message.front_wheel_angle_rad),
        front_wheel_angle_rate_limit_radps=float(message.front_wheel_angle_rate_limit_radps),
        gear=int(message.gear),
        stop_mode=int(message.stop_mode),
    )


def work_values_from_msg(message: CleaningCommand) -> WorkCommandValues:
    return WorkCommandValues(
        valid_fields=int(message.valid_fields),
        device_id=message.device_id,
        enable=bool(message.enable),
        mode=int(message.mode),
        brush_intensity=float(message.brush_intensity),
        suction_intensity=float(message.suction_intensity),
        spray_intensity=float(message.spray_intensity),
        stop_on_capacity_full=bool(message.stop_on_capacity_full),
        required_interlock_revision=int(message.required_interlock_revision),
    )


def motion_limits_from_msg(message: MotionLimits) -> MotionLimitValues:
    return MotionLimitValues(
        valid_fields=int(message.valid_fields),
        max_forward_speed_mps=float(message.max_forward_speed_mps),
        max_reverse_speed_mps=float(message.max_reverse_speed_mps),
        max_acceleration_mps2=float(message.max_acceleration_mps2),
        max_deceleration_mps2=float(message.max_deceleration_mps2),
        max_front_wheel_angle_rad=float(message.max_front_wheel_angle_rad),
        max_front_wheel_angle_rate_radps=float(message.max_front_wheel_angle_rate_radps),
    )


def work_limits_from_msg(message: WorkSafetyLimits) -> WorkLimitValues:
    return WorkLimitValues(
        decision=int(message.decision),
        work_enable=bool(message.work_enable),
        allowed_modes_mask=int(message.allowed_modes_mask),
        max_brush_intensity=float(message.max_brush_intensity),
        max_suction_intensity=float(message.max_suction_intensity),
        max_spray_intensity=float(message.max_spray_intensity),
        stop_on_capacity_full=bool(message.stop_on_capacity_full),
        limit_revision=int(message.limit_revision),
        max_vehicle_speed_mps=float(message.max_vehicle_speed_mps),
    )


def fill_motion_limits(target: MotionLimits, values: MotionLimitValues) -> None:
    target.valid_fields = values.valid_fields
    target.max_forward_speed_mps = values.max_forward_speed_mps
    target.max_reverse_speed_mps = values.max_reverse_speed_mps
    target.max_acceleration_mps2 = values.max_acceleration_mps2
    target.max_deceleration_mps2 = values.max_deceleration_mps2
    target.max_front_wheel_angle_rad = values.max_front_wheel_angle_rad
    target.max_front_wheel_angle_rate_radps = values.max_front_wheel_angle_rate_radps


def fill_work_limits(target: WorkSafetyLimits, values: WorkLimitValues) -> None:
    target.decision = values.decision
    target.work_enable = values.work_enable
    target.allowed_modes_mask = values.allowed_modes_mask
    target.max_vehicle_speed_mps = values.max_vehicle_speed_mps
    target.max_brush_intensity = values.max_brush_intensity
    target.max_suction_intensity = values.max_suction_intensity
    target.max_spray_intensity = values.max_spray_intensity
    target.stop_on_capacity_full = values.stop_on_capacity_full
    target.limit_revision = values.limit_revision


def fill_vehicle_command(target: VehicleMotionCommand, values: VehicleCommandValues) -> None:
    target.valid_fields = values.valid_fields
    target.longitudinal_mode = values.longitudinal_mode
    target.target_speed_mps = values.target_speed_mps
    target.target_acceleration_mps2 = values.target_acceleration_mps2
    target.acceleration_limit_mps2 = values.acceleration_limit_mps2
    target.deceleration_limit_mps2 = values.deceleration_limit_mps2
    target.front_wheel_angle_rad = values.front_wheel_angle_rad
    target.front_wheel_angle_rate_limit_radps = values.front_wheel_angle_rate_limit_radps
    target.gear = values.gear
    target.stop_mode = values.stop_mode


def fill_work_command(target: CleaningCommand, values: WorkCommandValues) -> None:
    target.valid_fields = values.valid_fields
    target.device_id = values.device_id
    target.enable = values.enable
    target.mode = values.mode
    target.brush_intensity = values.brush_intensity
    target.suction_intensity = values.suction_intensity
    target.spray_intensity = values.spray_intensity
    target.stop_on_capacity_full = values.stop_on_capacity_full
    target.has_target_id = False
    target.target_id.uuid = list(ZERO_UUID.bytes)
    target.required_interlock_revision = values.required_interlock_revision


def _lease_from_wire(
    name: str,
    wire,
    received: ReceivedMessage,
    *,
    status_success: bool,
    allowed_sources: tuple[str, ...] = (),
) -> LeaseEvidence:
    context = wire.context
    return LeaseEvidence(
        name=name,
        lease_id=uuid_from_msg(wire.lease_id),
        epoch=SessionEpoch(
            uuid_from_msg(context.run_id),
            uuid_from_msg(context.channel_session_id),
        ),
        producer_boot_id=uuid_from_msg(context.producer_boot_id),
        generated_ros_ns=time_from_msg(wire.freshness.generated_stamp),
        max_transport_age_ns=duration_to_ns(wire.freshness.max_transport_age),
        valid_for_ns=duration_to_ns(wire.freshness.valid_for),
        received_ros_ns=received.received_ros_ns,
        received_steady_ns=received.received_steady_ns,
        time_quality_valid=freshness_time_quality_valid(wire.freshness),
        status_success=status_success,
        revoked=bool(wire.revoked),
        allowed_sources=allowed_sources,
        schema_version=schema_version_tuple(context),
    )
