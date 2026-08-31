"""Final vehicle-command safety gate for P1.

Only this node publishes ``vehicle/command_authorized``.  It validates the
three independent leases and the selected command through the pure safety
rules, then copies the command with a new gate identity while preserving the
original freshness budget.
"""

from __future__ import annotations

import copy
import uuid

import rclpy
from dg202604_interfaces.msg import (
    AuthorizedVehicleCommand,
    ExecutionAuthorization,
    SelectedVehicleCommand,
    SafetyPermit,
    SystemReadiness,
    VehicleCapabilities,
    VehicleMotionCommand,
    VehicleState,
)

from ..core.backend import (
    MotionLimitValues,
    SessionEpoch,
    VehicleValidationConfig,
)
from ..core.identity_clock import ZERO_UUID
from ..core.safety import (
    ExplicitRearmGuard,
    SafetyDecision,
    SafetyDecisionCause,
    authorize_vehicle,
    tighten_motion_limits,
)
from .common import (
    set_context,
    set_freshness,
    set_result,
    spin_node_until_shutdown,
    stream_qos,
    time_to_msg,
    uuid_from_msg,
    uuid_to_msg,
)
from .p1_03_base import P103LifecycleNode
from .safety_ros import (
    EXECUTION_AUTHORIZATION_QOS,
    SAFETY_PERMIT_QOS,
    SYSTEM_READINESS_QOS,
    VEHICLE_AUTHORIZED_QOS,
    VEHICLE_SELECTED_QOS,
    VEHICLE_STATE_LATEST_QOS,
    ReceivedMessage,
    capture,
    execution_lease,
    fill_motion_limits,
    fill_vehicle_command,
    permit_evidence,
    readiness_lease,
    selected_vehicle_values,
)


def _forwarded_selection_timing_is_backend_owned(
    decision: SafetyDecision,
    selected_command_id: uuid.UUID,
    last_forward_key: tuple[uuid.UUID, uuid.UUID, uuid.UUID] | None,
) -> bool:
    """判断拒绝是否只是已转发命令在 gate 缓存中的自然老化。

    新 selected 仍必须在固定 20 ms 单跳窗口内通过。只有同一 selected
    已经成功下发后，后续 readiness/permit 等回调再次检查旧缓存时，才由
    backend 已建立的原始 TTL 负责到期停车，避免把一次正常老化误当成新的
    安全撤销并触发 rearm 锁存。
    """

    return bool(
        not decision.accepted
        and decision.cause == SafetyDecisionCause.COMMAND_TIMING
        and last_forward_key is not None
        and last_forward_key[0] == selected_command_id
    )


def _permit_semantics_changed(
    previous: ReceivedMessage | None,
    current: ReceivedMessage,
) -> bool:
    """判断许可是否改变了 gate 必须立即重新评估的安全语义。

    safety_monitor 会按固定周期续发相同 ALLOW。续租只更新 source stamp 和
    sequence，不应让 gate 在选中命令的单跳 20 ms 窗口之外反复评估旧缓存；
    decision、撤销、故障、租约身份或限速变化仍然立即触发保护路径。
    """

    if previous is None:
        return True
    old = previous.message
    new = current.message
    if not isinstance(old, SafetyPermit) or not isinstance(new, SafetyPermit):
        return True

    def _faults(message: SafetyPermit) -> tuple[tuple[str, int, bool, bool], ...]:
        return tuple(
            (
                str(item.fault_id),
                int(item.code.code),
                bool(item.active),
                bool(item.latched),
            )
            for item in message.latched_faults
        )

    def _limits(message: SafetyPermit) -> tuple[float, ...]:
        limits = message.motion_limits
        return (
            float(limits.max_forward_speed_mps),
            float(limits.max_reverse_speed_mps),
            float(limits.max_acceleration_mps2),
            float(limits.max_deceleration_mps2),
            float(limits.max_front_wheel_angle_rad),
            float(limits.max_front_wheel_angle_rate_radps),
            float(limits.valid_fields),
        )

    return bool(
        int(old.decision) != int(new.decision)
        or bool(old.lease.revoked) != bool(new.lease.revoked)
        or bool(old.lease.revoke_status.success)
        != bool(new.lease.revoke_status.success)
        or (
            str(old.lease.revoke_status.code.domain),
            int(old.lease.revoke_status.code.code),
            str(old.lease.revoke_status.detail),
        )
        != (
            str(new.lease.revoke_status.code.domain),
            int(new.lease.revoke_status.code.code),
            str(new.lease.revoke_status.detail),
        )
        or _faults(old) != _faults(new)
        or _limits(old) != _limits(new)
        or bytes(old.lease.lease_id.uuid) != bytes(new.lease.lease_id.uuid)
        or bytes(old.lease.context.run_id.uuid)
        != bytes(new.lease.context.run_id.uuid)
        or bytes(old.lease.context.channel_session_id.uuid)
        != bytes(new.lease.context.channel_session_id.uuid)
    )


class SafetyGateNode(P103LifecycleNode):
    """Admit selected vehicle commands only when every lease is valid."""

    def __init__(self) -> None:
        super().__init__("safety_gate")
        self._publisher = None
        # 领域订阅不能复用 rclpy.Node 的内部 ``_subscriptions`` 列表。
        # Node 依靠该列表把 DDS 实体交给 executor 调度。
        self._domain_subscriptions = []
        self._readiness: ReceivedMessage | None = None
        self._execution: ReceivedMessage | None = None
        self._permit: ReceivedMessage | None = None
        self._selected: ReceivedMessage | None = None
        self._vehicle_state: VehicleState | None = None
        self._backend_capabilities: VehicleCapabilities | None = None
        self._sequence = 0
        self._has_published_command = False
        self._has_published_motion = False
        self._last_forward_key: tuple[uuid.UUID, uuid.UUID, uuid.UUID] | None = None
        self._last_protective_stop_key: tuple[uuid.UUID, uuid.UUID, str] | None = None
        # 保护性 STOP 之后必须看到新的 execution lease，同一授权的
        # 普通候选命令不能在 permit 恢复时静默重新使能车辆。
        self._rearm_guard = ExplicitRearmGuard()
        self._limits = MotionLimitValues(63, 1.0, 0.5, 0.8, 1.5, 0.65, 1.0)
        self._config = VehicleValidationConfig(
            max_forward_speed_mps=1.0,
            max_reverse_speed_mps=0.5,
            max_acceleration_mps2=0.8,
            max_deceleration_mps2=1.5,
            max_front_wheel_angle_rad=0.65,
            max_front_wheel_angle_rate_radps=1.0,
            supported_gears=(
                VehicleMotionCommand.GEAR_NEUTRAL,
                VehicleMotionCommand.GEAR_DRIVE,
                VehicleMotionCommand.GEAR_REVERSE,
            ),
            supported_stop_modes=(
                VehicleMotionCommand.STOP_COAST,
                VehicleMotionCommand.STOP_HOLD,
                VehicleMotionCommand.STOP_CONTROLLED_BRAKE,
                VehicleMotionCommand.STOP_MAX_AVAILABLE_BRAKE,
            ),
        )

    def _configure_component(self) -> None:
        self._publisher = self.create_lifecycle_publisher(
            AuthorizedVehicleCommand,
            "vehicle/command_authorized",
            VEHICLE_AUTHORIZED_QOS,
        )
        self._domain_subscriptions = [
            self.create_subscription(
                SystemReadiness, "system/readiness", self._on_readiness,
                SYSTEM_READINESS_QOS,
            ),
            self.create_subscription(
                ExecutionAuthorization, "mission/execution_authorization", self._on_execution,
                EXECUTION_AUTHORIZATION_QOS,
            ),
            self.create_subscription(
                SafetyPermit, "safety/permit", self._on_permit, SAFETY_PERMIT_QOS
            ),
            self.create_subscription(
                SelectedVehicleCommand, "vehicle/command_selected", self._on_selected,
                VEHICLE_SELECTED_QOS,
            ),
            self.create_subscription(
                VehicleState,
                "vehicle/state",
                self._on_vehicle_state,
                VEHICLE_STATE_LATEST_QOS,
            ),
            self.create_subscription(
                VehicleCapabilities, "vehicle/capabilities", self._on_capabilities,
                stream_qos(depth=1),
            ),
        ]

    def _cleanup_component(self) -> None:
        for subscription in self._domain_subscriptions:
            self.destroy_subscription(subscription)
        self._domain_subscriptions = []
        if self._publisher is not None:
            self.destroy_publisher(self._publisher)
            self._publisher = None
        self._clear_inputs()

    def _before_activate(self) -> None:
        self._sequence = 0
        self._has_published_command = False
        self._has_published_motion = False
        self._last_forward_key = None
        self._last_protective_stop_key = None
        self._rearm_guard = ExplicitRearmGuard()
        self._clear_inputs()

    def _session_changed(self, epoch: SessionEpoch | None) -> None:
        self._clear_inputs()
        self._has_published_command = False
        self._has_published_motion = False
        self._last_forward_key = None
        self._last_protective_stop_key = None
        self._rearm_guard = ExplicitRearmGuard()

    def _clear_inputs(self) -> None:
        self._readiness = None
        self._execution = None
        self._permit = None
        self._selected = None
        self._vehicle_state = None
        self._backend_capabilities = None

    def _capture(self, message: object) -> ReceivedMessage:
        return capture(
            message,
            received_ros_ns=self.ros_now_ns,
            received_steady_ns=self.steady_now_ns,
        )

    def _on_readiness(self, message: SystemReadiness) -> None:
        self._readiness = self._capture(message)
        self._evaluate_and_publish()

    def _on_execution(self, message: ExecutionAuthorization) -> None:
        self._execution = self._capture(message)
        self._evaluate_and_publish()

    def _on_permit(self, message: SafetyPermit) -> None:
        current = self._capture(message)
        semantics_changed = _permit_semantics_changed(self._permit, current)
        self._permit = current
        if semantics_changed:
            self._evaluate_and_publish()

    def _on_selected(self, message: SelectedVehicleCommand) -> None:
        self._selected = self._capture(message)
        self._evaluate_and_publish()

    def _on_vehicle_state(self, message: VehicleState) -> None:
        self._vehicle_state = copy.deepcopy(message)

    def _on_capabilities(self, message: VehicleCapabilities) -> None:
        self._backend_capabilities = copy.deepcopy(message)
        # Capabilities are evidence of the active backend boundary.  They can
        # only tighten this node's reviewed P1 defaults; malformed or failed
        # capability snapshots leave the conservative defaults in place.
        if not message.status.success:
            return
        try:
            revision = int(message.metadata.revision)
            if revision <= 0:
                return
            self._limits = MotionLimitValues(
                valid_fields=self._limits.valid_fields,
                max_forward_speed_mps=min(self._limits.max_forward_speed_mps, float(message.max_forward_speed_mps)),
                max_reverse_speed_mps=min(self._limits.max_reverse_speed_mps, abs(float(message.min_reverse_speed_mps))),
                max_acceleration_mps2=min(self._limits.max_acceleration_mps2, float(message.max_acceleration_mps2)),
                max_deceleration_mps2=min(self._limits.max_deceleration_mps2, float(message.max_deceleration_mps2)),
                max_front_wheel_angle_rad=min(self._limits.max_front_wheel_angle_rad, abs(float(message.max_front_wheel_angle_rad))),
                max_front_wheel_angle_rate_radps=min(self._limits.max_front_wheel_angle_rate_radps, float(message.max_front_wheel_angle_rate_radps)),
            )
        except (TypeError, ValueError, OverflowError):
            return
        # A capability reduction must take effect even when no other input
        # arrives afterward. Re-run the gate against the buffered command.
        self._evaluate_and_publish()

    def _evaluate_and_publish(self) -> None:
        if not self._active or self._publisher is None or not self._publisher.is_activated:
            return
        if self.epoch is None or self._selected is None:
            return
        try:
            selected_wire, selected = selected_vehicle_values(self._selected)
            expected_backend = self._expected_backend_session(selected_wire)
            decision = authorize_vehicle(
                selected,
                expected_epoch=self.epoch,
                expected_backend_session_id=expected_backend,
                readiness_lease=readiness_lease(self._readiness),
                execution_lease=execution_lease(self._execution),
                permit=permit_evidence(self._permit),
                vehicle_limits=self._limits,
                vehicle_config=self._config,
                now_ros_ns=self.ros_now_ns,
                now_steady_ns=self.steady_now_ns,
            )
        except (TypeError, ValueError, OverflowError) as exc:
            self.get_logger().warning(f"vehicle gate conversion rejected: {exc}")
            return
        if _forwarded_selection_timing_is_backend_owned(
            decision,
            selected.command_id,
            self._last_forward_key,
        ):
            return
        if decision.accepted:
            execution = execution_lease(self._execution)
            permit = permit_evidence(self._permit)
            if execution is None or permit is None:
                return
            # STOP 始终允许穿过该门；运动命令必须看到新的 execution lease。
            # 这样安全停车不会因自身被 rearm 门挡住，同时同一授权的旧运动
            # 候选也不能在 permit 短暂恢复时静默重新激活车辆。
            rearm_allowed = (
                selected.payload.longitudinal_mode
                == VehicleMotionCommand.LONGITUDINAL_STOP
                or self._rearm_guard.permits(execution.lease_id)
            )
            if not rearm_allowed:
                self._publish_protective_stop_once(
                    selected_wire,
                    execution.lease_id,
                    permit.lease.lease_id,
                    "new execution authorization required after protective stop",
                )
                return
            forward_key = (
                selected.command_id,
                execution.lease_id,
                permit.lease.lease_id,
            )
            if forward_key == self._last_forward_key:
                return
            self._publish_authorized(selected_wire)
            self._last_forward_key = forward_key
            self._last_protective_stop_key = None
        elif self._has_published_command:
            # A previously admitted command must not remain active while a
            # permit or lease is revoked.  This is a fresh, independent stop
            # command; it is not a renewal of the selected command's TTL.
            execution = execution_lease(self._execution)
            permit = permit_evidence(self._permit)
            if execution is None or permit is None:
                return
            if self._has_published_motion:
                self._rearm_guard.inhibit(execution.lease_id)
            self._publish_protective_stop_once(
                selected_wire,
                execution.lease_id,
                permit.lease.lease_id,
                decision.detail,
            )

    def _publish_protective_stop_once(
        self,
        source: SelectedVehicleCommand,
        execution_lease_id: uuid.UUID,
        permit_lease_id: uuid.UUID,
        detail: str,
    ) -> None:
        """同一拒绝边界只发一条可关联 STOP，避免输入回调放大命令流。"""

        key = (
            execution_lease_id,
            permit_lease_id,
            detail,
        )
        if key == self._last_protective_stop_key:
            return
        if readiness_lease(self._readiness) is None:
            return
        self._publish_safe_stop(source, detail)
        self._last_protective_stop_key = key

    def _expected_backend_session(self, selected: SelectedVehicleCommand) -> uuid.UUID:
        if self._vehicle_state is not None:
            backend_id = uuid_from_msg(self._vehicle_state.backend_session_id)
            if backend_id != ZERO_UUID:
                return backend_id
        # The gate must bind to the currently observed backend session.  A
        # command's own target ID is not evidence of a live backend and cannot
        # bootstrap the execution boundary.
        return ZERO_UUID

    def _publish_authorized(self, source: SelectedVehicleCommand) -> None:
        execution = execution_lease(self._execution)
        readiness = readiness_lease(self._readiness)
        permit = permit_evidence(self._permit)
        if execution is None or readiness is None or permit is None:
            return
        self._sequence += 1
        message = AuthorizedVehicleCommand()
        epoch = self.epoch or SessionEpoch(ZERO_UUID, ZERO_UUID)
        set_context(
            message.metadata.context,
            run_id=epoch.run_id,
            producer_boot_id=self.producer_boot_id,
            channel_session_id=epoch.channel_session_id,
            sequence=self._sequence,
            source=self.get_name(),
        )
        message.metadata.command_id = uuid_to_msg(uuid.uuid4())
        message.metadata.has_mission_id = source.metadata.has_mission_id
        message.metadata.mission_id = copy.deepcopy(source.metadata.mission_id)
        message.metadata.has_task_id = source.metadata.has_task_id
        message.metadata.task_id = copy.deepcopy(source.metadata.task_id)
        message.metadata.priority_class = source.metadata.priority_class
        message.freshness = copy.deepcopy(source.freshness)
        message.origin_command_id = copy.deepcopy(source.origin_command_id)
        # 保留 arbiter 生成的 selected 命令身份，backend ACK 才能从最终授权
        # 命令反向关联到同一次 candidate -> selected 决策。
        message.selected_command_id = copy.deepcopy(source.metadata.command_id)
        message.target_backend_session_id = copy.deepcopy(source.target_backend_session_id)
        message.execution_authorization_id = uuid_to_msg(execution.lease_id)
        message.safety_permit_id = uuid_to_msg(permit.lease.lease_id)
        message.readiness_lease_id = uuid_to_msg(readiness.lease_id)
        fill_vehicle_command(message.command, selected_vehicle_values(self._selected)[1].payload)
        fill_motion_limits(
            message.applied_limits,
            tighten_motion_limits(self._limits, permit.motion_limits),
        )
        set_result(
            message.authorization_status,
            success=True,
            domain="COMMON",
            code=0,
            detail="vehicle command passed readiness, execution, and safety gates",
        )
        self._publisher.publish(message)
        self._has_published_command = True
        if source.command.longitudinal_mode != VehicleMotionCommand.LONGITUDINAL_STOP:
            self._has_published_motion = True

    def _publish_safe_stop(self, source: SelectedVehicleCommand, detail: str) -> None:
        execution = execution_lease(self._execution)
        readiness = readiness_lease(self._readiness)
        permit = permit_evidence(self._permit)
        if execution is None or readiness is None or permit is None:
            return
        self._sequence += 1
        message = AuthorizedVehicleCommand()
        epoch = self.epoch or SessionEpoch(ZERO_UUID, ZERO_UUID)
        set_context(
            message.metadata.context,
            run_id=epoch.run_id,
            producer_boot_id=self.producer_boot_id,
            channel_session_id=epoch.channel_session_id,
            sequence=self._sequence,
            source=self.get_name(),
        )
        message.metadata.command_id = uuid_to_msg(uuid.uuid4())
        message.metadata.has_mission_id = source.metadata.has_mission_id
        message.metadata.mission_id = copy.deepcopy(source.metadata.mission_id)
        message.metadata.has_task_id = source.metadata.has_task_id
        message.metadata.task_id = copy.deepcopy(source.metadata.task_id)
        message.metadata.priority_class = source.metadata.priority_class
        now_ros = self.ros_now_ns
        set_freshness(message.freshness, stamp_ns=now_ros, max_age_ms=70, valid_for_ms=100, sim_time=True)
        message.origin_command_id = copy.deepcopy(source.origin_command_id)
        message.selected_command_id = copy.deepcopy(source.metadata.command_id)
        message.target_backend_session_id = copy.deepcopy(source.target_backend_session_id)
        message.execution_authorization_id = uuid_to_msg(execution.lease_id)
        message.safety_permit_id = uuid_to_msg(permit.lease.lease_id)
        message.readiness_lease_id = uuid_to_msg(readiness.lease_id)
        message.command.valid_fields = (
            VehicleMotionCommand.VALID_LONGITUDINAL_MODE
            | VehicleMotionCommand.VALID_DECELERATION_LIMIT
            | VehicleMotionCommand.VALID_STOP_MODE
        )
        message.command.longitudinal_mode = VehicleMotionCommand.LONGITUDINAL_STOP
        message.command.target_speed_mps = 0.0
        message.command.target_acceleration_mps2 = 0.0
        message.command.acceleration_limit_mps2 = 0.0
        message.command.deceleration_limit_mps2 = self._limits.max_deceleration_mps2
        message.command.front_wheel_angle_rad = 0.0
        message.command.front_wheel_angle_rate_limit_radps = 1.0
        message.command.gear = VehicleMotionCommand.GEAR_NEUTRAL
        message.command.stop_mode = VehicleMotionCommand.STOP_MAX_AVAILABLE_BRAKE
        fill_motion_limits(message.applied_limits, self._limits)
        set_result(
            message.authorization_status,
            success=True,
            domain="SAFETY",
            code=1,
            detail=f"protective stop: {detail}",
        )
        self._publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    spin_node_until_shutdown(SafetyGateNode())


if __name__ == "__main__":
    main()
