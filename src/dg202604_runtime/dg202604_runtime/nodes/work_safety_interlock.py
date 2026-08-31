"""Final cleaning-device safety interlock for P1."""

from __future__ import annotations

import copy
import uuid

import rclpy
from dg202604_interfaces.msg import (
    AuthorizedCleaningCommand,
    CleaningCommand,
    CleaningCommandCandidate,
    ExecutionAuthorization,
    SafetyPermit,
    SystemReadiness,
    WorkDeviceCapabilities,
    WorkDeviceState,
)

from ..core.backend import SessionEpoch, WorkCommandValues, WorkLimitValues, WorkValidationConfig
from ..core.identity_clock import ZERO_UUID
from ..core.safety import authorize_work
from .common import (
    set_context,
    set_freshness,
    set_result,
    spin_node_until_shutdown,
    stream_qos,
    uuid_from_msg,
    uuid_to_msg,
)
from .p1_03_base import P103LifecycleNode
from .safety_ros import (
    EXECUTION_AUTHORIZATION_QOS,
    SAFETY_PERMIT_QOS,
    SYSTEM_READINESS_QOS,
    WORK_AUTHORIZED_QOS,
    WORK_CANDIDATE_QOS,
    WORK_STATE_LATEST_QOS,
    ReceivedMessage,
    capture,
    execution_lease,
    fill_work_command,
    permit_evidence,
    readiness_lease,
    work_candidate_values,
)


class WorkSafetyInterlockNode(P103LifecycleNode):
    """Admit only bounded, fresh work commands from the registered coordinator."""

    def __init__(self) -> None:
        super().__init__("work_safety_interlock")
        self._publisher = None
        # 领域订阅不能复用 rclpy.Node 的内部 ``_subscriptions`` 列表。
        # Node 依靠该列表把 DDS 实体交给 executor 调度。
        self._domain_subscriptions = []
        self._readiness: ReceivedMessage | None = None
        self._execution: ReceivedMessage | None = None
        self._permit: ReceivedMessage | None = None
        self._candidate: ReceivedMessage | None = None
        self._work_state: WorkDeviceState | None = None
        self._capabilities: WorkDeviceCapabilities | None = None
        self._sequence = 0
        self._has_published_command = False
        self._last_forward_key: tuple[uuid.UUID, uuid.UUID, uuid.UUID] | None = None
        self._limits = WorkLimitValues(2, False, 0, 1.0, 0.0, 0.0, True, 1)
        self._config = WorkValidationConfig(
            device_id="sim_cleaner",
            supported_modes=(CleaningCommand.MODE_OFF, CleaningCommand.MODE_SWEEP),
            supported_command_fields=(
                CleaningCommand.VALID_ENABLE
                | CleaningCommand.VALID_MODE
                | CleaningCommand.VALID_BRUSH_INTENSITY
                | CleaningCommand.VALID_STOP_ON_CAPACITY_FULL
            ),
            max_brush_intensity=1.0,
            max_suction_intensity=0.0,
            max_spray_intensity=0.0,
        )

    def _configure_component(self) -> None:
        self._publisher = self.create_lifecycle_publisher(
            AuthorizedCleaningCommand,
            "work/cleaning_command_authorized",
            WORK_AUTHORIZED_QOS,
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
                CleaningCommandCandidate, "work/cleaning_command_candidate", self._on_candidate,
                WORK_CANDIDATE_QOS,
            ),
            self.create_subscription(
                WorkDeviceState,
                "work/state",
                self._on_work_state,
                WORK_STATE_LATEST_QOS,
            ),
            self.create_subscription(
                WorkDeviceCapabilities, "work/capabilities", self._on_capabilities,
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
        self._last_forward_key = None
        self._clear_inputs()

    def _session_changed(self, epoch: SessionEpoch | None) -> None:
        self._clear_inputs()
        self._has_published_command = False
        self._last_forward_key = None

    def _clear_inputs(self) -> None:
        self._readiness = None
        self._execution = None
        self._permit = None
        self._candidate = None
        self._work_state = None
        self._capabilities = None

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
        self._permit = self._capture(message)
        self._evaluate_and_publish()

    def _on_candidate(self, message: CleaningCommandCandidate) -> None:
        self._candidate = self._capture(message)
        self._evaluate_and_publish()

    def _on_work_state(self, message: WorkDeviceState) -> None:
        self._work_state = copy.deepcopy(message)

    def _on_capabilities(self, message: WorkDeviceCapabilities) -> None:
        self._capabilities = copy.deepcopy(message)
        if not message.status.success or message.device_id != self._config.device_id:
            return
        try:
            supported_modes = tuple(int(mode) for mode in message.supported_modes)
            supported_fields = int(message.supported_command_fields)
            self._config = WorkValidationConfig(
                device_id=message.device_id,
                supported_modes=supported_modes,
                supported_command_fields=supported_fields,
                max_brush_intensity=min(self._config.max_brush_intensity, float(message.max_brush_intensity)),
                max_suction_intensity=min(self._config.max_suction_intensity, float(message.max_suction_intensity)),
                max_spray_intensity=min(self._config.max_spray_intensity, float(message.max_spray_intensity)),
            )
            self._limits = WorkLimitValues(
                decision=2,
                work_enable=True,
                allowed_modes_mask=sum(1 << mode for mode in supported_modes),
                max_brush_intensity=self._config.max_brush_intensity,
                max_suction_intensity=self._config.max_suction_intensity,
                max_spray_intensity=self._config.max_spray_intensity,
                stop_on_capacity_full=True,
                limit_revision=max(1, int(message.metadata.revision)),
            )
        except (TypeError, ValueError, OverflowError):
            return
        # Re-check a buffered candidate immediately after the backend
        # capability boundary changes; do not wait for a new command sample.
        self._evaluate_and_publish()

    def _evaluate_and_publish(self) -> None:
        if not self._active or self._publisher is None or not self._publisher.is_activated:
            return
        if self.epoch is None or self._candidate is None:
            return
        try:
            candidate_values = work_candidate_values(self._candidate)
            expected_backend = self._expected_backend_session()
            decision = authorize_work(
                candidate_values,
                expected_epoch=self.epoch,
                expected_backend_session_id=expected_backend,
                readiness_lease=readiness_lease(self._readiness),
                execution_lease=execution_lease(self._execution),
                permit=permit_evidence(self._permit),
                work_limits=self._limits,
                work_config=self._config,
                now_ros_ns=self.ros_now_ns,
                now_steady_ns=self.steady_now_ns,
            )
        except (TypeError, ValueError, OverflowError) as exc:
            self.get_logger().warning(f"work interlock conversion rejected: {exc}")
            return
        if decision.accepted:
            execution = execution_lease(self._execution)
            permit = permit_evidence(self._permit)
            if execution is None or permit is None:
                return
            forward_key = (
                candidate_values.command_id,
                execution.lease_id,
                permit.lease.lease_id,
            )
            if forward_key == self._last_forward_key:
                return
            self._publish_authorized(self._candidate, candidate_values)
            self._last_forward_key = forward_key
        elif self._has_published_command:
            self._publish_safe_off(self._candidate, decision.detail)

    def _expected_backend_session(self) -> uuid.UUID:
        if self._work_state is None:
            return ZERO_UUID
        return uuid_from_msg(self._work_state.backend_session_id)

    def _publish_authorized(self, received: ReceivedMessage, values) -> None:
        message_source = received.message
        execution = execution_lease(self._execution)
        readiness = readiness_lease(self._readiness)
        permit = permit_evidence(self._permit)
        if execution is None or readiness is None or permit is None:
            return
        self._sequence += 1
        message = AuthorizedCleaningCommand()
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
        message.metadata.has_mission_id = message_source.metadata.has_mission_id
        message.metadata.mission_id = copy.deepcopy(message_source.metadata.mission_id)
        message.metadata.has_task_id = message_source.metadata.has_task_id
        message.metadata.task_id = copy.deepcopy(message_source.metadata.task_id)
        message.metadata.priority_class = message_source.metadata.priority_class
        message.freshness = copy.deepcopy(message_source.freshness)
        message.origin_command_id = copy.deepcopy(message_source.metadata.command_id)
        message.target_backend_session_id = copy.deepcopy(message_source.target_backend_session_id)
        message.execution_authorization_id = uuid_to_msg(execution.lease_id)
        message.safety_permit_id = uuid_to_msg(permit.lease.lease_id)
        message.readiness_lease_id = uuid_to_msg(readiness.lease_id)
        fill_work_command(message.command, values.payload)
        message.applied_limits.decision = permit.work_limits.decision
        message.applied_limits.work_enable = permit.work_limits.work_enable
        message.applied_limits.allowed_modes_mask = permit.work_limits.allowed_modes_mask
        message.applied_limits.max_vehicle_speed_mps = permit.work_limits.max_vehicle_speed_mps
        message.applied_limits.max_brush_intensity = permit.work_limits.max_brush_intensity
        message.applied_limits.max_suction_intensity = permit.work_limits.max_suction_intensity
        message.applied_limits.max_spray_intensity = permit.work_limits.max_spray_intensity
        message.applied_limits.stop_on_capacity_full = permit.work_limits.stop_on_capacity_full
        message.applied_limits.limit_revision = permit.work_limits.limit_revision
        set_result(
            message.authorization_status,
            success=True,
            domain="COMMON",
            code=0,
            detail="work command passed readiness, execution, and safety interlocks",
        )
        self._publisher.publish(message)
        self._has_published_command = True

    def _publish_safe_off(self, received: ReceivedMessage, detail: str) -> None:
        execution = execution_lease(self._execution)
        readiness = readiness_lease(self._readiness)
        permit = permit_evidence(self._permit)
        if execution is None or readiness is None or permit is None:
            return
        source = received.message
        self._sequence += 1
        message = AuthorizedCleaningCommand()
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
        set_freshness(message.freshness, stamp_ns=self.ros_now_ns, max_age_ms=150,
                      valid_for_ms=300, sim_time=True)
        message.origin_command_id = copy.deepcopy(source.metadata.command_id)
        message.target_backend_session_id = copy.deepcopy(source.target_backend_session_id)
        message.execution_authorization_id = uuid_to_msg(execution.lease_id)
        message.safety_permit_id = uuid_to_msg(permit.lease.lease_id)
        message.readiness_lease_id = uuid_to_msg(readiness.lease_id)
        message.command.valid_fields = (
            CleaningCommand.VALID_ENABLE
            | CleaningCommand.VALID_MODE
            | CleaningCommand.VALID_BRUSH_INTENSITY
            | CleaningCommand.VALID_STOP_ON_CAPACITY_FULL
        )
        message.command.device_id = self._config.device_id
        message.command.enable = False
        message.command.mode = CleaningCommand.MODE_OFF
        message.command.brush_intensity = 0.0
        message.command.suction_intensity = 0.0
        message.command.spray_intensity = 0.0
        message.command.stop_on_capacity_full = True
        message.command.required_interlock_revision = permit.work_limits.limit_revision
        message.applied_limits.decision = permit.work_limits.decision
        message.applied_limits.work_enable = permit.work_limits.work_enable
        message.applied_limits.allowed_modes_mask = permit.work_limits.allowed_modes_mask
        message.applied_limits.max_vehicle_speed_mps = permit.work_limits.max_vehicle_speed_mps
        message.applied_limits.max_brush_intensity = permit.work_limits.max_brush_intensity
        message.applied_limits.max_suction_intensity = permit.work_limits.max_suction_intensity
        message.applied_limits.max_spray_intensity = permit.work_limits.max_spray_intensity
        message.applied_limits.stop_on_capacity_full = permit.work_limits.stop_on_capacity_full
        message.applied_limits.limit_revision = permit.work_limits.limit_revision
        set_result(
            message.authorization_status,
            success=True,
            domain="SAFETY",
            code=4,
            detail=f"protective work-off: {detail}",
        )
        self._publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    spin_node_until_shutdown(WorkSafetyInterlockNode())


if __name__ == "__main__":
    main()
