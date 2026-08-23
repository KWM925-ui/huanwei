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
from ..core.safety import authorize_vehicle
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
    VEHICLE_STATE_QOS,
    ReceivedMessage,
    capture,
    execution_lease,
    fill_motion_limits,
    fill_vehicle_command,
    permit_evidence,
    readiness_lease,
    selected_vehicle_values,
)


class SafetyGateNode(P103LifecycleNode):
    """Admit selected vehicle commands only when every lease is valid."""

    def __init__(self) -> None:
        super().__init__("safety_gate")
        self._publisher = None
        self._subscriptions = []
        self._readiness: ReceivedMessage | None = None
        self._execution: ReceivedMessage | None = None
        self._permit: ReceivedMessage | None = None
        self._selected: ReceivedMessage | None = None
        self._vehicle_state: VehicleState | None = None
        self._backend_capabilities: VehicleCapabilities | None = None
        self._sequence = 0
        self._has_published_command = False
        self._last_forward_key: tuple[uuid.UUID, uuid.UUID, uuid.UUID] | None = None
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
        self._subscriptions = [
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
                VehicleState, "vehicle/state", self._on_vehicle_state, VEHICLE_STATE_QOS
            ),
            self.create_subscription(
                VehicleCapabilities, "vehicle/capabilities", self._on_capabilities,
                stream_qos(depth=1),
            ),
        ]

    def _cleanup_component(self) -> None:
        for subscription in self._subscriptions:
            self.destroy_subscription(subscription)
        self._subscriptions = []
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
        self._permit = self._capture(message)
        self._evaluate_and_publish()

    def _on_selected(self, message: SelectedVehicleCommand) -> None:
        self._selected = self._capture(message)
        self._evaluate_and_publish()

    def _on_vehicle_state(self, message: VehicleState) -> None:
        self._vehicle_state = copy.deepcopy(message)

    def _on_capabilities(self, message: VehicleCapabilities) -> None:
        self._backend_capabilities = copy.deepcopy(message)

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
        if decision.accepted:
            execution = execution_lease(self._execution)
            permit = permit_evidence(self._permit)
            if execution is None or permit is None:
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
        elif self._has_published_command:
            # A previously admitted command must not remain active while a
            # permit or lease is revoked.  This is a fresh, independent stop
            # command; it is not a renewal of the selected command's TTL.
            self._publish_safe_stop(selected_wire, decision.detail)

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
        message.target_backend_session_id = copy.deepcopy(source.target_backend_session_id)
        message.execution_authorization_id = uuid_to_msg(execution.lease_id)
        message.safety_permit_id = uuid_to_msg(permit.lease.lease_id)
        message.readiness_lease_id = uuid_to_msg(readiness.lease_id)
        fill_vehicle_command(message.command, selected_vehicle_values(self._selected)[1].payload)
        fill_motion_limits(message.applied_limits, self._limits)
        set_result(
            message.authorization_status,
            success=True,
            domain="COMMON",
            code=0,
            detail="vehicle command passed readiness, execution, and safety gates",
        )
        self._publisher.publish(message)
        self._has_published_command = False
        self._last_forward_key = None
        self._has_published_command = True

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
        message.command.deceleration_limit_mps2 = 1.5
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
