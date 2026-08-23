"""Minimal P1 vehicle and cleaning-device backend Lifecycle nodes.

The two nodes deliberately implement only the contract boundary:

* accept one fresh ``Authorized*Command`` stream;
* bind every command to the current run/channel/backend session;
* expose capabilities, actual state, and ACK as three separate outputs; and
* expire the local command with a steady-clock timer.

There is no navigation, Gazebo dynamics, CAN protocol, or cleaning-success
logic here.  Those are later adapters behind the same messages.  Keeping this
file small and contract-focused prevents a simulation shortcut from becoming
an accidental real-vehicle assumption.
"""

from __future__ import annotations

import uuid
from pathlib import Path

import rclpy
from builtin_interfaces.msg import Duration
from dg202604_interfaces.msg import (
    AuthorizedCleaningCommand,
    AuthorizedVehicleCommand,
    CapabilityMetadata,
    CapabilityRef,
    CommandMetadata,
    FreshnessMetadata,
    MotionLimits,
    ResultStatus,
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
from lifecycle_msgs.msg import State
from rclpy.clock import Clock, ClockType
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rclpy.duration import Duration as RclpyDuration

from ..core.backend import (
    BackendCommandGate,
    CommandDecision,
    CommandEnvelope,
    DecisionKind,
    MotionLimitValues,
    SessionEpoch,
    ValidationResult,
    VehicleCommandValues,
    VehicleValidationConfig,
    WorkCommandValues,
    WorkLimitValues,
    WorkValidationConfig,
    validate_vehicle_command,
    validate_work_command,
)
from ..core.identity_clock import ZERO_UUID
from ..core.profile import ProfileConfig, ProfileError
from .common import (
    package_profile_paths,
    set_context,
    set_freshness,
    set_result,
    spin_node_until_shutdown,
    time_to_msg,
    uuid_from_msg,
    uuid_to_msg,
    zero_duration,
)


def _topic_qos(
    *,
    depth: int,
    deadline_ms: int = 0,
    lifespan_ms: int = 0,
    durability: QoSDurabilityPolicy = QoSDurabilityPolicy.VOLATILE,
) -> QoSProfile:
    """Build the finite, volatile QoS required by P1 command/state streams."""
    return QoSProfile(
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=durability,
        deadline=RclpyDuration(nanoseconds=deadline_ms * 1_000_000),
        lifespan=RclpyDuration(nanoseconds=lifespan_ms * 1_000_000),
    )


def _duration_ns(value: Duration) -> int:
    return int(value.sec) * 1_000_000_000 + int(value.nanosec)


def _now_ns(clock: Clock) -> int:
    return clock.now().nanoseconds


def _nonzero(value: uuid.UUID) -> bool:
    return isinstance(value, uuid.UUID) and value != ZERO_UUID


def _epoch_from_session(message: TransportSessionState) -> SessionEpoch | None:
    if message.state != TransportSessionState.READY:
        return None
    run_id = uuid_from_msg(message.context.run_id)
    channel_session_id = uuid_from_msg(message.context.channel_session_id)
    if not _nonzero(run_id) or not _nonzero(channel_session_id):
        return None
    return SessionEpoch(run_id, channel_session_id)


def _time_quality_is_valid(freshness: FreshnessMetadata) -> bool:
    return bool(
        freshness.generated_stamp.sec > 0 or freshness.generated_stamp.nanosec > 0
    ) and bool(
        freshness.time_quality.source_stamp_valid
        and freshness.time_quality.sync_state == TimeQuality.SYNC_SYNCED
    )


def _command_envelope(
    *,
    metadata: CommandMetadata,
    freshness: FreshnessMetadata,
    target_backend_session_id: uuid.UUID,
    extra_ids: tuple[uuid.UUID, ...],
) -> CommandEnvelope:
    context = metadata.context
    return CommandEnvelope(
        schema_version=(
            int(context.schema_version.major),
            int(context.schema_version.minor),
            int(context.schema_version.patch),
        ),
        run_id=uuid_from_msg(context.run_id),
        producer_boot_id=uuid_from_msg(context.producer_boot_id),
        channel_session_id=uuid_from_msg(context.channel_session_id),
        sequence=int(context.sequence),
        source=context.source,
        command_id=uuid_from_msg(metadata.command_id),
        target_backend_session_id=target_backend_session_id,
        critical_authorization_ids=extra_ids,
        generated_ros_ns=_duration_or_time_ns(freshness.generated_stamp),
        max_transport_age_ns=_duration_ns(freshness.max_transport_age),
        valid_for_ns=_duration_ns(freshness.valid_for),
        time_quality_valid=_time_quality_is_valid(freshness),
        authorization_succeeded=False,
    )


def _duration_or_time_ns(value) -> int:
    return int(value.sec) * 1_000_000_000 + int(value.nanosec)


def _with_authorization(envelope: CommandEnvelope, status: ResultStatus) -> CommandEnvelope:
    return CommandEnvelope(
        schema_version=envelope.schema_version,
        run_id=envelope.run_id,
        producer_boot_id=envelope.producer_boot_id,
        channel_session_id=envelope.channel_session_id,
        sequence=envelope.sequence,
        source=envelope.source,
        command_id=envelope.command_id,
        target_backend_session_id=envelope.target_backend_session_id,
        critical_authorization_ids=envelope.critical_authorization_ids,
        generated_ros_ns=envelope.generated_ros_ns,
        max_transport_age_ns=envelope.max_transport_age_ns,
        valid_for_ns=envelope.valid_for_ns,
        time_quality_valid=envelope.time_quality_valid,
        authorization_succeeded=bool(status.success),
    )


def _decision_rejected(domain: str, code: int, detail: str) -> CommandDecision:
    return CommandDecision(DecisionKind.REJECTED, domain, code, detail)


class BackendLifecycleNode(LifecycleNode):
    """Shared lifecycle/session plumbing; device semantics stay in subclasses."""

    def __init__(self, node_name: str) -> None:
        super().__init__(node_name, enable_communication_interface=True)
        _, profile_path, lock_path = package_profile_paths()
        self.declare_parameter("profile_path", str(profile_path))
        self.declare_parameter("profile_lock_path", str(lock_path))
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)
        self._profile: ProfileConfig | None = None
        self._profile_error: str | None = None
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._producer_boot_id = uuid.uuid4()
        self._backend_instance_id = uuid.uuid4()
        self._backend_session_id = ZERO_UUID
        self._system_session: SessionEpoch | None = None
        self._session_subscription = None
        self._timer = None
        self._active = False
        self._state_sequence = 0
        self._ack_sequence = 0

    @property
    def profile(self) -> ProfileConfig | None:
        return self._profile

    @property
    def system_session(self) -> SessionEpoch | None:
        return self._system_session

    @property
    def backend_session_id(self) -> uuid.UUID:
        return self._backend_session_id

    @property
    def backend_instance_id(self) -> uuid.UUID:
        return self._backend_instance_id

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        """Load the hash-locked profile before any executable output exists."""
        try:
            if self.get_parameter("use_sim_time").value is not True:
                raise ProfileError("P1 backend requires use_sim_time=true")
            self._profile = ProfileConfig.load(
                package_profile_paths()[0],
                Path(self.get_parameter("profile_path").value),
                Path(self.get_parameter("profile_lock_path").value),
            )
            self._session_subscription = self.create_subscription(
                TransportSessionState,
                "transport/session_state",
                self._on_session,
                _topic_qos(depth=1, deadline_ms=200, lifespan_ms=100),
            )
            self._timer = self.create_timer(0.02, self._tick, clock=self._steady_clock)
            self._configure_backend()
            return super().on_configure(state)
        except (ProfileError, ValueError, RuntimeError) as exc:
            self.get_logger().error(f"{self.get_name()} configuration rejected: {exc}")
            self._profile_error = str(exc)
            return TransitionCallbackReturn.FAILURE

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        """Allocate a new backend session on every activation."""
        if self._profile is None:
            return TransitionCallbackReturn.FAILURE
        self._backend_session_id = uuid.uuid4()
        self._state_sequence = 0
        self._ack_sequence = 0
        self._active = False
        self._activate_backend()
        result = super().on_activate(state)
        if result == TransitionCallbackReturn.SUCCESS:
            self._active = True
            self._publish_capabilities()
            self._publish_state()
        return result

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        """Make the local executor safe before lifecycle publishers stop."""
        if self._active:
            self._force_safe("backend lifecycle deactivated")
            self._publish_state()
        result = super().on_deactivate(state)
        self._active = False
        self._deactivate_backend()
        return result

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        self._active = False
        self._system_session = None
        if self._timer is not None:
            self.destroy_timer(self._timer)
            self._timer = None
        if self._session_subscription is not None:
            self.destroy_subscription(self._session_subscription)
            self._session_subscription = None
        self._cleanup_backend()
        self._profile = None
        self._backend_session_id = ZERO_UUID
        return super().on_cleanup(state)

    def _on_session(self, message: TransportSessionState) -> None:
        new_epoch = _epoch_from_session(message)
        if new_epoch == self._system_session:
            return
        self._system_session = new_epoch
        if self._gate_is_ready():
            if new_epoch is None:
                self._unbind_command_gate()
                self._force_safe("system session closed")
            else:
                self._bind_command_gate(new_epoch)
                # A new channel is a new command correlation epoch.  Existing
                # motion/work must not survive it, even if its TTL remains.
                self._force_safe("system channel session rotated")
            if self._active:
                self._publish_capabilities()
                self._publish_state()

    def _tick(self) -> None:
        if self._active:
            self._tick_backend(_now_ns(self._steady_clock))

    def _gate_is_ready(self) -> bool:
        return hasattr(self, "_gate")

    # Subclasses implement the following narrow hooks.
    def _configure_backend(self) -> None:
        raise NotImplementedError

    def _activate_backend(self) -> None:
        raise NotImplementedError

    def _deactivate_backend(self) -> None:
        raise NotImplementedError

    def _cleanup_backend(self) -> None:
        raise NotImplementedError

    def _bind_command_gate(self, epoch: SessionEpoch) -> None:
        raise NotImplementedError

    def _unbind_command_gate(self) -> None:
        raise NotImplementedError

    def _tick_backend(self, now_steady_ns: int) -> None:
        raise NotImplementedError

    def _force_safe(self, reason: str) -> None:
        raise NotImplementedError

    def _publish_capabilities(self) -> None:
        raise NotImplementedError

    def _publish_state(self) -> None:
        raise NotImplementedError

    def _next_context(self, target) -> None:
        self._state_sequence += 1
        epoch = self._system_session or SessionEpoch(ZERO_UUID, ZERO_UUID)
        set_context(
            target,
            run_id=epoch.run_id,
            producer_boot_id=self._producer_boot_id,
            channel_session_id=epoch.channel_session_id,
            sequence=self._state_sequence,
            source=self.get_name(),
        )

    def _next_ack_context(self, target) -> None:
        self._ack_sequence += 1
        epoch = self._system_session or SessionEpoch(ZERO_UUID, ZERO_UUID)
        set_context(
            target,
            run_id=epoch.run_id,
            producer_boot_id=self._producer_boot_id,
            channel_session_id=epoch.channel_session_id,
            sequence=self._ack_sequence,
            source=self.get_name(),
        )


class SimVehicleBackend(BackendLifecycleNode):
    """Contract-level simulated vehicle executor; it is not Gazebo dynamics."""

    def __init__(self) -> None:
        super().__init__("sim_vehicle_backend")
        self._command_subscription = None
        self._state_publisher = None
        self._ack_publisher = None
        self._capability_publisher = None
        self._gate: BackendCommandGate | None = None
        self._config = VehicleValidationConfig(
            max_forward_speed_mps=1.0,
            max_reverse_speed_mps=0.5,
            max_acceleration_mps2=0.8,
            max_deceleration_mps2=1.5,
            max_front_wheel_angle_rad=0.65,
            max_front_wheel_angle_rate_radps=1.0,
            supported_gears=(VehicleMotionCommand.GEAR_NEUTRAL, VehicleMotionCommand.GEAR_DRIVE, VehicleMotionCommand.GEAR_REVERSE),
            supported_stop_modes=(
                VehicleMotionCommand.STOP_COAST,
                VehicleMotionCommand.STOP_HOLD,
                VehicleMotionCommand.STOP_CONTROLLED_BRAKE,
                VehicleMotionCommand.STOP_MAX_AVAILABLE_BRAKE,
            ),
        )
        self._limits = MotionLimitValues(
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
        self._speed_mps = 0.0
        self._acceleration_mps2 = 0.0
        self._front_wheel_angle_rad = 0.0
        self._gear = VehicleMotionCommand.GEAR_NEUTRAL
        self._motion_mode = VehicleState.MODE_DISABLED
        self._stopped = True
        self._last_accepted_id = ZERO_UUID
        self._last_applied_id = ZERO_UUID
        self._active_message: AuthorizedVehicleCommand | None = None
        self._command_deadline_ns: int | None = None
        self._status = (True, "COMMON", 0, "backend disabled")
        self._last_state_publish_ns = 0

    def _configure_backend(self) -> None:
        self._state_publisher = self.create_lifecycle_publisher(
            VehicleState,
            "vehicle/state",
            _topic_qos(depth=5, deadline_ms=60, lifespan_ms=50),
        )
        self._ack_publisher = self.create_lifecycle_publisher(
            VehicleCommandAck,
            "vehicle/command_ack",
            _topic_qos(depth=20),
        )
        self._capability_publisher = self.create_lifecycle_publisher(
            VehicleCapabilities,
            "vehicle/capabilities",
            _topic_qos(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL),
        )
        self._command_subscription = self.create_subscription(
            AuthorizedVehicleCommand,
            "vehicle/command_authorized",
            self._on_command,
            _topic_qos(depth=1, deadline_ms=40, lifespan_ms=50),
        )
        self._gate = BackendCommandGate(
            backend_session_id=uuid.uuid4(),
            expected_source="safety_gate",
            max_origin_age_ns=120_000_000,
            valid_for_cap_ns=100_000_000,
        )

    def _activate_backend(self) -> None:
        self._gate = BackendCommandGate(
            backend_session_id=self._backend_session_id,
            expected_source="safety_gate",
            max_origin_age_ns=120_000_000,
            valid_for_cap_ns=100_000_000,
        )
        if self._system_session is not None:
            self._gate.bind_session(self._system_session)
        self._speed_mps = 0.0
        self._acceleration_mps2 = 0.0
        self._front_wheel_angle_rad = 0.0
        self._gear = VehicleMotionCommand.GEAR_NEUTRAL
        self._motion_mode = VehicleState.MODE_DISABLED
        self._stopped = True
        self._active_message = None
        self._command_deadline_ns = None
        self._status = (True, "COMMON", 0, "backend active; waiting for authorized command")

    def _deactivate_backend(self) -> None:
        self._unbind_command_gate()
        self._active_message = None
        self._command_deadline_ns = None

    def _cleanup_backend(self) -> None:
        for item in (self._command_subscription, self._state_publisher, self._ack_publisher, self._capability_publisher):
            if item is not None:
                try:
                    if hasattr(item, "destroy"):
                        item.destroy()
                except Exception:  # noqa: BLE001 - cleanup must remain best effort
                    pass
        self._command_subscription = None
        self._state_publisher = None
        self._ack_publisher = None
        self._capability_publisher = None
        self._gate = None

    def _bind_command_gate(self, epoch: SessionEpoch) -> None:
        if self._gate is not None:
            self._gate.bind_session(epoch)

    def _unbind_command_gate(self) -> None:
        if self._gate is not None:
            self._gate.unbind_session()

    def _on_command(self, message: AuthorizedVehicleCommand) -> None:
        if not self._active or self._gate is None:
            return
        command_id = uuid_from_msg(message.metadata.command_id)
        origin_id = uuid_from_msg(message.origin_command_id)
        target_backend = uuid_from_msg(message.target_backend_session_id)
        envelope = _command_envelope(
            metadata=message.metadata,
            freshness=message.freshness,
            target_backend_session_id=target_backend,
            extra_ids=(
                command_id,
                origin_id,
                uuid_from_msg(message.execution_authorization_id),
                uuid_from_msg(message.safety_permit_id),
                uuid_from_msg(message.readiness_lease_id),
            ),
        )
        envelope = _with_authorization(envelope, message.authorization_status)
        decision = self._gate.evaluate(
            envelope,
            now_ros_ns=self.get_clock().now().nanoseconds,
            now_steady_ns=_now_ns(self._steady_clock),
        )
        validation: ValidationResult | None = None
        if decision.accepted:
            validation = validate_vehicle_command(
                VehicleCommandValues(
                    valid_fields=message.command.valid_fields,
                    longitudinal_mode=message.command.longitudinal_mode,
                    target_speed_mps=message.command.target_speed_mps,
                    target_acceleration_mps2=message.command.target_acceleration_mps2,
                    acceleration_limit_mps2=message.command.acceleration_limit_mps2,
                    deceleration_limit_mps2=message.command.deceleration_limit_mps2,
                    front_wheel_angle_rad=message.command.front_wheel_angle_rad,
                    front_wheel_angle_rate_limit_radps=message.command.front_wheel_angle_rate_limit_radps,
                    gear=message.command.gear,
                    stop_mode=message.command.stop_mode,
                ),
                self._limits,
                self._config,
            )
            if not validation.valid:
                decision = _decision_rejected(validation.domain, validation.code, validation.detail)
        if decision.accepted:
            self._apply_command(message, decision)
            self._publish_ack(message, VehicleCommandAck.APPLIED, decision)
        else:
            ack_status = {
                DecisionKind.EXPIRED: VehicleCommandAck.EXPIRED,
                DecisionKind.SUPERSEDED: VehicleCommandAck.SUPERSEDED,
            }.get(decision.kind, VehicleCommandAck.REJECTED)
            self._publish_ack(message, ack_status, decision)

    def _apply_command(self, message: AuthorizedVehicleCommand, decision: CommandDecision) -> None:
        command = message.command
        self._active_message = message
        self._command_deadline_ns = decision.expires_at_steady_ns
        self._last_accepted_id = uuid_from_msg(message.metadata.command_id)
        self._last_applied_id = self._last_accepted_id
        self._front_wheel_angle_rad = (
            command.front_wheel_angle_rad
            if command.valid_fields & VehicleMotionCommand.VALID_FRONT_WHEEL_ANGLE
            else 0.0
        )
        if command.longitudinal_mode == VehicleMotionCommand.LONGITUDINAL_STOP:
            self._speed_mps = 0.0
            self._acceleration_mps2 = 0.0
            self._stopped = True
            self._motion_mode = VehicleState.MODE_AUTONOMOUS
        else:
            self._speed_mps = command.target_speed_mps
            self._acceleration_mps2 = 0.0
            self._stopped = command.target_speed_mps == 0.0
            self._motion_mode = VehicleState.MODE_AUTONOMOUS
        if command.valid_fields & VehicleMotionCommand.VALID_GEAR:
            self._gear = command.gear
        self._status = (True, "COMMON", 0, "authorized command applied to minimal simulator")
        self._publish_state()

    def _tick_backend(self, now_steady_ns: int) -> None:
        if self._command_deadline_ns is not None and now_steady_ns >= self._command_deadline_ns:
            message = self._active_message
            self._force_safe("authorized vehicle command expired")
            if message is not None:
                self._publish_ack(
                    message,
                    VehicleCommandAck.EXPIRED,
                    CommandDecision(DecisionKind.EXPIRED, "BACKEND", 3, "authorized command expired"),
                )
            self._publish_state()
        elif now_steady_ns - self._last_state_publish_ns >= 20_000_000:
            self._publish_state()

    def _force_safe(self, reason: str) -> None:
        self._speed_mps = 0.0
        self._acceleration_mps2 = 0.0
        self._front_wheel_angle_rad = 0.0
        self._gear = VehicleMotionCommand.GEAR_NEUTRAL
        self._motion_mode = VehicleState.MODE_DISABLED
        self._stopped = True
        self._active_message = None
        self._command_deadline_ns = None
        self._status = (False, "BACKEND", 3, reason)

    def _publish_capabilities(self) -> None:
        if self._capability_publisher is None or not self._capability_publisher.is_activated:
            return
        message = VehicleCapabilities()
        self._fill_capability_metadata(message.metadata)
        message.wheelbase_m = 0.6
        message.control_frame = "base_link"
        message.footprint_version = "p1_sim_design_v1"
        from geometry_msgs.msg import Point32

        message.footprint_points = [
            Point32(x=0.75, y=0.45, z=0.0),
            Point32(x=0.75, y=-0.45, z=0.0),
            Point32(x=-0.75, y=-0.45, z=0.0),
            Point32(x=-0.75, y=0.45, z=0.0),
        ]
        message.min_forward_speed_mps = 0.0
        message.max_forward_speed_mps = self._config.max_forward_speed_mps
        message.min_reverse_speed_mps = -self._config.max_reverse_speed_mps
        message.max_reverse_speed_mps = 0.0
        message.min_acceleration_mps2 = -self._config.max_deceleration_mps2
        message.max_acceleration_mps2 = self._config.max_acceleration_mps2
        message.max_deceleration_mps2 = self._config.max_deceleration_mps2
        message.min_front_wheel_angle_rad = -self._config.max_front_wheel_angle_rad
        message.max_front_wheel_angle_rad = self._config.max_front_wheel_angle_rad
        message.max_front_wheel_angle_rate_radps = self._config.max_front_wheel_angle_rate_radps
        message.supported_gears = list(self._config.supported_gears)
        message.supported_stop_modes = list(self._config.supported_stop_modes)
        message.capabilities = [
            CapabilityRef(
                capability_name="ackermann_command_contract",
                evidence_level=CapabilityRef.DESIGN_ONLY,
                available=True,
            ),
            CapabilityRef(
                capability_name="p1_minimal_executor",
                evidence_level=CapabilityRef.VERIFIED,
                available=True,
            ),
        ]
        for capability in message.capabilities:
            set_result(capability.status, success=True, domain="COMMON", code=0, detail="capability declared")
        set_result(message.status, success=True, domain="COMMON", code=0, detail="P1 simulated vehicle capabilities")
        self._capability_publisher.publish(message)

    def _fill_capability_metadata(self, target: CapabilityMetadata) -> None:
        # Capabilities are a separate state stream. Give their context a real
        # sequence instead of publishing the zero value used before the first
        # state sample.
        self._state_sequence += 1
        epoch = self._system_session or SessionEpoch(ZERO_UUID, ZERO_UUID)
        set_context(
            target.context,
            run_id=epoch.run_id,
            producer_boot_id=self._producer_boot_id,
            channel_session_id=epoch.channel_session_id,
            sequence=self._state_sequence,
            source=self.get_name(),
        )
        target.backend_instance_id = uuid_to_msg(self._backend_instance_id)
        target.backend_session_id = uuid_to_msg(self._backend_session_id)
        target.interface_version.major = 1
        target.interface_version.minor = 0
        target.interface_version.patch = 0
        target.config_hash = self.profile.config_hash if self.profile else ""
        target.revision = 1

    def _publish_state(self) -> None:
        if self._state_publisher is None or not self._state_publisher.is_activated:
            return
        now_ros_ns = self.get_clock().now().nanoseconds
        now_steady_ns = _now_ns(self._steady_clock)
        message = VehicleState()
        message.header.stamp = time_to_msg(now_ros_ns)
        message.header.frame_id = "base_link"
        self._next_context(message.context)
        set_freshness(message.freshness, stamp_ns=now_ros_ns, max_age_ms=50, valid_for_ms=100, sim_time=True)
        message.backend_instance_id = uuid_to_msg(self._backend_instance_id)
        message.backend_session_id = uuid_to_msg(self._backend_session_id)
        message.speed_mps = self._speed_mps
        message.acceleration_mps2 = self._acceleration_mps2
        message.front_wheel_angle_rad = self._front_wheel_angle_rad
        message.gear = self._gear
        message.motion_mode = self._motion_mode
        message.stopped = self._stopped
        message.drive_available = self._active and self._system_session is not None
        message.steering_available = message.drive_available
        message.brake_available = message.drive_available
        message.has_last_accepted_command_id = _nonzero(self._last_accepted_id)
        message.last_accepted_command_id = uuid_to_msg(self._last_accepted_id)
        message.has_last_applied_command_id = _nonzero(self._last_applied_id)
        message.last_applied_command_id = uuid_to_msg(self._last_applied_id)
        message.odometry_source = "p1_minimal_backend_no_dynamics"
        message.data_age = zero_duration()
        message.faults = []
        success, domain, code, detail = self._status
        set_result(message.status, success=success, domain=domain, code=code, detail=detail)
        self._state_publisher.publish(message)
        self._last_state_publish_ns = now_steady_ns

    def _publish_ack(
        self,
        command: AuthorizedVehicleCommand,
        ack_status: int,
        decision: CommandDecision,
    ) -> None:
        if self._ack_publisher is None or not self._ack_publisher.is_activated:
            return
        message = VehicleCommandAck()
        self._next_ack_context(message.context)
        message.stamp = time_to_msg(self.get_clock().now().nanoseconds)
        message.command_id = uuid_to_msg(uuid_from_msg(command.metadata.command_id))
        message.origin_command_id = uuid_to_msg(uuid_from_msg(command.origin_command_id))
        message.backend_session_id = uuid_to_msg(self._backend_session_id)
        message.ack_status = ack_status
        message.vehicle_state_sequence = self._state_sequence
        set_result(
            message.status,
            success=decision.kind is DecisionKind.ACCEPTED,
            domain=decision.domain,
            code=decision.code,
            detail=decision.detail,
        )
        self._ack_publisher.publish(message)


class SimWorkBackend(BackendLifecycleNode):
    """Minimal cleaning-device contract executor with no cleaning verifier."""

    def __init__(self) -> None:
        super().__init__("sim_work_backend")
        self._command_subscription = None
        self._state_publisher = None
        self._ack_publisher = None
        self._capability_publisher = None
        self._gate: BackendCommandGate | None = None
        self._config = WorkValidationConfig(
            device_id="sim_cleaner",
            supported_modes=(0,),
            supported_command_fields=0,
            max_brush_intensity=1.0,
            max_suction_intensity=0.0,
            max_spray_intensity=0.0,
        )
        self._enabled = False
        self._mode = 0
        self._brush_intensity = 0.0
        self._suction_intensity = 0.0
        self._spray_intensity = 0.0
        self._last_accepted_id = ZERO_UUID
        self._last_applied_id = ZERO_UUID
        self._active_message: AuthorizedCleaningCommand | None = None
        self._command_deadline_ns: int | None = None
        self._status = (True, "COMMON", 0, "backend disabled")
        self._last_state_publish_ns = 0

    def _configure_backend(self) -> None:
        # Importing the generated command constants here keeps the declaration
        # next to the actual device capability manifest.
        from dg202604_interfaces.msg import CleaningCommand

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
        self._state_publisher = self.create_lifecycle_publisher(
            WorkDeviceState,
            "work/state",
            _topic_qos(depth=5),
        )
        self._ack_publisher = self.create_lifecycle_publisher(
            WorkCommandAck,
            "work/command_ack",
            _topic_qos(depth=20),
        )
        self._capability_publisher = self.create_lifecycle_publisher(
            WorkDeviceCapabilities,
            "work/capabilities",
            _topic_qos(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL),
        )
        self._command_subscription = self.create_subscription(
            AuthorizedCleaningCommand,
            "work/cleaning_command_authorized",
            self._on_command,
            _topic_qos(depth=1, deadline_ms=150, lifespan_ms=100),
        )
        self._gate = BackendCommandGate(
            backend_session_id=uuid.uuid4(),
            expected_source="work_safety_interlock",
            max_origin_age_ns=200_000_000,
            valid_for_cap_ns=200_000_000,
        )

    def _activate_backend(self) -> None:
        self._gate = BackendCommandGate(
            backend_session_id=self._backend_session_id,
            expected_source="work_safety_interlock",
            max_origin_age_ns=200_000_000,
            valid_for_cap_ns=200_000_000,
        )
        if self._system_session is not None:
            self._gate.bind_session(self._system_session)
        self._enabled = False
        self._mode = 0
        self._brush_intensity = 0.0
        self._suction_intensity = 0.0
        self._spray_intensity = 0.0
        self._active_message = None
        self._command_deadline_ns = None
        self._status = (True, "COMMON", 0, "backend active; waiting for authorized command")

    def _deactivate_backend(self) -> None:
        self._unbind_command_gate()
        self._active_message = None
        self._command_deadline_ns = None

    def _cleanup_backend(self) -> None:
        for item in (self._command_subscription, self._state_publisher, self._ack_publisher, self._capability_publisher):
            if item is not None:
                try:
                    if hasattr(item, "destroy"):
                        item.destroy()
                except Exception:  # noqa: BLE001
                    pass
        self._command_subscription = None
        self._state_publisher = None
        self._ack_publisher = None
        self._capability_publisher = None
        self._gate = None

    def _bind_command_gate(self, epoch: SessionEpoch) -> None:
        if self._gate is not None:
            self._gate.bind_session(epoch)

    def _unbind_command_gate(self) -> None:
        if self._gate is not None:
            self._gate.unbind_session()

    def _on_command(self, message: AuthorizedCleaningCommand) -> None:
        if not self._active or self._gate is None:
            return
        command_id = uuid_from_msg(message.metadata.command_id)
        origin_id = uuid_from_msg(message.origin_command_id)
        envelope = _command_envelope(
            metadata=message.metadata,
            freshness=message.freshness,
            target_backend_session_id=uuid_from_msg(message.target_backend_session_id),
            extra_ids=(
                command_id,
                origin_id,
                uuid_from_msg(message.execution_authorization_id),
                uuid_from_msg(message.safety_permit_id),
                uuid_from_msg(message.readiness_lease_id),
            ),
        )
        envelope = _with_authorization(envelope, message.authorization_status)
        decision = self._gate.evaluate(
            envelope,
            now_ros_ns=self.get_clock().now().nanoseconds,
            now_steady_ns=_now_ns(self._steady_clock),
        )
        if decision.accepted:
            from dg202604_interfaces.msg import CleaningCommand

            validation = validate_work_command(
                WorkCommandValues(
                    valid_fields=message.command.valid_fields,
                    device_id=message.command.device_id,
                    enable=message.command.enable,
                    mode=message.command.mode,
                    brush_intensity=message.command.brush_intensity,
                    suction_intensity=message.command.suction_intensity,
                    spray_intensity=message.command.spray_intensity,
                    stop_on_capacity_full=message.command.stop_on_capacity_full,
                    required_interlock_revision=message.command.required_interlock_revision,
                ),
                WorkLimitValues(
                    decision=message.applied_limits.decision,
                    work_enable=message.applied_limits.work_enable,
                    allowed_modes_mask=message.applied_limits.allowed_modes_mask,
                    max_brush_intensity=message.applied_limits.max_brush_intensity,
                    max_suction_intensity=message.applied_limits.max_suction_intensity,
                    max_spray_intensity=message.applied_limits.max_spray_intensity,
                    stop_on_capacity_full=message.applied_limits.stop_on_capacity_full,
                    limit_revision=message.applied_limits.limit_revision,
                ),
                self._config,
            )
            if not validation.valid:
                decision = _decision_rejected(validation.domain, validation.code, validation.detail)
        if decision.accepted:
            self._apply_command(message, decision)
            self._publish_ack(message, WorkCommandAck.APPLIED, decision)
        else:
            ack_status = {
                DecisionKind.EXPIRED: WorkCommandAck.EXPIRED,
                DecisionKind.SUPERSEDED: WorkCommandAck.SUPERSEDED,
            }.get(decision.kind, WorkCommandAck.REJECTED)
            self._publish_ack(message, ack_status, decision)

    def _apply_command(self, message: AuthorizedCleaningCommand, decision: CommandDecision) -> None:
        command = message.command
        self._active_message = message
        self._command_deadline_ns = decision.expires_at_steady_ns
        self._last_accepted_id = uuid_from_msg(message.metadata.command_id)
        self._last_applied_id = self._last_accepted_id
        self._enabled = bool(command.enable)
        self._mode = command.mode
        self._brush_intensity = command.brush_intensity if command.valid_fields & 4 else 0.0
        self._suction_intensity = command.suction_intensity if command.valid_fields & 8 else 0.0
        self._spray_intensity = command.spray_intensity if command.valid_fields & 16 else 0.0
        self._status = (True, "COMMON", 0, "authorized command applied to minimal work simulator")
        self._publish_state()

    def _tick_backend(self, now_steady_ns: int) -> None:
        if self._command_deadline_ns is not None and now_steady_ns >= self._command_deadline_ns:
            message = self._active_message
            self._force_safe("authorized cleaning command expired")
            if message is not None:
                self._publish_ack(
                    message,
                    WorkCommandAck.EXPIRED,
                    CommandDecision(DecisionKind.EXPIRED, "BACKEND", 3, "authorized command expired"),
                )
            self._publish_state()
        elif now_steady_ns - self._last_state_publish_ns >= 100_000_000:
            self._publish_state()

    def _force_safe(self, reason: str) -> None:
        self._enabled = False
        self._mode = 0
        self._brush_intensity = 0.0
        self._suction_intensity = 0.0
        self._spray_intensity = 0.0
        self._active_message = None
        self._command_deadline_ns = None
        self._status = (False, "BACKEND", 3, reason)

    def _publish_capabilities(self) -> None:
        if self._capability_publisher is None or not self._capability_publisher.is_activated:
            return
        from dg202604_interfaces.msg import CleaningCommand

        message = WorkDeviceCapabilities()
        self._fill_capability_metadata(message.metadata)
        message.device_id = self._config.device_id
        message.device_type = "sim_cleaning_device_contract"
        message.supported_modes = list(self._config.supported_modes)
        message.supported_command_fields = self._config.supported_command_fields
        message.min_brush_intensity = 0.0
        message.max_brush_intensity = self._config.max_brush_intensity
        message.min_suction_intensity = 0.0
        message.max_suction_intensity = self._config.max_suction_intensity
        message.min_spray_intensity = 0.0
        message.max_spray_intensity = self._config.max_spray_intensity
        message.nominal_swath_width_m = 0.6
        message.cleaning_footprint_points = []
        message.capacity_feedback_supported = False
        message.nominal_capacity_m3 = 0.04
        message.config_version = "p1_sim_cleaner_v1"
        message.calibration_version = "design_only"
        message.min_watchdog_timeout = Duration(sec=0, nanosec=300_000_000)
        message.max_watchdog_timeout = Duration(sec=2, nanosec=0)
        message.capabilities = [
            CapabilityRef(
                capability_name="cleaning_contract",
                evidence_level=CapabilityRef.DESIGN_ONLY,
                available=True,
            ),
            CapabilityRef(
                capability_name="p1_minimal_sweep_executor",
                evidence_level=CapabilityRef.VERIFIED,
                available=True,
            ),
        ]
        for capability in message.capabilities:
            set_result(capability.status, success=True, domain="COMMON", code=0, detail="capability declared")
        set_result(message.status, success=True, domain="COMMON", code=0, detail="P1 simulated work capabilities")
        self._capability_publisher.publish(message)

    def _fill_capability_metadata(self, target: CapabilityMetadata) -> None:
        self._state_sequence += 1
        epoch = self._system_session or SessionEpoch(ZERO_UUID, ZERO_UUID)
        set_context(
            target.context,
            run_id=epoch.run_id,
            producer_boot_id=self._producer_boot_id,
            channel_session_id=epoch.channel_session_id,
            sequence=self._state_sequence,
            source=self.get_name(),
        )
        target.backend_instance_id = uuid_to_msg(self._backend_instance_id)
        target.backend_session_id = uuid_to_msg(self._backend_session_id)
        target.interface_version.major = 1
        target.interface_version.minor = 0
        target.interface_version.patch = 0
        target.config_hash = self.profile.config_hash if self.profile else ""
        target.revision = 1

    def _publish_state(self) -> None:
        if self._state_publisher is None or not self._state_publisher.is_activated:
            return
        now_ros_ns = self.get_clock().now().nanoseconds
        now_steady_ns = _now_ns(self._steady_clock)
        message = WorkDeviceState()
        message.header.stamp = time_to_msg(now_ros_ns)
        message.header.frame_id = "base_link"
        self._next_context(message.context)
        set_freshness(message.freshness, stamp_ns=now_ros_ns, max_age_ms=100, valid_for_ms=300, sim_time=True)
        message.backend_instance_id = uuid_to_msg(self._backend_instance_id)
        message.backend_session_id = uuid_to_msg(self._backend_session_id)
        message.device_id = self._config.device_id
        message.enabled = self._enabled
        message.mode = self._mode
        # State validity follows the device capability manifest; unsupported
        # suction/spray fields are not advertised merely because the wire type
        # has room for them.
        message.valid_fields = self._config.supported_command_fields
        message.actual_brush_intensity = self._brush_intensity
        message.actual_suction_intensity = self._suction_intensity
        message.actual_spray_intensity = self._spray_intensity
        message.has_last_accepted_command_id = _nonzero(self._last_accepted_id)
        message.last_accepted_command_id = uuid_to_msg(self._last_accepted_id)
        message.has_last_applied_command_id = _nonzero(self._last_applied_id)
        message.last_applied_command_id = uuid_to_msg(self._last_applied_id)
        message.capacity_valid = False
        message.capacity_m3 = 0.04
        message.fill_m3 = 0.0
        message.fill_fraction = 0.0
        message.capacity_full = False
        message.capacity_threshold_source = "not_modeled_p1"
        message.health = WorkDeviceState.HEALTH_OK if self._status[0] else WorkDeviceState.HEALTH_FAULT
        message.faults = []
        success, domain, code, detail = self._status
        set_result(message.status, success=success, domain=domain, code=code, detail=detail)
        self._state_publisher.publish(message)
        self._last_state_publish_ns = now_steady_ns

    def _publish_ack(
        self,
        command: AuthorizedCleaningCommand,
        ack_status: int,
        decision: CommandDecision,
    ) -> None:
        if self._ack_publisher is None or not self._ack_publisher.is_activated:
            return
        message = WorkCommandAck()
        self._next_ack_context(message.context)
        message.stamp = time_to_msg(self.get_clock().now().nanoseconds)
        message.command_id = uuid_to_msg(uuid_from_msg(command.metadata.command_id))
        message.origin_command_id = uuid_to_msg(uuid_from_msg(command.origin_command_id))
        message.backend_session_id = uuid_to_msg(self._backend_session_id)
        message.ack_status = ack_status
        message.work_state_sequence = self._state_sequence
        set_result(
            message.status,
            success=decision.kind is DecisionKind.ACCEPTED,
            domain=decision.domain,
            code=decision.code,
            detail=decision.detail,
        )
        self._ack_publisher.publish(message)


def main_vehicle(args=None) -> None:
    rclpy.init(args=args)
    spin_node_until_shutdown(SimVehicleBackend())


def main_work(args=None) -> None:
    rclpy.init(args=args)
    spin_node_until_shutdown(SimWorkBackend())
