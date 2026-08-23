"""Independent P1 safety evidence monitor.

The monitor has one narrow job: turn independently received state streams into
an expiring ``SafetyPermit`` and a display-only ``SafetyState``.  It does not
select commands, own mission state, or write a vehicle/work backend.  Missing
or stale evidence is deliberately treated as a denial.
"""

from __future__ import annotations

import uuid

import rclpy
from dg202604_interfaces.msg import (
    ClockStatus,
    FaultState,
    HazardArray,
    LocalizationState,
    ObstacleTrackArray,
    ResultStatus,
    SafetyPermit,
    SafetyState,
    TransportSessionState,
    VehicleState,
    WorkDeviceState,
)
from dg202604_interfaces.srv import ResetSafety
from rclpy.clock import Clock, ClockType
from rclpy.lifecycle import TransitionCallbackReturn
from std_msgs.msg import Bool, UInt64

from ..core.backend import MotionLimitValues, SessionEpoch, WorkLimitValues
from ..core.identity_clock import ZERO_UUID
from ..core.safety import (
    PERMIT_ALLOW,
    PERMIT_DENY,
    LatchedFaultValues,
    ResetConditions,
    ResetRequestValues,
    SafetyInputs,
    SafetyLatchRegistry,
    SafetyPermitValues,
    SafetyDecision,
    evaluate_safety,
)
from .common import (
    set_context,
    set_freshness,
    set_result,
    stream_qos,
    time_to_msg,
    uuid_from_msg,
    uuid_to_msg,
    lease_qos,
)
from .p1_03_base import P103LifecycleNode
from .safety_ros import (
    CLOCK_STATUS_QOS,
    HAZARD_STATE_QOS,
    LOCALIZATION_STATE_QOS,
    OBSTACLE_STATE_QOS,
    SAFETY_PERMIT_QOS,
    TRANSPORT_SESSION_QOS,
    VEHICLE_STATE_QOS,
    WORK_STATE_QOS,
    ReceivedMessage,
    capture,
)


class SafetyMonitorNode(P103LifecycleNode):
    """Publish a short safety lease from independent state evidence."""

    def __init__(self) -> None:
        super().__init__("safety_monitor")
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._publisher = None
        self._state_publisher = None
        self._service = None
        self._timer = None
        self._subscriptions = []
        self._evidence: dict[str, ReceivedMessage] = {}
        self._watchdog_trips = {"vehicle": 0, "work": 0}
        self._vehicle_watchdog_active: bool | None = None
        self._work_watchdog_active: bool | None = None
        self._sequence = 0
        self._lease_id = uuid.uuid4()
        self._registry = SafetyLatchRegistry(
            ("authorized_operator_gateway", "maintenance_gateway")
        )
        self._physical_estop_known = False
        self._physical_estop_active = False
        self.declare_parameter("physical_estop_known", False)
        self.declare_parameter("physical_estop_active", False)
        # P1 uses the same conservative limits as the minimal simulator.  A
        # real backend later supplies measured capabilities, but it cannot
        # widen this monitor's safety decision implicitly.
        self._motion_limits = MotionLimitValues(63, 1.0, 0.5, 0.8, 1.5, 0.65, 1.0)
        self._work_limits = WorkLimitValues(2, False, 0, 1.0, 0.0, 0.0, True, 1)
        self._last_state: SafetyState | None = None
        self._last_decision = SafetyDecision(False, "SAFETY", 6, "safety monitor not active")
        self._last_permit = SafetyPermitValues(
            PERMIT_DENY, self._motion_limits, self._work_limits, ()
        )

    def _configure_component(self) -> None:
        self._publisher = self.create_lifecycle_publisher(
            SafetyPermit, "safety/permit", SAFETY_PERMIT_QOS
        )
        self._state_publisher = self.create_lifecycle_publisher(
            SafetyState, "safety/state", stream_qos(depth=1)
        )
        self._service = self.create_service(ResetSafety, "safety/reset", self._on_reset)
        self._subscriptions = [
            self.create_subscription(
                TransportSessionState, "transport/session_state", self._on_session_input,
                TRANSPORT_SESSION_QOS,
            ),
            self.create_subscription(
                ClockStatus, "system/clock_status", self._on_clock, CLOCK_STATUS_QOS
            ),
            self.create_subscription(
                VehicleState, "vehicle/state", self._on_vehicle, VEHICLE_STATE_QOS
            ),
            self.create_subscription(
                WorkDeviceState, "work/state", self._on_work, WORK_STATE_QOS
            ),
            self.create_subscription(
                LocalizationState, "localization/state", self._on_localization,
                LOCALIZATION_STATE_QOS,
            ),
            self.create_subscription(
                ObstacleTrackArray, "environment/obstacles", self._on_obstacles,
                OBSTACLE_STATE_QOS,
            ),
            self.create_subscription(
                HazardArray, "environment/hazards", self._on_hazards, HAZARD_STATE_QOS
            ),
            self.create_subscription(
                Bool, "sim/executor/vehicle_active", self._on_vehicle_watchdog,
                stream_qos(depth=1),
            ),
            self.create_subscription(
                Bool, "sim/executor/work_enabled", self._on_work_watchdog,
                stream_qos(depth=1),
            ),
            self.create_subscription(
                UInt64, "sim/executor/vehicle_watchdog_trips", self._on_vehicle_trips,
                stream_qos(depth=1),
            ),
            self.create_subscription(
                UInt64, "sim/executor/work_watchdog_trips", self._on_work_trips,
                stream_qos(depth=1),
            ),
        ]
        self._timer = self.create_timer(0.02, self._tick, clock=self._steady_clock)

    def _cleanup_component(self) -> None:
        self._active = False
        if self._timer is not None:
            self.destroy_timer(self._timer)
            self._timer = None
        for subscription in self._subscriptions:
            self.destroy_subscription(subscription)
        self._subscriptions = []
        for entity in (self._publisher, self._state_publisher, self._service):
            if entity is None:
                continue
            try:
                if entity is self._service:
                    self.destroy_service(entity)
                elif entity is self._publisher or entity is self._state_publisher:
                    self.destroy_publisher(entity)
            except Exception:  # noqa: BLE001 - cleanup must be best effort
                pass
        self._publisher = None
        self._state_publisher = None
        self._service = None
        self._clear_evidence()

    def _before_activate(self) -> None:
        self._clear_evidence()
        self._sequence = 0
        self._registry = SafetyLatchRegistry(
            ("authorized_operator_gateway", "maintenance_gateway")
        )
        self._refresh_estop_parameters()

    def _session_changed(self, epoch: SessionEpoch | None) -> None:
        self._clear_evidence(keep_session=True)
        self._lease_id = uuid.uuid4()
        self._registry = SafetyLatchRegistry(
            ("authorized_operator_gateway", "maintenance_gateway")
        )

    def _clear_evidence(self, *, keep_session: bool = False) -> None:
        self._evidence.clear()
        self._watchdog_trips = {"vehicle": 0, "work": 0}
        self._vehicle_watchdog_active = None
        self._work_watchdog_active = None
        if not keep_session:
            self._last_state = None

    def _capture_input(self, message: object) -> ReceivedMessage:
        return capture(
            message,
            received_ros_ns=self.ros_now_ns,
            received_steady_ns=self.steady_now_ns,
        )

    def _on_session_input(self, message: TransportSessionState) -> None:
        self._evidence["session"] = self._capture_input(message)

    def _on_clock(self, message: ClockStatus) -> None:
        self._evidence["clock"] = self._capture_input(message)

    def _on_vehicle(self, message: VehicleState) -> None:
        self._evidence["vehicle"] = self._capture_input(message)

    def _on_work(self, message: WorkDeviceState) -> None:
        self._evidence["work"] = self._capture_input(message)

    def _on_localization(self, message: LocalizationState) -> None:
        self._evidence["localization"] = self._capture_input(message)

    def _on_obstacles(self, message: ObstacleTrackArray) -> None:
        self._evidence["obstacles"] = self._capture_input(message)

    def _on_hazards(self, message: HazardArray) -> None:
        self._evidence["hazards"] = self._capture_input(message)

    def _on_vehicle_watchdog(self, message: Bool) -> None:
        self._vehicle_watchdog_active = bool(message.data)

    def _on_work_watchdog(self, message: Bool) -> None:
        self._work_watchdog_active = bool(message.data)

    def _on_vehicle_trips(self, message: UInt64) -> None:
        self._watchdog_trips["vehicle"] = int(message.data)

    def _on_work_trips(self, message: UInt64) -> None:
        self._watchdog_trips["work"] = int(message.data)

    def _tick(self) -> None:
        if not self._active:
            return
        self._refresh_estop_parameters()
        decision, permit = self._evaluate()
        # Missing startup evidence is a normal transient DENY, not a software
        # latch: once the required streams arrive the monitor must be able to
        # evaluate them without an operator reset.  Only independent critical
        # stop sources are latched here; their reset still requires the
        # explicit service and separately confirmed safe conditions.
        for fault in permit.faults:
            if fault.source == "physical_estop" and not self._physical_estop_active:
                continue
            if fault.source == "external_watchdogs" and not any(self._watchdog_trips.values()):
                continue
            if fault.source not in {"physical_estop", "external_watchdogs"}:
                continue
            self._registry.latch(
                LatchedFaultValues(
                    fault_id=fault.source,
                    domain=fault.domain,
                    code=fault.code,
                    detail=fault.detail,
                )
            )
        if self._registry.faults:
            decision = SafetyDecision(False, "SAFETY", 2, "software safety latch is active")
            permit = SafetyPermitValues(
                PERMIT_DENY, permit.motion_limits, permit.work_limits, permit.faults
            )
        self._last_decision = decision
        self._last_permit = permit
        self._publish(decision, permit)

    def _evaluate(self) -> tuple[SafetyDecision, SafetyPermitValues]:
        now = self.steady_now_ns
        session = self._evidence.get("session")
        epoch = self.epoch
        session_ok = bool(
            epoch is not None
            and session is not None
            and self._fresh(session, 100_000_000)
            and isinstance(session.message, TransportSessionState)
            and session.message.state == TransportSessionState.READY
        )
        clock = self._evidence.get("clock")
        clock_ok = bool(
            clock is not None
            and self._fresh(clock, 100_000_000)
            and isinstance(clock.message, ClockStatus)
            and clock.message.state == ClockStatus.HEALTHY
            and clock.message.status.success
        )
        vehicle = self._evidence.get("vehicle")
        vehicle_fresh = self._fresh(vehicle, 100_000_000)
        vehicle_safe = bool(
            vehicle_fresh
            and isinstance(vehicle.message, VehicleState)
            and vehicle.message.status.success
            and vehicle.message.drive_available
            and vehicle.message.brake_available
            and vehicle.message.motion_mode != VehicleState.MODE_FAULT
        ) if vehicle is not None else False
        work = self._evidence.get("work")
        work_fresh = self._fresh(work, 200_000_000)
        work_safe = bool(
            work_fresh
            and isinstance(work.message, WorkDeviceState)
            and work.message.status.success
            and work.message.health != WorkDeviceState.HEALTH_FAULT
        ) if work is not None else False
        localization = self._evidence.get("localization")
        localization_safe = bool(
            self._fresh(localization, 100_000_000)
            and isinstance(localization.message, LocalizationState)
            and localization.message.pose_valid
            and localization.message.quality in (
                LocalizationState.QUALITY_GOOD,
                LocalizationState.QUALITY_DEGRADED,
            )
            and localization.message.status.success
        ) if localization is not None else False
        obstacles = self._evidence.get("obstacles")
        obstacles_safe = bool(
            self._fresh(obstacles, 100_000_000)
            and isinstance(obstacles.message, ObstacleTrackArray)
            and obstacles.message.validity == ObstacleTrackArray.VALID
            and obstacles.message.status.success
        ) if obstacles is not None else False
        hazards = self._evidence.get("hazards")
        hazards_safe = self._hazards_safe(hazards)
        watchdogs_healthy = bool(
            self._watchdog_trips["vehicle"] == 0
            and self._watchdog_trips["work"] == 0
            and self._vehicle_watchdog_active is not None
            and self._work_watchdog_active is not None
        )
        inputs = SafetyInputs(
            epoch=epoch if session_ok else None,
            clock_healthy=clock_ok,
            vehicle_state_fresh=vehicle_fresh,
            vehicle_state_safe=vehicle_safe,
            work_state_fresh=work_fresh,
            work_state_safe=work_safe,
            localization_safe=localization_safe,
            obstacles_safe=obstacles_safe,
            hazards_safe=hazards_safe,
            external_watchdogs_healthy=watchdogs_healthy,
            physical_estop_known=self._physical_estop_known,
            physical_estop_active=self._physical_estop_active,
        )
        return evaluate_safety(
            inputs, motion_limits=self._motion_limits, work_limits=self._work_limits
        )

    def _hazards_safe(self, received: ReceivedMessage | None) -> bool:
        if not self._fresh(received, 100_000_000):
            return False
        message = received.message
        if not isinstance(message, HazardArray):
            return False
        if message.validity != HazardArray.VALID or not message.status.success:
            return False
        return all(
            hazard.severity < hazard.SEVERITY_DANGER
            and hazard.recommended_action
            not in (hazard.ACTION_STOP, hazard.ACTION_NO_CLEANING)
            for hazard in message.hazards
        )

    def _fresh(self, received: ReceivedMessage | None, max_age_ns: int) -> bool:
        if received is None:
            return False
        age = self.steady_now_ns - received.received_steady_ns
        if age < 0 or age > max_age_ns:
            return False
        message = received.message
        if self.epoch is not None and hasattr(message, "context"):
            try:
                context = message.context
                if (
                    uuid_from_msg(context.run_id) != self.epoch.run_id
                    or uuid_from_msg(context.channel_session_id)
                    != self.epoch.channel_session_id
                ):
                    return False
            except (TypeError, ValueError):
                return False
        return True

    def _publish(self, decision: SafetyDecision, permit: SafetyPermitValues) -> None:
        if self._publisher is None or not self._publisher.is_activated:
            return
        self._sequence += 1
        epoch = self.epoch or SessionEpoch(ZERO_UUID, ZERO_UUID)
        now_ros = self.ros_now_ns
        message = SafetyPermit()
        set_context(
            message.lease.context,
            run_id=epoch.run_id,
            producer_boot_id=self.producer_boot_id,
            channel_session_id=epoch.channel_session_id,
            sequence=self._sequence,
            source=self.get_name(),
        )
        message.lease.lease_id = uuid_to_msg(self._lease_id)
        set_freshness(message.lease.freshness, stamp_ns=now_ros, max_age_ms=75,
                      valid_for_ms=200, sim_time=True)
        message.lease.revoked = False
        set_result(
            message.lease.revoke_status,
            success=decision.accepted,
            domain=decision.domain,
            code=decision.code,
            detail=decision.detail,
        )
        message.decision = permit.decision
        message.motion_limits.valid_fields = permit.motion_limits.valid_fields
        message.motion_limits.max_forward_speed_mps = permit.motion_limits.max_forward_speed_mps
        message.motion_limits.max_reverse_speed_mps = permit.motion_limits.max_reverse_speed_mps
        message.motion_limits.max_acceleration_mps2 = permit.motion_limits.max_acceleration_mps2
        message.motion_limits.max_deceleration_mps2 = permit.motion_limits.max_deceleration_mps2
        message.motion_limits.max_front_wheel_angle_rad = permit.motion_limits.max_front_wheel_angle_rad
        message.motion_limits.max_front_wheel_angle_rate_radps = permit.motion_limits.max_front_wheel_angle_rate_radps
        message.work_limits.decision = permit.work_limits.decision
        message.work_limits.work_enable = permit.work_limits.work_enable and permit.decision == PERMIT_ALLOW
        message.work_limits.allowed_modes_mask = permit.work_limits.allowed_modes_mask
        message.work_limits.max_vehicle_speed_mps = permit.work_limits.max_vehicle_speed_mps
        message.work_limits.max_brush_intensity = permit.work_limits.max_brush_intensity
        message.work_limits.max_suction_intensity = permit.work_limits.max_suction_intensity
        message.work_limits.max_spray_intensity = permit.work_limits.max_spray_intensity
        message.work_limits.stop_on_capacity_full = permit.work_limits.stop_on_capacity_full
        message.work_limits.limit_revision = permit.work_limits.limit_revision
        message.latched_faults = [self._fault_message(item) for item in self._registry.faults[:16]]
        self._publisher.publish(message)

        state = self._build_state(decision, permit, epoch, now_ros)
        self._last_state = state
        if self._state_publisher is not None and self._state_publisher.is_activated:
            self._state_publisher.publish(state)

    def _build_state(self, decision, permit, epoch, now_ros) -> SafetyState:
        state = SafetyState()
        state.header.stamp = time_to_msg(now_ros)
        state.header.frame_id = "base_link"
        set_context(
            state.context,
            run_id=epoch.run_id,
            producer_boot_id=self.producer_boot_id,
            channel_session_id=epoch.channel_session_id,
            sequence=self._sequence,
            source=self.get_name(),
        )
        state.safety_revision = self._registry.revision
        state.state = (
            SafetyState.ESTOP_LATCHED
            if self._physical_estop_active
            else SafetyState.STOP_REQUIRED
            if permit.decision == PERMIT_DENY
            else SafetyState.LIMITED
            if permit.decision != PERMIT_ALLOW
            else SafetyState.OK
        )
        vehicle = self._evidence.get("vehicle")
        work = self._evidence.get("work")
        state.vehicle_stopped = bool(
            vehicle is not None and isinstance(vehicle.message, VehicleState)
            and vehicle.message.stopped
        )
        state.work_device_safe = bool(
            work is None
            or not isinstance(work.message, WorkDeviceState)
            or not work.message.enabled
        )
        state.physical_estop_active = self._physical_estop_active
        state.faults = [self._fault_message(item) for item in self._registry.faults[:32]]
        set_result(
            state.status,
            success=decision.accepted,
            domain=decision.domain,
            code=decision.code,
            detail=decision.detail,
        )
        return state

    def _fault_message(self, fault: LatchedFaultValues) -> FaultState:
        message = FaultState()
        message.fault_id = fault.fault_id
        status = ResultStatus()
        set_result(status, success=False, domain=fault.domain, code=fault.code, detail=fault.detail)
        message.code = status.code
        now = time_to_msg(max(0, self.ros_now_ns))
        message.first_observed_stamp = now
        message.last_observed_stamp = now
        message.active = True
        message.latched = True
        message.reset_required = True
        return message

    def _refresh_estop_parameters(self) -> None:
        self._physical_estop_known = bool(self.get_parameter("physical_estop_known").value)
        self._physical_estop_active = bool(self.get_parameter("physical_estop_active").value)

    def _on_reset(self, request: ResetSafety.Request, response: ResetSafety.Response):
        self._refresh_estop_parameters()
        epoch = self.epoch or SessionEpoch(ZERO_UUID, ZERO_UUID)
        vehicle = self._evidence.get("vehicle")
        work = self._evidence.get("work")
        active_fault_ids = tuple(fault.source for fault in self._last_permit.faults)
        reset_request = ResetRequestValues(
            request_id=uuid_from_msg(request.request.request_id),
            epoch=epoch,
            producer_boot_id=uuid_from_msg(request.request.context.producer_boot_id),
            sequence=int(request.request.context.sequence),
            source=request.request.context.source,
            subject_id=request.request.subject_id,
            authz_context_id=request.request.authz_context_id,
            fault_or_latch_id=request.fault_or_latch_id,
            expected_safety_revision=int(request.expected_safety_revision),
            reason=request.reason,
        )
        conditions = ResetConditions(
            expected_epoch=epoch,
            active_fault_ids=active_fault_ids,
            vehicle_stopped=bool(
                vehicle is not None and isinstance(vehicle.message, VehicleState)
                and vehicle.message.stopped
            ),
            work_device_safe=bool(
                work is not None and isinstance(work.message, WorkDeviceState)
                and not work.message.enabled
            ),
            physical_estop_known=self._physical_estop_known,
            physical_estop_active=self._physical_estop_active,
        )
        decision = self._registry.reset(reset_request, conditions)
        response.accepted = decision.accepted
        response.state = self._last_state or SafetyState()
        set_result(
            response.status,
            success=decision.accepted,
            domain=decision.domain,
            code=decision.code,
            detail=decision.detail,
        )
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    from .common import spin_node_until_shutdown

    spin_node_until_shutdown(SafetyMonitorNode())


if __name__ == "__main__":
    main()
