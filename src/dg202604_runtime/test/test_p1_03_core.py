from __future__ import annotations

import copy
import threading
import unittest
import uuid

from dg202604_interfaces.msg import SafetyPermit, VehicleState

from dg202604_runtime.core.backend import (
    MotionLimitValues,
    SessionEpoch,
    VehicleCommandValues,
    VehicleValidationConfig,
    WorkCommandValues,
    WorkLimitValues,
    WorkValidationConfig,
)
from dg202604_runtime.core.safety import (
    PERMIT_ALLOW,
    PERMIT_DENY,
    CandidateValues,
    CommandArbiter,
    ExplicitRearmGuard,
    LatchedFaultValues,
    LeaseEvidence,
    PermitEvidence,
    ResetConditions,
    ResetRequestValues,
    SafetyLatchRegistry,
    SafetyInputs,
    SafetyDecisionCause,
    SelectedVehicleValues,
    SourceRule,
    authorize_vehicle,
    authorize_work,
    evaluate_safety,
)
from dg202604_runtime.nodes.safety_gate import (
    _forwarded_selection_timing_is_backend_owned,
    _permit_semantics_changed,
)
from dg202604_runtime.nodes.safety_ros import (
    HAZARD_STATE_LATEST_QOS,
    HAZARD_STATE_QOS,
    LOCALIZATION_STATE_LATEST_QOS,
    LOCALIZATION_STATE_QOS,
    OBSTACLE_STATE_LATEST_QOS,
    OBSTACLE_STATE_QOS,
    VEHICLE_STATE_LATEST_QOS,
    VEHICLE_STATE_QOS,
    WORK_STATE_LATEST_QOS,
    WORK_STATE_QOS,
    ReceivedMessage,
)
from dg202604_runtime.nodes.common import (
    set_context,
    set_freshness,
    set_result,
    uuid_to_msg,
)
from dg202604_runtime.nodes.safety_monitor import SafetyMonitorNode
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSReliabilityPolicy,
)


def u(number: int) -> uuid.UUID:
    return uuid.UUID(int=number)


class SafetyMonitorVehicleCacheHarness:
    """复用正式安全监视器缓存逻辑，不启动 ROS executor。"""

    def __init__(self, epoch: SessionEpoch) -> None:
        self._state_lock = threading.RLock()
        self._epoch = epoch
        self._evidence = {}
        self._future_healthy_vehicle_state = None
        self._ros_now_ns = 1_000_000_000
        self._steady_now_ns = 2_000_000_000

    @property
    def epoch(self) -> SessionEpoch:
        return self._epoch

    @property
    def ros_now_ns(self) -> int:
        return self._ros_now_ns

    @property
    def steady_now_ns(self) -> int:
        return self._steady_now_ns

    def _capture_input(self, message: object):
        return SafetyMonitorNode._capture_input(self, message)

    def _vehicle_state_can_wait_for_clock(self, received) -> bool:
        return SafetyMonitorNode._vehicle_state_can_wait_for_clock(self, received)

    def _promote_future_vehicle_state(self) -> None:
        SafetyMonitorNode._promote_future_vehicle_state(self)

class SafetyMonitorFutureVehicleStateTests(unittest.TestCase):
    """跨 topic 时钟乱序只能等待健康且身份匹配的车辆帧。"""

    def setUp(self) -> None:
        self.epoch = SessionEpoch(u(901), u(902))
        self.harness = SafetyMonitorVehicleCacheHarness(self.epoch)
        self.backend_instance_id = u(903)
        self.backend_session_id = u(904)

    def _vehicle(
        self,
        *,
        stamp_ns: int,
        sequence: int,
        backend_session_id: uuid.UUID | None = None,
        healthy: bool = True,
    ) -> VehicleState:
        message = VehicleState()
        set_context(
            message.context,
            run_id=self.epoch.run_id,
            producer_boot_id=u(905),
            channel_session_id=self.epoch.channel_session_id,
            sequence=sequence,
            source="sim_vehicle_backend",
        )
        set_freshness(
            message.freshness,
            stamp_ns=stamp_ns,
            max_age_ms=50,
            valid_for_ms=100,
            sim_time=True,
        )
        message.backend_instance_id = uuid_to_msg(self.backend_instance_id)
        message.backend_session_id = uuid_to_msg(
            backend_session_id or self.backend_session_id
        )
        message.drive_available = healthy
        message.steering_available = healthy
        message.brake_available = healthy
        message.motion_mode = (
            VehicleState.MODE_AUTONOMOUS if healthy else VehicleState.MODE_FAULT
        )
        set_result(
            message.status,
            success=healthy,
            domain="COMMON" if healthy else "BACKEND",
            code=0 if healthy else 5,
            detail="test healthy state" if healthy else "test backend fault",
        )
        return message

    def test_future_healthy_state_keeps_current_until_clock_catches_up(self) -> None:
        current = self._vehicle(
            stamp_ns=self.harness.ros_now_ns,
            sequence=1,
        )
        SafetyMonitorNode._on_vehicle(self.harness, current)
        future = self._vehicle(
            stamp_ns=self.harness.ros_now_ns + 20_000_000,
            sequence=2,
        )
        SafetyMonitorNode._on_vehicle(self.harness, future)

        self.assertEqual(self.harness._evidence["vehicle"].message.context.sequence, 1)
        self.assertIsNotNone(self.harness._future_healthy_vehicle_state)
        self.harness._promote_future_vehicle_state()
        self.assertEqual(self.harness._evidence["vehicle"].message.context.sequence, 1)

        self.harness._ros_now_ns += 20_000_000
        self.harness._promote_future_vehicle_state()
        self.assertEqual(self.harness._evidence["vehicle"].message.context.sequence, 2)
        self.assertIsNone(self.harness._future_healthy_vehicle_state)

    def test_future_fault_replaces_current_immediately(self) -> None:
        SafetyMonitorNode._on_vehicle(
            self.harness,
            self._vehicle(stamp_ns=self.harness.ros_now_ns, sequence=1),
        )
        SafetyMonitorNode._on_vehicle(
            self.harness,
            self._vehicle(
                stamp_ns=self.harness.ros_now_ns + 20_000_000,
                sequence=2,
                healthy=False,
            ),
        )

        self.assertFalse(self.harness._evidence["vehicle"].message.status.success)
        self.assertIsNone(self.harness._future_healthy_vehicle_state)

    def test_future_backend_identity_change_is_not_deferred(self) -> None:
        SafetyMonitorNode._on_vehicle(
            self.harness,
            self._vehicle(stamp_ns=self.harness.ros_now_ns, sequence=1),
        )
        SafetyMonitorNode._on_vehicle(
            self.harness,
            self._vehicle(
                stamp_ns=self.harness.ros_now_ns + 20_000_000,
                sequence=2,
                backend_session_id=u(906),
            ),
        )

        self.assertEqual(
            self.harness._evidence["vehicle"].message.backend_session_id,
            uuid_to_msg(u(906)),
        )
        self.assertIsNone(self.harness._future_healthy_vehicle_state)
class LatestSafetyStateQosTests(unittest.TestCase):
    def test_latest_consumers_keep_only_one_sample_without_contract_drift(self) -> None:
        profiles = (
            ("vehicle", VEHICLE_STATE_QOS, VEHICLE_STATE_LATEST_QOS),
            ("localization", LOCALIZATION_STATE_QOS, LOCALIZATION_STATE_LATEST_QOS),
            ("obstacles", OBSTACLE_STATE_QOS, OBSTACLE_STATE_LATEST_QOS),
            ("hazards", HAZARD_STATE_QOS, HAZARD_STATE_LATEST_QOS),
            ("work", WORK_STATE_QOS, WORK_STATE_LATEST_QOS),
        )
        for name, publisher_qos, consumer_qos in profiles:
            with self.subTest(name=name):
                self.assertEqual(publisher_qos.depth, 5)
                self.assertEqual(consumer_qos.depth, 1)
                self.assertEqual(consumer_qos.history, QoSHistoryPolicy.KEEP_LAST)
                self.assertEqual(
                    consumer_qos.reliability, QoSReliabilityPolicy.RELIABLE
                )
                self.assertEqual(
                    consumer_qos.durability, QoSDurabilityPolicy.VOLATILE
                )
                self.assertEqual(consumer_qos.history, publisher_qos.history)
                self.assertEqual(consumer_qos.reliability, publisher_qos.reliability)
                self.assertEqual(consumer_qos.durability, publisher_qos.durability)
                self.assertEqual(
                    consumer_qos.deadline.nanoseconds,
                    publisher_qos.deadline.nanoseconds,
                )
                self.assertEqual(
                    consumer_qos.lifespan.nanoseconds,
                    publisher_qos.lifespan.nanoseconds,
                )


class Fixture(unittest.TestCase):
    def setUp(self) -> None:
        self.epoch = SessionEpoch(u(1), u(2))
        self.now_ros = 1_000
        self.now_steady = 2_000

    def lease(self, name: str, number: int, *, allowed: tuple[str, ...] = (), valid_for: int = 500) -> LeaseEvidence:
        return LeaseEvidence(
            name=name,
            lease_id=u(number),
            epoch=self.epoch,
            producer_boot_id=u(100 + number),
            generated_ros_ns=900,
            max_transport_age_ns=200,
            valid_for_ns=valid_for,
            received_ros_ns=910,
            received_steady_ns=1_950,
            allowed_sources=allowed,
        )

    def readiness(self) -> LeaseEvidence:
        return self.lease("system_readiness", 10, valid_for=600)

    def execution(self, allowed: tuple[str, ...] = ("trajectory_controller",)) -> LeaseEvidence:
        return self.lease("execution_authorization", 20, allowed=allowed, valid_for=400)

    def permit(self, *, work_enable: bool = True) -> PermitEvidence:
        return PermitEvidence(
            lease=self.lease("safety_permit", 30, valid_for=200),
            decision=PERMIT_ALLOW,
            motion_limits=MotionLimitValues(63, 1.0, 0.5, 0.8, 1.5, 0.65, 1.0),
            work_limits=WorkLimitValues(2, work_enable, 2, 1.0, 0.0, 0.0, True, 1),
        )

    def candidate(self, source: str = "trajectory_controller", *, sequence: int = 1, boot: uuid.UUID | None = None) -> CandidateValues:
        return CandidateValues(
            source=source,
            priority=10,
            producer_boot_id=boot or u(50),
            epoch=self.epoch,
            sequence=sequence,
            command_id=u(60 + sequence),
            backend_session_id=u(3),
            execution_authorization_id=u(20),
            generated_ros_ns=950,
            max_transport_age_ns=200,
            valid_for_ns=100,
            received_ros_ns=960,
            received_steady_ns=1_950,
            payload="opaque vehicle candidate",
        )

    def arbiter(self) -> CommandArbiter:
        return CommandArbiter(
            (
                SourceRule("trajectory_controller", (10,)),
                SourceRule("controlled_teleop", (20,)),
                SourceRule("test_source", (30,), enabled=False, test_id_required=True),
            )
        )

    def vehicle_command(self, speed: float = 0.4) -> VehicleCommandValues:
        return VehicleCommandValues(1 | 2 | 128, 1, speed, 0.0, 0.0, 0.0, 0.0, 0.0, 3, 0)

    def vehicle_limits(self) -> MotionLimitValues:
        return MotionLimitValues(63, 1.0, 0.5, 0.8, 1.5, 0.65, 1.0)

    def vehicle_config(self) -> VehicleValidationConfig:
        return VehicleValidationConfig(1.0, 0.5, 0.8, 1.5, 0.65, 1.0, (2, 3, 4), (0, 1, 2, 3))


class LeaseAndArbiterTests(Fixture):
    def test_missing_lease_denies(self) -> None:
        result = self.arbiter().select(
            (self.candidate(),), expected_epoch=self.epoch, readiness_lease=None,
            execution_lease=self.execution(), now_ros_ns=self.now_ros, now_steady_ns=self.now_steady,
        )
        self.assertIsNone(result.selected)
        self.assertEqual(result.status.code, 6)

    def test_ttl_is_not_extended_by_forwarding(self) -> None:
        lease = self.lease("system_readiness", 10, valid_for=100)
        # Producer generated at 900, received at 910, now at 1010: the original
        # 100 ns validity has elapsed even though the consumer just received it.
        from dg202604_runtime.core.safety import validate_lease
        result = validate_lease(
            lease, expected_name="system_readiness", expected_epoch=self.epoch,
            now_ros_ns=1_010, now_steady_ns=1_960,
            valid_for_cap_ns=600, origin_age_cap_ns=200,
        )
        self.assertFalse(result.accepted)

    def test_unknown_and_wrong_priority_are_rejected(self) -> None:
        wrong = self.candidate()
        wrong = CandidateValues(**{**wrong.__dict__, "priority": 20})
        result = self.arbiter().select(
            (self.candidate("unknown"), wrong), expected_epoch=self.epoch,
            readiness_lease=self.readiness(), execution_lease=self.execution(),
            now_ros_ns=self.now_ros, now_steady_ns=self.now_steady,
        )
        self.assertIsNone(result.selected)
        self.assertEqual({item.code for item in result.rejected}, {9, 10})

    def test_priority_tie_break_is_deterministic(self) -> None:
        first = self.candidate("trajectory_controller")
        second = self.candidate("controlled_teleop")
        second = CandidateValues(**{**second.__dict__, "priority": 10, "execution_authorization_id": u(20)})
        # Use a local registry in which both sources are allowed at priority
        # 10; the production registry intentionally gives TELEOP a higher
        # class, which is tested separately by the priority-selection case.
        arbiter = CommandArbiter(
            (SourceRule("trajectory_controller", (10,)), SourceRule("controlled_teleop", (10,)))
        )
        result = arbiter.select(
            (second, first), expected_epoch=self.epoch,
            readiness_lease=self.readiness(), execution_lease=self.execution(("trajectory_controller", "controlled_teleop")),
            now_ros_ns=self.now_ros, now_steady_ns=self.now_steady,
        )
        self.assertIsNotNone(result.selected)
        self.assertEqual(result.selected.source, "controlled_teleop")

    def test_producer_restart_and_replay_are_rejected(self) -> None:
        arbiter = self.arbiter()
        kwargs = dict(expected_epoch=self.epoch, readiness_lease=self.readiness(), execution_lease=self.execution(), now_ros_ns=self.now_ros, now_steady_ns=self.now_steady)
        self.assertIsNotNone(arbiter.select((self.candidate(),), **kwargs).selected)
        restarted = self.candidate(sequence=2, boot=u(77))
        self.assertIsNone(arbiter.select((restarted,), **kwargs).selected)
        replay = self.candidate(sequence=1)
        self.assertIsNone(arbiter.select((replay,), **kwargs).selected)


class SafetyPermitTests(Fixture):
    def inputs(self, **changes) -> SafetyInputs:
        values = dict(
            epoch=self.epoch, clock_healthy=True, vehicle_state_fresh=True,
            vehicle_state_safe=True, work_state_fresh=True, work_state_safe=True,
            localization_safe=True, obstacles_safe=True, hazards_safe=True,
            external_watchdogs_healthy=True, physical_estop_known=True,
            physical_estop_active=False,
        )
        values.update(changes)
        return SafetyInputs(**values)

    def test_monitor_does_not_require_readiness_and_denies_hazard_fault(self) -> None:
        decision, permit = evaluate_safety(
            self.inputs(hazards_safe=False),
            motion_limits=self.vehicle_limits(),
            work_limits=WorkLimitValues(2, True, 2, 1.0, 0.0, 0.0, True, 1),
        )
        self.assertFalse(decision.accepted)
        self.assertEqual(permit.decision, PERMIT_DENY)
        self.assertTrue(any(item.source == "hazards" for item in permit.faults))

    def test_complete_independent_evidence_allows(self) -> None:
        decision, permit = evaluate_safety(
            self.inputs(), motion_limits=self.vehicle_limits(),
            work_limits=WorkLimitValues(2, True, 2, 1.0, 0.0, 0.0, True, 1),
        )
        self.assertTrue(decision.accepted)
        self.assertEqual(permit.decision, PERMIT_ALLOW)

    def test_estop_denies(self) -> None:
        decision, permit = evaluate_safety(
            self.inputs(physical_estop_active=True), motion_limits=self.vehicle_limits(),
            work_limits=WorkLimitValues(2, True, 2, 1.0, 0.0, 0.0, True, 1),
        )
        self.assertFalse(decision.accepted)
        self.assertEqual((decision.domain, decision.code), ("SAFETY", 5))
        self.assertEqual(permit.decision, PERMIT_DENY)

    def test_unknown_estop_state_denies(self) -> None:
        decision, permit = evaluate_safety(
            self.inputs(physical_estop_known=False),
            motion_limits=self.vehicle_limits(),
            work_limits=WorkLimitValues(2, True, 2, 1.0, 0.0, 0.0, True, 1),
        )
        self.assertFalse(decision.accepted)
        self.assertEqual((decision.domain, decision.code), ("SAFETY", 5))
        self.assertEqual(permit.decision, PERMIT_DENY)


class GateTests(Fixture):
    def permit_message(self) -> SafetyPermit:
        message = SafetyPermit()
        set_context(
            message.lease.context,
            run_id=self.epoch.run_id,
            producer_boot_id=u(130),
            channel_session_id=self.epoch.channel_session_id,
            sequence=1,
            source="safety_monitor",
        )
        message.lease.lease_id = uuid_to_msg(u(30))
        message.lease.revoked = False
        set_result(
            message.lease.revoke_status,
            success=True,
            domain="COMMON",
            code=0,
            detail="active safety permit",
        )
        message.decision = SafetyPermit.ALLOW
        message.motion_limits.valid_fields = 63
        message.motion_limits.max_forward_speed_mps = 1.0
        message.motion_limits.max_reverse_speed_mps = 0.5
        message.motion_limits.max_acceleration_mps2 = 0.8
        message.motion_limits.max_deceleration_mps2 = 1.5
        message.motion_limits.max_front_wheel_angle_rad = 0.65
        message.motion_limits.max_front_wheel_angle_rate_radps = 1.0
        return message

    def test_permit_renewal_only_rechecks_changed_safety_semantics(self) -> None:
        previous_message = self.permit_message()
        current_message = copy.deepcopy(previous_message)
        current_message.lease.context.sequence += 1
        previous = ReceivedMessage(previous_message, 1_000, 2_000)
        current = ReceivedMessage(current_message, 1_010, 2_010)

        self.assertFalse(_permit_semantics_changed(previous, current))

        revoked = copy.deepcopy(current_message)
        revoked.lease.revoked = True
        self.assertTrue(
            _permit_semantics_changed(
                previous,
                ReceivedMessage(revoked, 1_010, 2_010),
            )
        )

        limited = copy.deepcopy(current_message)
        limited.motion_limits.max_forward_speed_mps = 0.2
        self.assertTrue(
            _permit_semantics_changed(
                previous,
                ReceivedMessage(limited, 1_010, 2_010),
            )
        )

    def selected(self, *, backend: uuid.UUID = u(3), stale: bool = False) -> SelectedVehicleValues:
        return SelectedVehicleValues(
            producer_boot_id=u(70), epoch=self.epoch, sequence=1,
            command_id=u(71), origin_command_id=u(72), selected_source="trajectory_controller",
            backend_session_id=backend, execution_authorization_id=u(20),
            generated_ros_ns=950, max_transport_age_ns=200, valid_for_ns=100,
            received_ros_ns=960, received_steady_ns=1_950 if not stale else 1_800,
            payload=self.vehicle_command(),
        )

    def test_vehicle_requires_three_leases_and_backend_session(self) -> None:
        result = authorize_vehicle(
            self.selected(), expected_epoch=self.epoch, expected_backend_session_id=u(3),
            readiness_lease=self.readiness(), execution_lease=self.execution(), permit=self.permit(),
            vehicle_limits=self.vehicle_limits(), vehicle_config=self.vehicle_config(),
            now_ros_ns=self.now_ros, now_steady_ns=self.now_steady,
        )
        self.assertTrue(result.accepted)
        # The selected command expires first: origin age 50 ns plus 10 ns of
        # pre-gate residency leaves 40 ns at the final gate.
        self.assertEqual(result.expires_at_steady_ns, 2_040)
        missing = authorize_vehicle(
            self.selected(), expected_epoch=self.epoch, expected_backend_session_id=u(3),
            readiness_lease=self.readiness(), execution_lease=self.execution(), permit=None,
            vehicle_limits=self.vehicle_limits(), vehicle_config=self.vehicle_config(),
            now_ros_ns=self.now_ros, now_steady_ns=self.now_steady,
        )
        self.assertFalse(missing.accepted)

    def test_wrong_backend_session_is_rejected(self) -> None:
        result = authorize_vehicle(
            self.selected(backend=u(99)), expected_epoch=self.epoch, expected_backend_session_id=u(3),
            readiness_lease=self.readiness(), execution_lease=self.execution(), permit=self.permit(),
            vehicle_limits=self.vehicle_limits(), vehicle_config=self.vehicle_config(),
            now_ros_ns=self.now_ros, now_steady_ns=self.now_steady,
        )
        self.assertEqual((result.domain, result.code), ("BACKEND", 1))

    def test_selected_hop_expiry_is_checked(self) -> None:
        result = authorize_vehicle(
            self.selected(stale=True), expected_epoch=self.epoch, expected_backend_session_id=u(3),
            readiness_lease=self.readiness(), execution_lease=self.execution(), permit=self.permit(),
            vehicle_limits=self.vehicle_limits(), vehicle_config=self.vehicle_config(),
            now_ros_ns=self.now_ros, now_steady_ns=self.now_steady,
        )
        self.assertFalse(result.accepted)
        self.assertEqual(result.cause, SafetyDecisionCause.COMMAND_TIMING)

    def test_forwarded_selection_age_does_not_create_a_second_stop_boundary(self) -> None:
        selected = self.selected(stale=True)
        result = authorize_vehicle(
            selected, expected_epoch=self.epoch, expected_backend_session_id=u(3),
            readiness_lease=self.readiness(), execution_lease=self.execution(), permit=self.permit(),
            vehicle_limits=self.vehicle_limits(), vehicle_config=self.vehicle_config(),
            now_ros_ns=self.now_ros, now_steady_ns=self.now_steady,
        )
        self.assertTrue(
            _forwarded_selection_timing_is_backend_owned(
                result,
                selected.command_id,
                (selected.command_id, u(20), u(30)),
            )
        )
        self.assertFalse(
            _forwarded_selection_timing_is_backend_owned(
                result,
                selected.command_id,
                (u(999), u(20), u(30)),
            )
        )

        backend_mismatch = authorize_vehicle(
            selected, expected_epoch=self.epoch, expected_backend_session_id=u(99),
            readiness_lease=self.readiness(), execution_lease=self.execution(), permit=self.permit(),
            vehicle_limits=self.vehicle_limits(), vehicle_config=self.vehicle_config(),
            now_ros_ns=self.now_ros, now_steady_ns=self.now_steady,
        )
        self.assertFalse(
            _forwarded_selection_timing_is_backend_owned(
                backend_mismatch,
                selected.command_id,
                (selected.command_id, u(20), u(30)),
            )
        )

    def test_vehicle_permit_can_only_tighten_speed(self) -> None:
        permit = self.permit()
        limited = PermitEvidence(
            permit.lease, PERMIT_ALLOW,
            MotionLimitValues(63, 0.2, 0.5, 0.8, 1.5, 0.65, 1.0),
            permit.work_limits,
        )
        result = authorize_vehicle(
            self.selected(), expected_epoch=self.epoch, expected_backend_session_id=u(3),
            readiness_lease=self.readiness(), execution_lease=self.execution(), permit=limited,
            vehicle_limits=self.vehicle_limits(), vehicle_config=self.vehicle_config(),
            now_ros_ns=self.now_ros, now_steady_ns=self.now_steady,
        )
        self.assertFalse(result.accepted)
        self.assertEqual(result.domain, "BACKEND")

    def test_work_requires_work_enable(self) -> None:
        permit = self.permit(work_enable=False)
        command = WorkCommandValues(1 | 2 | 4 | 32, "sim_cleaner", True, 1, 0.5, 0.0, 0.0, True, 1)
        config = WorkValidationConfig("sim_cleaner", (0, 1), 1 | 2 | 4 | 32, 1.0, 0.0, 0.0)
        work_candidate = self.candidate("work_device_coordinator")
        work_candidate = CandidateValues(**{**work_candidate.__dict__, "payload": command})
        result = authorize_work(
            work_candidate, expected_epoch=self.epoch, expected_backend_session_id=u(3),
            readiness_lease=self.readiness(), execution_lease=self.execution(("work_device_coordinator",)), permit=permit,
            work_limits=permit.work_limits, work_config=config,
            now_ros_ns=self.now_ros, now_steady_ns=self.now_steady,
        )
        self.assertEqual((result.domain, result.code), ("SAFETY", 4))


class ResetAndRearmTests(Fixture):
    def reset_request(self, *, source: str = "maintenance_gateway", revision: int = 1) -> ResetRequestValues:
        return ResetRequestValues(
            request_id=u(80),
            epoch=self.epoch,
            producer_boot_id=u(81),
            sequence=1,
            source=source,
            subject_id="operator-1",
            authz_context_id="authz-1",
            fault_or_latch_id="protective_stop",
            expected_safety_revision=revision,
            reason="fault source independently confirmed clear",
        )

    def reset_conditions(self, **changes) -> ResetConditions:
        values = dict(
            expected_epoch=self.epoch,
            active_fault_ids=(),
            vehicle_stopped=True,
            work_device_safe=True,
            physical_estop_known=True,
            physical_estop_active=False,
        )
        values.update(changes)
        return ResetConditions(**values)

    def test_reset_rejects_active_fault_and_accepts_only_safe_clear(self) -> None:
        registry = SafetyLatchRegistry(("authorized_operator_gateway", "maintenance_gateway"))
        registry.latch(LatchedFaultValues("protective_stop", "SAFETY", 2, "test latch"))
        denied = registry.reset(
            self.reset_request(),
            self.reset_conditions(active_fault_ids=("protective_stop",)),
        )
        self.assertEqual((denied.domain, denied.code), ("SAFETY", 2))
        accepted = registry.reset(self.reset_request(), self.reset_conditions())
        self.assertTrue(accepted.accepted)
        self.assertEqual(registry.revision, 2)
        self.assertEqual(registry.faults, ())

    def test_reset_rejects_wrong_revision_and_unauthorized_source(self) -> None:
        registry = SafetyLatchRegistry(("authorized_operator_gateway", "maintenance_gateway"))
        registry.latch(LatchedFaultValues("protective_stop", "SAFETY", 2, "test latch"))
        conflict = registry.reset(self.reset_request(revision=0), self.reset_conditions())
        self.assertEqual((conflict.domain, conflict.code), ("COMMON", 4))
        unauthorized = registry.reset(
            self.reset_request(source="unknown_gateway"),
            self.reset_conditions(),
        )
        self.assertEqual((unauthorized.domain, unauthorized.code), ("COMMON", 5))

    def test_reset_rejects_motion_work_and_unknown_estop(self) -> None:
        conditions = (
            self.reset_conditions(vehicle_stopped=False),
            self.reset_conditions(work_device_safe=False),
            self.reset_conditions(physical_estop_known=False),
        )
        expected = (("SAFETY", 3), ("SAFETY", 4), ("SAFETY", 5))
        for item, code in zip(conditions, expected):
            registry = SafetyLatchRegistry(("maintenance_gateway",))
            registry.latch(LatchedFaultValues("protective_stop", "SAFETY", 2, "test latch"))
            decision = registry.reset(self.reset_request(), item)
            self.assertEqual((decision.domain, decision.code), code)

    def test_rearm_requires_a_different_execution_lease(self) -> None:
        guard = ExplicitRearmGuard()
        old_authorization = u(90)
        new_authorization = u(91)
        guard.inhibit(old_authorization)
        self.assertFalse(guard.permits(old_authorization))
        self.assertTrue(guard.permits(new_authorization))
        self.assertTrue(guard.permits(new_authorization))

if __name__ == "__main__":
    unittest.main()
