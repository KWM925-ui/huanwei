from __future__ import annotations

import unittest
import uuid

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
    SelectedVehicleValues,
    SourceRule,
    authorize_vehicle,
    authorize_work,
    evaluate_safety,
)


def u(number: int) -> uuid.UUID:
    return uuid.UUID(int=number)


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
