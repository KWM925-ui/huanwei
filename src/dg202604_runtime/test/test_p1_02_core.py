from __future__ import annotations

import threading
import unittest
import uuid
from types import MethodType, SimpleNamespace

from dg202604_runtime.core.backend import (
    BackendCommandGate,
    CommandEnvelope,
    DecisionKind,
    ExecutorWatchdog,
    HeartbeatStartupGate,
    MotionLimitValues,
    SessionEpoch,
    VehicleCommandValues,
    VehicleLeaseExpiryAction,
    VehicleValidationConfig,
    WorkCommandValues,
    WorkLimitValues,
    WorkValidationConfig,
    validate_vehicle_command,
    validate_work_command,
    vehicle_lease_expiry_action,
)
from dg202604_runtime.core.vehicle_adapter import to_gazebo_ackermann_intent
from dg202604_runtime.core.vehicle_adapter import WheelOdometryIntegrator
from dg202604_runtime.nodes.watchdog_nodes import (
    INACTIVE_STARTUP_QUALIFICATION_NS,
    SimExecutorWatchdogs,
)
from dg202604_runtime.nodes.backend_nodes import (
    BackendLifecycleNode,
    SimVehicleBackend,
    _future_command_can_wait_for_clock,
)
from dg202604_interfaces.msg import (
    AuthorizedVehicleCommand,
    VehicleCommandAck,
    VehicleMotionCommand,
)
from dg202604_runtime.nodes.common import (
    set_context,
    set_freshness,
    set_result,
    uuid_from_msg,
    uuid_to_msg,
)
from rosgraph_msgs.msg import Clock as ClockMessage


def u(number: int) -> uuid.UUID:
    return uuid.UUID(int=number)


class BackendSourceClockTests(unittest.TestCase):
    def test_explicit_clock_observation_wins_over_lagging_rclpy_clock(self) -> None:
        harness = SimpleNamespace(
            _latest_observed_sim_clock_ns=1_230_000_000,
            get_clock=lambda: SimpleNamespace(
                now=lambda: SimpleNamespace(nanoseconds=1_170_000_000)
            ),
        )

        self.assertEqual(
            BackendLifecycleNode._source_ros_now_ns(harness),
            1_230_000_000,
        )

    def test_non_vehicle_backend_still_records_every_clock_sample(self) -> None:
        harness = SimpleNamespace(
            _steady_clock=SimpleNamespace(
                now=lambda: SimpleNamespace(nanoseconds=10_000_000)
            ),
            _clock_observation_lock=threading.Lock(),
            _last_clock_observation_steady_ns=9_000_000,
            _latest_observed_sim_clock_ns=None,
            _previous_observed_sim_clock_ns=None,
            _gazebo_io_enabled=False,
        )
        message = ClockMessage()
        message.clock.sec = 2
        message.clock.nanosec = 30_000_000

        BackendLifecycleNode._on_sim_clock(harness, message)

        self.assertEqual(harness._latest_observed_sim_clock_ns, 2_030_000_000)

    def test_state_stamp_uses_previous_frame_when_local_clock_lags(self) -> None:
        harness = SimpleNamespace(
            _latest_observed_sim_clock_ns=1_230_000_000,
            _previous_observed_sim_clock_ns=1_210_000_000,
            get_clock=lambda: SimpleNamespace(
                now=lambda: SimpleNamespace(nanoseconds=1_170_000_000)
            ),
        )

        self.assertEqual(
            BackendLifecycleNode._state_source_stamp_ns(harness),
            1_210_000_000,
        )

    def test_state_stamp_never_exceeds_latest_observed_frame(self) -> None:
        harness = SimpleNamespace(
            _latest_observed_sim_clock_ns=1_230_000_000,
            _previous_observed_sim_clock_ns=1_210_000_000,
            get_clock=lambda: SimpleNamespace(
                now=lambda: SimpleNamespace(nanoseconds=1_250_000_000)
            ),
        )

        self.assertEqual(
            BackendLifecycleNode._state_source_stamp_ns(harness),
            1_230_000_000,
        )


class BackendGateTests(unittest.TestCase):
    def setUp(self) -> None:
        self.epoch = SessionEpoch(u(1), u(2))
        self.backend_session = u(3)
        self.gate = BackendCommandGate(
            backend_session_id=self.backend_session,
            expected_source="safety_gate",
            max_origin_age_ns=120,
            valid_for_cap_ns=100,
        )
        self.gate.bind_session(self.epoch)

    def envelope(self, *, sequence: int = 1, command_id: uuid.UUID | None = None, boot: uuid.UUID | None = None, **changes) -> CommandEnvelope:
        values = dict(
            schema_version=(1, 0, 0),
            run_id=self.epoch.run_id,
            producer_boot_id=boot or u(4),
            channel_session_id=self.epoch.channel_session_id,
            sequence=sequence,
            source="safety_gate",
            command_id=command_id or u(10 + sequence),
            target_backend_session_id=self.backend_session,
            critical_authorization_ids=(u(20), u(21), u(22)),
            generated_ros_ns=900,
            max_transport_age_ns=120,
            valid_for_ns=100,
            time_quality_valid=True,
            authorization_succeeded=True,
        )
        values.update(changes)
        return CommandEnvelope(**values)

    def test_accepts_current_fresh_monotonic_command(self) -> None:
        result = self.gate.evaluate(self.envelope(), now_ros_ns=950, now_steady_ns=1_000)
        self.assertEqual(result.kind, DecisionKind.ACCEPTED)
        # The command was generated 50 ns before backend admission.  That age
        # is already consumed and must not be granted again at this hop.
        self.assertEqual(result.expires_at_steady_ns, 1_050)

    def test_valid_for_cannot_be_refreshed_at_backend_hop(self) -> None:
        expired = self.gate.evaluate(
            self.envelope(generated_ros_ns=850),
            now_ros_ns=950,
            now_steady_ns=1_000,
        )
        self.assertEqual(expired.kind, DecisionKind.EXPIRED)
        self.assertIn("valid_for elapsed", expired.detail)

    def test_rejects_old_session_and_backend(self) -> None:
        old = self.gate.evaluate(
            self.envelope(run_id=u(99)), now_ros_ns=950, now_steady_ns=1_000
        )
        self.assertEqual((old.domain, old.code), ("BACKEND", 1))
        wrong_backend = self.gate.evaluate(
            self.envelope(target_backend_session_id=u(88), sequence=2),
            now_ros_ns=950,
            now_steady_ns=1_001,
        )
        self.assertEqual((wrong_backend.domain, wrong_backend.code), ("BACKEND", 1))

    def test_rejects_stale_and_invalid_authorization(self) -> None:
        stale = self.gate.evaluate(
            self.envelope(generated_ros_ns=700), now_ros_ns=950, now_steady_ns=1_000
        )
        self.assertEqual(stale.kind, DecisionKind.EXPIRED)
        denied = self.gate.evaluate(
            self.envelope(sequence=2, authorization_succeeded=False),
            now_ros_ns=950,
            now_steady_ns=1_001,
        )
        self.assertEqual(denied.kind, DecisionKind.REJECTED)

    def test_future_command_remains_rejected_until_a_bounded_clock_wait(self) -> None:
        """负 origin-age 仍由 core gate 拒绝，节点只能等原始 age 预算内的时钟。"""

        future = self.envelope(generated_ros_ns=1_020)
        decision = self.gate.evaluate(
            future,
            now_ros_ns=1_000,
            now_steady_ns=2_000,
        )
        self.assertEqual(decision.kind, DecisionKind.EXPIRED)
        self.assertTrue(
            _future_command_can_wait_for_clock(
                decision=decision,
                envelope=future,
                gate=self.gate,
                now_ros_ns=1_000,
            )
        )

        outside_original_age_bound = self.envelope(
            generated_ros_ns=1_050,
            max_transport_age_ns=40,
            valid_for_ns=100,
        )
        outside_decision = self.gate.evaluate(
            outside_original_age_bound,
            now_ros_ns=1_000,
            now_steady_ns=2_001,
        )
        self.assertEqual(outside_decision.kind, DecisionKind.EXPIRED)
        self.assertFalse(
            _future_command_can_wait_for_clock(
                decision=outside_decision,
                envelope=outside_original_age_bound,
                gate=self.gate,
                now_ros_ns=1_000,
            )
        )

    def test_rejects_duplicate_sequence_and_producer_restart(self) -> None:
        first = self.gate.evaluate(self.envelope(), now_ros_ns=950, now_steady_ns=1_000)
        self.assertTrue(first.accepted)
        duplicate = self.gate.evaluate(
            self.envelope(sequence=1, command_id=u(99)), now_ros_ns=951, now_steady_ns=1_001
        )
        self.assertEqual(duplicate.kind, DecisionKind.SUPERSEDED)
        restarted = self.gate.evaluate(
            self.envelope(sequence=2, boot=u(77)), now_ros_ns=952, now_steady_ns=1_002
        )
        self.assertEqual((restarted.domain, restarted.code), ("BACKEND", 1))

    def test_new_session_clears_replay_and_boot_binding(self) -> None:
        self.assertTrue(self.gate.evaluate(self.envelope(), now_ros_ns=950, now_steady_ns=1_000).accepted)
        self.gate.bind_session(SessionEpoch(u(5), u(6)))
        result = self.gate.evaluate(
            self.envelope(run_id=u(5), channel_session_id=u(6), sequence=1, boot=u(77)),
            now_ros_ns=950,
            now_steady_ns=1_100,
        )
        self.assertTrue(result.accepted)


class DeferredFutureCommandAckTests(unittest.TestCase):
    """等待槽替换必须为被取代命令保留可关联的终态 ACK。"""

    def setUp(self) -> None:
        self.acks = []
        self.backend = SimpleNamespace(
            _gate=SimpleNamespace(valid_for_cap_ns=100),
            _deferred_future_command=None,
        )
        self.backend._publish_ack = (
            lambda message, status, decision: self.acks.append(
                (message, status, decision)
            )
        )
        self.backend._pending_command_blocks_incoming = MethodType(
            SimVehicleBackend._pending_command_blocks_incoming,
            self.backend,
        )

    @staticmethod
    def _future_message(
        *, sequence: int, command_number: int
    ) -> AuthorizedVehicleCommand:
        message = AuthorizedVehicleCommand()
        message.metadata.context.producer_boot_id = uuid_to_msg(u(71))
        message.metadata.context.sequence = sequence
        message.metadata.command_id = uuid_to_msg(u(command_number))
        message.origin_command_id = uuid_to_msg(u(command_number + 100))
        return message

    def test_newer_pending_sequence_supersedes_old_command_with_its_own_ack(
        self,
    ) -> None:
        first = self._future_message(sequence=1, command_number=81)
        second = self._future_message(sequence=2, command_number=82)
        envelope = SimpleNamespace(valid_for_ns=90)

        self.assertTrue(
            SimVehicleBackend._defer_future_command(
                self.backend,
                message=first,
                envelope=envelope,
                now_steady_ns=1_000,
            )
        )
        self.assertTrue(
            SimVehicleBackend._defer_future_command(
                self.backend,
                message=second,
                envelope=envelope,
                now_steady_ns=1_001,
            )
        )

        self.assertEqual(len(self.acks), 1)
        acknowledged, status, decision = self.acks[0]
        self.assertEqual(status, VehicleCommandAck.SUPERSEDED)
        self.assertEqual(decision.kind, DecisionKind.SUPERSEDED)
        self.assertEqual(uuid_from_msg(acknowledged.metadata.command_id), u(81))
        self.assertEqual(uuid_from_msg(acknowledged.origin_command_id), u(181))
        pending = self.backend._deferred_future_command
        self.assertIsNotNone(pending)
        assert pending is not None
        self.assertEqual(uuid_from_msg(pending.message.metadata.command_id), u(82))


class DeferredFutureStopTests(unittest.TestCase):
    """未来 STOP 必须先零输出，再按原 lease 完成终态校验。"""

    def setUp(self) -> None:
        self.epoch = SessionEpoch(u(1), u(2))
        self.backend_session = u(3)
        gate = BackendCommandGate(
            backend_session_id=self.backend_session,
            expected_source="safety_gate",
            max_origin_age_ns=120_000_000,
            valid_for_cap_ns=100_000_000,
        )
        gate.bind_session(self.epoch)
        self.acks = []
        self.outputs = []
        self.states = []
        self.applied = []
        self.stop_failures = []
        self.backend = SimpleNamespace(
            _active=True,
            _fault_latched=False,
            _gate=gate,
            _deferred_future_command=None,
            _blocked_motion_execution_id=uuid.UUID(int=0),
            _config=VehicleValidationConfig(
                1.0,
                0.5,
                0.8,
                1.5,
                0.65,
                1.0,
                (2, 3, 4),
                (0, 1, 2, 3),
            ),
            _limits=MotionLimitValues(63, 1.0, 0.5, 0.8, 1.5, 0.65, 1.0),
            _speed_mps=0.3,
            _acceleration_mps2=0.0,
            _front_wheel_angle_rad=0.1,
            _gear=VehicleMotionCommand.GEAR_DRIVE,
            _motion_mode=0,
            _active_message=object(),
            _command_deadline_ns=9_999,
            _status=(True, "COMMON", 0, "running"),
            _backend_state="EXECUTING",
            _last_safe_command_ns=None,
        )
        self.backend._publish_ack = (
            lambda message, status, decision: self.acks.append(
                (message, status, decision)
            )
        )
        self.backend._publish_gazebo_command = (
            lambda speed, steering: self.outputs.append((speed, steering))
        )
        self.backend._publish_state = lambda: self.states.append(self.backend._status)
        self.backend._apply_command = (
            lambda message, decision: self.applied.append((message, decision))
        )
        self.backend._enter_stopping = (
            lambda reason: self.stop_failures.append(reason)
        )
        for name in (
            "_motion_command_blocked",
            "_pending_command_blocks_incoming",
            "_defer_future_command",
            "_hold_deferred_stop",
            "_expire_deferred_future_command",
            "_drain_deferred_future_command",
            "_handle_command",
        ):
            setattr(
                self.backend,
                name,
                MethodType(getattr(SimVehicleBackend, name), self.backend),
            )

    def _message(
        self,
        *,
        sequence: int,
        command_number: int,
        stamp_ns: int,
        stop: bool,
    ) -> AuthorizedVehicleCommand:
        message = AuthorizedVehicleCommand()
        set_context(
            message.metadata.context,
            run_id=self.epoch.run_id,
            producer_boot_id=u(4),
            channel_session_id=self.epoch.channel_session_id,
            sequence=sequence,
            source="safety_gate",
        )
        message.metadata.command_id = uuid_to_msg(u(command_number))
        message.origin_command_id = uuid_to_msg(u(command_number + 100))
        message.target_backend_session_id = uuid_to_msg(self.backend_session)
        message.execution_authorization_id = uuid_to_msg(u(20))
        message.safety_permit_id = uuid_to_msg(u(21))
        message.readiness_lease_id = uuid_to_msg(u(22))
        set_freshness(
            message.freshness,
            stamp_ns=stamp_ns,
            max_age_ms=120,
            valid_for_ms=100,
            sim_time=True,
        )
        set_result(
            message.authorization_status,
            success=True,
            domain="COMMON",
            code=0,
            detail="test authorization",
        )
        if stop:
            message.command.valid_fields = (
                VehicleMotionCommand.VALID_LONGITUDINAL_MODE
                | VehicleMotionCommand.VALID_DECELERATION_LIMIT
                | VehicleMotionCommand.VALID_STOP_MODE
            )
            message.command.longitudinal_mode = (
                VehicleMotionCommand.LONGITUDINAL_STOP
            )
            message.command.deceleration_limit_mps2 = 1.0
            message.command.stop_mode = VehicleMotionCommand.STOP_MAX_AVAILABLE_BRAKE
        else:
            message.command.valid_fields = (
                VehicleMotionCommand.VALID_LONGITUDINAL_MODE
                | VehicleMotionCommand.VALID_TARGET_SPEED
                | VehicleMotionCommand.VALID_GEAR
            )
            message.command.longitudinal_mode = (
                VehicleMotionCommand.LONGITUDINAL_SPEED
            )
            message.command.target_speed_mps = 0.2
            message.command.gear = VehicleMotionCommand.GEAR_DRIVE
        return message

    def test_future_stop_holds_zero_blocks_motion_then_applies_after_clock(self) -> None:
        future_stop = self._message(
            sequence=1,
            command_number=81,
            stamp_ns=1_020_000_000,
            stop=True,
        )
        self.backend._handle_command(
            future_stop,
            now_ros_ns=1_000_000_000,
            now_steady_ns=2_000_000_000,
        )

        self.assertEqual(self.outputs[-1], (0.0, 0.0))
        self.assertTrue(self.backend._status[0])
        self.assertEqual(self.backend._backend_state, "STOPPING")
        self.assertIsNotNone(self.backend._deferred_future_command)
        self.assertEqual(self.acks, [])

        late_motion = self._message(
            sequence=2,
            command_number=82,
            stamp_ns=1_000_000_000,
            stop=False,
        )
        self.backend._handle_command(
            late_motion,
            now_ros_ns=1_000_000_000,
            now_steady_ns=2_001_000_000,
        )
        self.assertEqual(self.acks[-1][1], VehicleCommandAck.SUPERSEDED)
        self.assertIn("future STOP", self.acks[-1][2].detail)
        self.assertEqual(self.applied, [])

        self.backend._drain_deferred_future_command(
            now_ros_ns=1_020_000_000,
            now_steady_ns=2_010_000_000,
        )
        self.assertEqual(len(self.applied), 1)
        self.assertEqual(self.acks[-1][1], VehicleCommandAck.APPLIED)
        self.assertTrue(self.acks[-1][2].accepted)
        self.assertIsNone(self.backend._deferred_future_command)

    def test_future_stop_expiry_keeps_fail_closed_and_reports_terminal_ack(self) -> None:
        future_stop = self._message(
            sequence=1,
            command_number=91,
            stamp_ns=1_020_000_000,
            stop=True,
        )
        self.backend._handle_command(
            future_stop,
            now_ros_ns=1_000_000_000,
            now_steady_ns=2_000_000_000,
        )

        self.assertTrue(
            self.backend._expire_deferred_future_command(2_100_000_000)
        )
        self.assertEqual(len(self.stop_failures), 1)
        self.assertIn("lease expiry", self.stop_failures[0])
        self.assertEqual(self.acks[-1][1], VehicleCommandAck.EXPIRED)
        self.assertEqual(self.acks[-1][2].kind, DecisionKind.EXPIRED)
        self.assertIsNone(self.backend._deferred_future_command)

    def test_applied_stop_blocks_same_execution_lease_but_allows_new_lease(self) -> None:
        same_lease_motion = self._message(
            sequence=2,
            command_number=101,
            stamp_ns=1_020_000_000,
            stop=False,
        )
        self.backend._blocked_motion_execution_id = u(20)
        self.backend._backend_state = "READY"

        self.assertTrue(self.backend._motion_command_blocked(same_lease_motion))
        self.assertEqual(self.acks[-1][1], VehicleCommandAck.SUPERSEDED)
        self.assertIn("new execution lease", self.acks[-1][2].detail)

        new_lease_motion = self._message(
            sequence=3,
            command_number=102,
            stamp_ns=1_020_000_000,
            stop=False,
        )
        new_lease_motion.execution_authorization_id = uuid_to_msg(u(23))
        self.assertFalse(self.backend._motion_command_blocked(new_lease_motion))


class CommandValidationTests(unittest.TestCase):
    def vehicle_config(self) -> VehicleValidationConfig:
        return VehicleValidationConfig(1.0, 0.5, 0.8, 1.5, 0.65, 1.0, (2, 3, 4), (0, 1, 2, 3))

    def limits(self) -> MotionLimitValues:
        return MotionLimitValues(63, 1.0, 0.5, 0.8, 1.5, 0.65, 1.0)

    def test_vehicle_speed_requires_explicit_gear_and_signed_consistency(self) -> None:
        valid = VehicleCommandValues(1 | 2 | 128, 1, 0.4, 0.0, 0.0, 0.0, 0.0, 0.0, 3, 0)
        self.assertTrue(validate_vehicle_command(valid, self.limits(), self.vehicle_config()).valid)
        bad_gear = VehicleCommandValues(**{**valid.__dict__, "gear": 4})
        self.assertFalse(validate_vehicle_command(bad_gear, self.limits(), self.vehicle_config()).valid)

    def test_vehicle_acceleration_is_not_silently_accepted_in_p1(self) -> None:
        command = VehicleCommandValues(1 | 4 | 128, 2, 0.0, 0.2, 0.8, 1.5, 0.0, 1.0, 3, 0)
        result = validate_vehicle_command(command, self.limits(), self.vehicle_config())
        self.assertEqual((result.domain, result.code), ("BACKEND", 4))


class VehicleLeaseExpiryTests(unittest.TestCase):
    """租约到期不得把保护性 STOP 与运动命令混为同一故障。"""

    def test_confirmed_stop_retires_without_marking_backend_unhealthy(self) -> None:
        action = vehicle_lease_expiry_action(
            longitudinal_mode=3,
            stopped_confirmed=True,
        )
        self.assertEqual(action, VehicleLeaseExpiryAction.RETIRE_CONFIRMED_STOP)

    def test_motion_or_unconfirmed_stop_remains_fail_closed(self) -> None:
        moving = vehicle_lease_expiry_action(
            longitudinal_mode=1,
            stopped_confirmed=True,
        )
        unconfirmed_stop = vehicle_lease_expiry_action(
            longitudinal_mode=3,
            stopped_confirmed=False,
        )
        self.assertEqual(moving, VehicleLeaseExpiryAction.ENTER_STOPPING)
        self.assertEqual(unconfirmed_stop, VehicleLeaseExpiryAction.ENTER_STOPPING)


class GazeboVehicleAdapterTests(unittest.TestCase):
    """The Gazebo boundary must preserve Ackermann command semantics."""

    def test_speed_maps_to_linear_speed_and_front_wheel_angle(self) -> None:
        result = to_gazebo_ackermann_intent(
            longitudinal_mode=1,
            target_speed_mps=0.4,
            front_wheel_angle_rad=0.2,
            valid_fields=1 | 2 | 32 | 128,
            gear=3,
        )
        self.assertEqual(result.linear_speed_mps, 0.4)
        # Gazebo Humble's Ackermann plugin interprets Twist.angular.z as the
        # tyre steering angle, not the yaw rate used by diff-drive plugins.
        self.assertEqual(result.front_wheel_angle_rad, 0.2)

    def test_stop_is_zero_speed_and_straight(self) -> None:
        result = to_gazebo_ackermann_intent(
            longitudinal_mode=3,
            target_speed_mps=0.0,
            front_wheel_angle_rad=0.4,
            valid_fields=1 | 256,
            gear=2,
        )
        self.assertEqual((result.linear_speed_mps, result.front_wheel_angle_rad), (0.0, 0.0))

    def test_omitted_steering_field_is_zero(self) -> None:
        result = to_gazebo_ackermann_intent(
            longitudinal_mode=1,
            target_speed_mps=-0.2,
            front_wheel_angle_rad=0.4,
            valid_fields=1 | 2 | 128,
            gear=4,
        )
        self.assertEqual(result.front_wheel_angle_rad, 0.0)

    def test_rejects_wrong_gear_and_nonfinite_speed(self) -> None:
        with self.assertRaises(ValueError):
            to_gazebo_ackermann_intent(
                longitudinal_mode=1,
                target_speed_mps=0.2,
                front_wheel_angle_rad=0.0,
                valid_fields=1 | 2 | 128,
                gear=4,
            )
        with self.assertRaises(ValueError):
            to_gazebo_ackermann_intent(
                longitudinal_mode=1,
                target_speed_mps=float("nan"),
                front_wheel_angle_rad=0.0,
                valid_fields=1 | 2 | 128,
                gear=3,
            )

    def test_wheel_integrator_uses_joint_speed_and_steering_only(self) -> None:
        integrator = WheelOdometryIntegrator(wheel_radius_m=0.15, wheelbase_m=0.60)
        first = integrator.update(
            stamp_ns=1_000_000_000,
            rear_left_velocity_radps=2.0,
            rear_right_velocity_radps=2.0,
            front_left_angle_rad=0.0,
            front_right_angle_rad=0.0,
        )
        second = integrator.update(
            stamp_ns=2_000_000_000,
            rear_left_velocity_radps=2.0,
            rear_right_velocity_radps=2.0,
            front_left_angle_rad=0.0,
            front_right_angle_rad=0.0,
        )
        self.assertEqual(first.x_m, 0.0)
        self.assertAlmostEqual(second.speed_mps, 0.3)
        self.assertAlmostEqual(second.x_m, 0.3)
        self.assertEqual(second.y_m, 0.0)

    def test_wheel_integrator_resets_on_clock_regression(self) -> None:
        integrator = WheelOdometryIntegrator(wheel_radius_m=0.15, wheelbase_m=0.60)
        integrator.update(
            stamp_ns=2_000_000_000,
            rear_left_velocity_radps=1.0,
            rear_right_velocity_radps=1.0,
            front_left_angle_rad=0.0,
            front_right_angle_rad=0.0,
        )
        result = integrator.update(
            stamp_ns=1_000_000_000,
            rear_left_velocity_radps=1.0,
            rear_right_velocity_radps=1.0,
            front_left_angle_rad=0.0,
            front_right_angle_rad=0.0,
        )
        self.assertTrue(result.reset_detected)
        self.assertEqual(result.x_m, 0.0)

    def test_work_enable_requires_interlock_revision_and_capacity_stop(self) -> None:
        config = WorkValidationConfig("sim_cleaner", (0, 1), 1 | 2 | 4 | 32, 1.0, 0.0, 0.0)
        limits = WorkLimitValues(2, True, 1 << 1, 1.0, 0.0, 0.0, True, 7)
        valid = WorkCommandValues(1 | 2 | 4 | 32, "sim_cleaner", True, 1, 0.8, 0.0, 0.0, True, 7)
        self.assertTrue(validate_work_command(valid, limits, config).valid)
        bad_revision = WorkCommandValues(**{**valid.__dict__, "required_interlock_revision": 8})
        self.assertFalse(validate_work_command(bad_revision, limits, config).valid)

    def test_work_unknown_capability_is_rejected(self) -> None:
        config = WorkValidationConfig("sim_cleaner", (0, 1), 1 | 2, 1.0, 0.0, 0.0)
        command = WorkCommandValues(1 | 2 | 4 | 32, "sim_cleaner", True, 1, 0.5, 0.0, 0.0, True, 1)
        limits = WorkLimitValues(2, True, 2, 1.0, 0.0, 0.0, True, 1)
        result = validate_work_command(command, limits, config)
        self.assertEqual((result.domain, result.code), ("BACKEND", 4))


class WatchdogTests(unittest.TestCase):
    def test_startup_gate_requires_one_continuous_timeout_window(self) -> None:
        gate = HeartbeatStartupGate(qualification_ns=100, max_gap_ns=100)
        self.assertFalse(gate.observe(1_000))
        self.assertFalse(gate.observe(1_050))
        self.assertTrue(gate.observe(1_100))

    def test_startup_gate_resets_after_large_gap_or_clock_regression(self) -> None:
        gate = HeartbeatStartupGate(qualification_ns=100, max_gap_ns=100)
        self.assertFalse(gate.observe(1_000))
        self.assertFalse(gate.observe(1_050))
        self.assertFalse(gate.observe(1_150))
        self.assertFalse(gate.observe(1_140))
        self.assertFalse(gate.observe(1_200))

    def test_active_first_heartbeat_bypasses_only_startup_qualification(self) -> None:
        # 节点策略对 active/enabled backend 立即喂给正式 watchdog，不能把
        # 1 s 的零输出启动资格窗口挪作运行期超时宽限。
        watchdog = ExecutorWatchdog(150)
        first = watchdog.feed(10_000, active=True)
        self.assertTrue(first.active)
        self.assertFalse(first.tripped)
        self.assertFalse(watchdog.tick(10_149).tripped)
        tripped = watchdog.tick(10_150)
        self.assertTrue(tripped.tripped)
        self.assertFalse(tripped.active)

    def test_unarmed_watchdog_waits_for_explicit_startup_barrier(self) -> None:
        watchdog = ExecutorWatchdog(100)
        self.assertFalse(watchdog.tick(10_000).tripped)
        watchdog.arm(10_000)
        self.assertFalse(watchdog.tick(10_099).tripped)
        self.assertTrue(watchdog.tick(10_100).tripped)

    def test_timeout_latches_and_late_feed_cannot_rearm(self) -> None:
        watchdog = ExecutorWatchdog(100)
        watchdog.arm(0)
        watchdog.feed(10, active=True)
        tripped = watchdog.tick(110)
        self.assertTrue(tripped.tripped)
        self.assertFalse(tripped.active)
        late = watchdog.feed(120, active=True)
        self.assertTrue(late.tripped)
        self.assertFalse(late.active)

    def test_no_first_heartbeat_still_times_out(self) -> None:
        watchdog = ExecutorWatchdog(100)
        watchdog.arm(0)
        self.assertTrue(watchdog.tick(100).tripped)

    def test_clock_regression_trips(self) -> None:
        watchdog = ExecutorWatchdog(100)
        watchdog.arm(10)
        watchdog.feed(20, active=True)
        self.assertTrue(watchdog.tick(19).tripped)

    def test_sim_clock_regression_clears_startup_qualification(self) -> None:
        """新仿真时钟世代不得继承旧世代的 inactive 启动资格。"""

        class Harness:
            pass

        harness = Harness()
        harness._state_lock = threading.RLock()
        harness._last_sim_time_ns = 1_000
        harness._simulation_advanced = True
        harness._vehicle_startup_gate = HeartbeatStartupGate(
            INACTIVE_STARTUP_QUALIFICATION_NS, 150
        )
        harness._work_startup_gate = HeartbeatStartupGate(
            INACTIVE_STARTUP_QUALIFICATION_NS, 300
        )
        # 先让两个旧世代资格门各自积累一段连续输入。
        harness._vehicle_startup_gate.observe(10)
        harness._vehicle_startup_gate.observe(20)
        harness._work_startup_gate.observe(10)
        harness._work_startup_gate.observe(20)
        harness._reset_simulation_epoch = lambda: SimExecutorWatchdogs._reset_simulation_epoch(
            harness
        )

        regression = ClockMessage()
        regression.clock.sec = 0
        regression.clock.nanosec = 500
        SimExecutorWatchdogs._on_clock(harness, regression)

        self.assertFalse(harness._simulation_advanced)
        self.assertEqual(harness._last_sim_time_ns, 500)
        # 回零后第一帧只能重新建立起点，不能直接满足整段资格窗口。
        self.assertFalse(harness._vehicle_startup_gate.observe(1_000))
        self.assertFalse(harness._work_startup_gate.observe(1_000))



if __name__ == "__main__":
    unittest.main()
