from __future__ import annotations

import unittest
import uuid

from dg202604_runtime.core.backend import (
    BackendCommandGate,
    CommandEnvelope,
    DecisionKind,
    ExecutorWatchdog,
    MotionLimitValues,
    SessionEpoch,
    VehicleCommandValues,
    VehicleValidationConfig,
    WorkCommandValues,
    WorkLimitValues,
    WorkValidationConfig,
    validate_vehicle_command,
    validate_work_command,
)


def u(number: int) -> uuid.UUID:
    return uuid.UUID(int=number)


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



if __name__ == "__main__":
    unittest.main()
