from __future__ import annotations

import json
import shutil
import tempfile
import unittest
import uuid
from pathlib import Path

from dg202604_runtime.core.identity_clock import ClockGuard, ClockState, IdentityError, RunSessionAuthority
from dg202604_runtime.core.profile import ProfileConfig, ProfileError, create_lock
from dg202604_runtime.core.readiness import ComponentEvidence, ReadinessGate


WORKSPACE = Path(__file__).resolve().parents[3]
PROFILE_PATH = Path("config/profiles/p1_pc_sil.json")
LOCK_PATH = Path("config/profiles/p1_pc_sil.lock.json")


class SequenceUuidFactory:
    def __init__(self) -> None:
        self.value = 1

    def __call__(self) -> uuid.UUID:
        value = uuid.UUID(int=self.value)
        self.value += 1
        return value


class ProfileTests(unittest.TestCase):
    def test_locked_profile_loads(self) -> None:
        profile = ProfileConfig.load(WORKSPACE, PROFILE_PATH, LOCK_PATH)
        self.assertEqual(profile.profile_name, "PC-SIL")
        self.assertTrue(profile.use_sim_time)
        self.assertEqual(profile.clock_stall_timeout_ns, 500_000_000)

    def test_profile_hash_is_json_order_independent(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            shutil.copytree(WORKSPACE / "config", root / "config")
            profile_path = root / PROFILE_PATH
            value = json.loads(profile_path.read_text(encoding="utf-8"))
            profile_path.write_text(json.dumps(value, sort_keys=True, indent=2) + "\n", encoding="utf-8")
            first = create_lock(root, PROFILE_PATH)["config_hash"]
            profile_path.write_text(json.dumps(value, sort_keys=False, separators=(",", ":")), encoding="utf-8")
            second = create_lock(root, PROFILE_PATH)["config_hash"]
            self.assertEqual(first, second)

    def test_profile_content_drift_is_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            shutil.copytree(WORKSPACE / "config", root / "config")
            path = root / PROFILE_PATH
            value = json.loads(path.read_text(encoding="utf-8"))
            value["clock_policy"]["stall_timeout_ms"] = 501
            path.write_text(json.dumps(value), encoding="utf-8")
            with self.assertRaisesRegex(ProfileError, "profile content hash mismatch"):
                ProfileConfig.load(root, PROFILE_PATH, LOCK_PATH)

    def test_p1_system_time_is_rejected_even_with_new_lock(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            shutil.copytree(WORKSPACE / "config", root / "config")
            path = root / PROFILE_PATH
            value = json.loads(path.read_text(encoding="utf-8"))
            value["clock_policy"]["use_sim_time"] = False
            path.write_text(json.dumps(value), encoding="utf-8")
            with self.assertRaisesRegex(ProfileError, "use_sim_time"):
                create_lock(root, PROFILE_PATH)


class IdentityAndClockTests(unittest.TestCase):
    def setUp(self) -> None:
        self.authority = RunSessionAuthority(SequenceUuidFactory())
        self.identity = self.authority.start_local_run()

    def test_startup_ids_are_nonzero_and_unique(self) -> None:
        ids = {self.identity.run_id, self.identity.producer_boot_id, self.identity.channel_session_id}
        self.assertEqual(len(ids), 3)
        self.assertNotIn(uuid.UUID(int=0), ids)

    def test_reused_uuid_is_rejected(self) -> None:
        repeated = uuid.UUID(int=99)
        with self.assertRaises(IdentityError):
            RunSessionAuthority(lambda: repeated).start_local_run()

    def test_clock_requires_strict_advance(self) -> None:
        guard = ClockGuard(100)
        self.assertEqual(guard.observe(1000, 0, self.identity).state, ClockState.WAITING_FOR_ADVANCE)
        self.assertEqual(guard.observe(1001, 1, self.identity).state, ClockState.HEALTHY)

    def test_stall_boundary_latches_and_needs_new_session(self) -> None:
        guard = ClockGuard(100)
        guard.observe(1000, 0, self.identity)
        guard.observe(1001, 1, self.identity)
        self.assertEqual(guard.tick(100, self.identity).state, ClockState.HEALTHY)
        self.assertEqual(guard.tick(101, self.identity).state, ClockState.STALL_LATCHED)
        self.authority.invalidate_session("clock_stall")
        with self.assertRaisesRegex(RuntimeError, "new channel_session_id"):
            guard.rearm(self.identity)
        new_identity = self.authority.rotate_session("clock_recovered")
        self.assertEqual(guard.rearm(new_identity).state, ClockState.WAITING_FOR_ADVANCE)
        self.assertEqual(guard.observe(2000, 200, new_identity).state, ClockState.WAITING_FOR_ADVANCE)
        self.assertEqual(guard.observe(2001, 201, new_identity).state, ClockState.HEALTHY)

    def test_backjump_requires_new_run_and_session(self) -> None:
        guard = ClockGuard(100)
        guard.observe(1000, 0, self.identity)
        guard.observe(1001, 1, self.identity)
        result = guard.observe(999, 2, self.identity)
        self.assertEqual(result.state, ClockState.BACKJUMP_LATCHED)
        self.assertEqual(result.recovery, "rotate_run_and_session_clear_caches")
        new_session = self.authority.rotate_session("insufficient_recovery")
        with self.assertRaisesRegex(RuntimeError, "new run_id"):
            guard.rearm(new_session)
        new_run = self.authority.rotate_run("clock_backjump")
        self.assertEqual(guard.rearm(new_run).state, ClockState.WAITING_FOR_ADVANCE)

    def test_steady_clock_regression_fails_closed(self) -> None:
        guard = ClockGuard(100)
        guard.observe(1000, 10, self.identity)
        self.assertEqual(guard.tick(9, self.identity).state, ClockState.MODE_INVALID)

    def test_new_session_clears_healthy_clock_observation(self) -> None:
        guard = ClockGuard(100)
        guard.observe(1000, 0, self.identity)
        self.assertEqual(guard.observe(1001, 1, self.identity).state, ClockState.HEALTHY)
        new_identity = self.authority.rotate_session("consumer_restarted")
        self.assertEqual(guard.reset_for_new_session(new_identity).state, ClockState.WAITING_FOR_ADVANCE)
        self.assertEqual(guard.observe(1002, 2, new_identity).state, ClockState.WAITING_FOR_ADVANCE)
        self.assertEqual(guard.observe(1003, 3, new_identity).state, ClockState.HEALTHY)


class ReadinessTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.profile = ProfileConfig.load(WORKSPACE, PROFILE_PATH, LOCK_PATH)

    def setUp(self) -> None:
        self.authority = RunSessionAuthority(SequenceUuidFactory())
        self.identity = self.authority.start_local_run()
        guard = ClockGuard(100)
        guard.observe(1000, 0, self.identity)
        self.clock = guard.observe(1001, 1, self.identity)
        self.gate = ReadinessGate()

    def evidence(self) -> tuple[ComponentEvidence, ...]:
        return tuple(
            ComponentEvidence(
                name=requirement.name,
                lifecycle_state="ACTIVE",
                observed_steady_ns=10,
                max_age_ns=100,
                config_hash=self.profile.config_hash,
                run_id=self.identity.run_id,
                channel_session_id=self.identity.channel_session_id,
                capabilities_verified=requirement.capability_required,
            )
            for requirement in self.profile.required_components
        )

    def test_p1_01_only_infrastructure_remains_fail_closed(self) -> None:
        result = self.gate.evaluate(10, self.profile, self.identity, self.clock)
        self.assertTrue(result.infrastructure_ready)
        self.assertFalse(result.can_accept_start)
        self.assertFalse(result.motion_ready)
        self.assertFalse(result.work_ready)
        self.assertEqual(result.status_code, "COMMON/NOT_READY")

    def test_complete_current_session_evidence_is_ready(self) -> None:
        result = self.gate.evaluate(10, self.profile, self.identity, self.clock, self.evidence())
        self.assertTrue(result.can_accept_start)
        self.assertTrue(result.motion_ready)
        self.assertTrue(result.work_ready)

    def test_active_alone_does_not_imply_ready(self) -> None:
        evidence = list(self.evidence())
        item = evidence[0]
        evidence[0] = ComponentEvidence(**{**item.__dict__, "ready": False})
        result = self.gate.evaluate(10, self.profile, self.identity, self.clock, tuple(evidence))
        self.assertFalse(result.can_accept_start)

    def test_old_session_evidence_is_rejected(self) -> None:
        evidence = list(self.evidence())
        item = evidence[0]
        evidence[0] = ComponentEvidence(**{**item.__dict__, "channel_session_id": uuid.uuid4()})
        result = self.gate.evaluate(10, self.profile, self.identity, self.clock, tuple(evidence))
        self.assertFalse(result.can_accept_start)

    def test_expired_evidence_is_rejected(self) -> None:
        result = self.gate.evaluate(111, self.profile, self.identity, self.clock, self.evidence())
        self.assertFalse(result.can_accept_start)


if __name__ == "__main__":
    unittest.main()
