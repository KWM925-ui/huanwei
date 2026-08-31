from __future__ import annotations

import unittest
import uuid

from dg202604_runtime.core.mission import (
    CANCEL,
    COMPLETED,
    EXECUTION_COMPLETED,
    EXECUTION_FAILED,
    FAILED,
    IDLE,
    RUNNING,
    START,
    STARTING,
    MissionPlanIdentity,
    MissionRequest,
    MissionSupervisorCore,
)


def u(number: int) -> uuid.UUID:
    return uuid.UUID(int=number)


class MissionSupervisorCoreTests(unittest.TestCase):
    """验证任务状态唯一归属、默认拒绝和幂等边界。"""

    def setUp(self) -> None:
        self.core = MissionSupervisorCore(lambda: u(100))
        self.plan = MissionPlanIdentity(u(10), 1, "sha256:plan-v1")

    def request(self, request_id: int, intent: int = START, **changes) -> MissionRequest:
        values = dict(
            request_id=u(request_id),
            source="operator_gateway",
            subject_id="operator-1",
            authz_context_id="authz-1",
            intent=intent,
            mission_plan=self.plan if intent == START else None,
            target_mission_id=None,
            expected_state_revision=None,
            reason="test",
        )
        values.update(changes)
        return MissionRequest(**values)

    def start(self, request_id: int = 1):
        return self.core.handle(self.request(request_id), can_accept_start=True)

    def test_initial_state_is_idle_and_start_requires_plan(self) -> None:
        self.assertEqual(self.core.snapshot.state, IDLE)
        no_plan = self.core.handle(
            self.request(1, mission_plan=None), can_accept_start=True
        )
        self.assertFalse(no_plan.accepted)
        self.assertEqual((no_plan.domain, no_plan.code), ("MISSION", 3))
        self.assertEqual(self.core.snapshot.state, IDLE)

    def test_start_enters_starting_but_never_fakes_running(self) -> None:
        decision = self.start()
        self.assertTrue(decision.accepted)
        self.assertEqual(decision.snapshot.state, STARTING)
        self.assertEqual(decision.snapshot.overall_progress, 0.0)

    def test_readiness_denial_does_not_create_mission(self) -> None:
        decision = self.core.handle(self.request(1), can_accept_start=False)
        self.assertFalse(decision.accepted)
        self.assertEqual((decision.domain, decision.code), ("MISSION", 2))
        self.assertFalse(decision.snapshot.has_mission)

    def test_state_revision_and_target_mission_are_checked(self) -> None:
        started = self.start()
        mission_id = started.snapshot.mission_id
        stale = self.core.handle(
            self.request(
                2,
                intent=CANCEL,
                target_mission_id=mission_id,
                expected_state_revision=0,
            ),
            can_accept_start=True,
        )
        self.assertFalse(stale.accepted)
        self.assertEqual((stale.domain, stale.code), ("COMMON", 4))
        wrong_target = self.core.handle(
            self.request(3, intent=CANCEL, target_mission_id=u(999)), can_accept_start=True
        )
        self.assertFalse(wrong_target.accepted)
        self.assertEqual((wrong_target.domain, wrong_target.code), ("MISSION", 1))
        self.assertEqual(self.core.snapshot.state, STARTING)

    def test_starting_state_allows_safe_abort_intents(self) -> None:
        started = self.start()
        mission_id = started.snapshot.mission_id
        paused = self.core.handle(
            self.request(2, intent=2, target_mission_id=mission_id), can_accept_start=True
        )
        self.assertFalse(paused.accepted)
        self.assertEqual((paused.domain, paused.code), ("MISSION", 1))
        resumed = self.core.handle(
            self.request(3, intent=3, target_mission_id=mission_id), can_accept_start=True
        )
        self.assertFalse(resumed.accepted)
        self.assertEqual((resumed.domain, resumed.code), ("MISSION", 1))
        stopped = self.core.handle(
            self.request(4, intent=6, target_mission_id=mission_id), can_accept_start=True
        )
        self.assertTrue(stopped.accepted)
        self.assertEqual(stopped.snapshot.state, 8)

    def test_idempotent_replay_returns_original_response(self) -> None:
        first = self.start()
        replay = self.core.handle(self.request(1), can_accept_start=True)
        self.assertTrue(replay.replayed)
        self.assertEqual(replay.snapshot, first.snapshot)
        self.assertEqual(replay.detail, first.detail)
        conflict = self.core.handle(
            self.request(1, reason="changed payload"), can_accept_start=True
        )
        self.assertFalse(conflict.accepted)
        self.assertEqual((conflict.domain, conflict.code), ("COMMON", 4))
        self.assertEqual(self.core.snapshot.state, STARTING)

    def test_executor_handshake_and_result_close_the_business_state(self) -> None:
        started = self.start()
        mission_id = started.snapshot.mission_id

        ready = self.core.executor_ready(mission_id)
        self.assertTrue(ready.accepted)
        self.assertEqual(ready.snapshot.state, RUNNING)

        feedback = self.core.executor_feedback(mission_id, overall_progress=0.4)
        self.assertTrue(feedback.accepted)
        self.assertEqual(self.core.snapshot.overall_progress, 0.4)
        self.assertEqual(self.core.snapshot.state_revision, ready.snapshot.state_revision)

        completed = self.core.executor_result(
            mission_id,
            outcome=EXECUTION_COMPLETED,
            domain='COMMON',
            code=0,
            detail='任务完成',
        )
        self.assertTrue(completed.accepted)
        self.assertEqual(completed.snapshot.state, COMPLETED)
        self.assertEqual(completed.snapshot.overall_progress, 1.0)

    def test_executor_result_rejects_wrong_mission_and_maps_unknown_to_failure(self) -> None:
        started = self.start()
        mission_id = started.snapshot.mission_id
        wrong = self.core.executor_result(
            u(999),
            outcome=EXECUTION_FAILED,
            domain='MISSION',
            code=6,
            detail='错误任务',
        )
        self.assertFalse(wrong.accepted)
        self.assertEqual(self.core.snapshot.state, STARTING)

        self.assertTrue(self.core.executor_ready(mission_id).accepted)
        failed = self.core.executor_result(
            mission_id,
            outcome=99,
            domain='MISSION',
            code=6,
            detail='未知执行结果按失败处理',
        )
        self.assertTrue(failed.accepted)
        self.assertEqual(failed.snapshot.state, FAILED)


if __name__ == "__main__":
    unittest.main()
