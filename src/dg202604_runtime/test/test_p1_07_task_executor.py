from __future__ import annotations

import unittest
import uuid

from dg202604_runtime.core.mission_plan import MissionPlanIdentity
from dg202604_runtime.core.task_executor import (
    TaskEdgeSpec,
    TaskExecutorCore,
    TaskGoalSpec,
    TaskMapIdentity,
    TaskPlanSpec,
    TaskStepSpec,
)


def u(number: int) -> uuid.UUID:
    return uuid.UUID(int=number)


class TaskExecutorCoreTests(unittest.TestCase):
    """验证 P1-07 只读计划、幂等和未接入动作的默认拒绝。"""

    def setUp(self) -> None:
        self.run_id = u(100)
        self.channel_id = u(101)
        self.plan_identity = MissionPlanIdentity(
            u(1), 1, "sha256:" + "1" * 64
        )
        self.map_identity = TaskMapIdentity(
            u(2), 1, "map", "sha256:" + "2" * 64
        )
        self.wait = TaskStepSpec(u(10), 0, 4, wait_timeout_ns=1_000_000)
        self.return_home = TaskStepSpec(u(11), 1, 5)
        self.plan = TaskPlanSpec(
            self.plan_identity,
            self.map_identity,
            "P1-FIXTURE-1",
            (self.wait, self.return_home),
            (
                TaskEdgeSpec(u(10), u(11), 1, False, 1),
                TaskEdgeSpec(u(11), u(0), 1, True, 1),
            ),
        )
        self.goal = TaskGoalSpec(
            u(50),
            self.plan_identity,
            self.map_identity,
            "P1-FIXTURE-1",
            self.run_id,
            self.channel_id,
        )
        self.core = TaskExecutorCore()

    def test_admit_requires_current_session_and_exact_plan_identity(self) -> None:
        stale = self.core.admit(
            self.goal,
            self.plan,
            run_id=u(999),
            channel_session_id=self.channel_id,
        )
        self.assertFalse(stale.accepted)
        self.assertEqual((stale.domain, stale.code), ("TRANSPORT", 1))

        wrong_plan = TaskGoalSpec(
            self.goal.mission_id,
            MissionPlanIdentity(u(3), 1, "sha256:" + "3" * 64),
            self.map_identity,
            self.goal.policy_version,
            self.run_id,
            self.channel_id,
        )
        mismatch = self.core.admit(
            wrong_plan,
            self.plan,
            run_id=self.run_id,
            channel_session_id=self.channel_id,
        )
        self.assertFalse(mismatch.accepted)
        self.assertEqual((mismatch.domain, mismatch.code), ("MISSION", 4))

    def test_same_goal_replays_without_second_execution_and_conflict_is_rejected(self) -> None:
        first = self.core.admit(
            self.goal,
            self.plan,
            run_id=self.run_id,
            channel_session_id=self.channel_id,
        )
        replay = self.core.admit(
            self.goal,
            self.plan,
            run_id=self.run_id,
            channel_session_id=self.channel_id,
        )
        self.assertTrue(first.accepted)
        self.assertTrue(replay.accepted)
        self.assertTrue(replay.replayed)

        changed = TaskGoalSpec(
            self.goal.mission_id,
            self.goal.plan_identity,
            self.map_identity,
            "different-policy",
            self.run_id,
            self.channel_id,
        )
        conflict = self.core.admit(
            changed,
            self.plan,
            run_id=self.run_id,
            channel_session_id=self.channel_id,
        )
        self.assertFalse(conflict.accepted)
        self.assertEqual((conflict.domain, conflict.code), ("MISSION", 4))

    def test_unimplemented_step_never_reports_success(self) -> None:
        accepted = self.core.admit(
            self.goal,
            self.plan,
            run_id=self.run_id,
            channel_session_id=self.channel_id,
        )
        self.assertTrue(accepted.accepted)
        ready = self.core.begin_step(self.goal.mission_id, self.plan, self.wait)
        self.assertTrue(ready.accepted)
        advanced = self.core.complete_step(self.goal.mission_id, self.plan, self.wait)
        self.assertTrue(advanced.accepted)
        unsupported = self.core.begin_step(
            self.goal.mission_id, self.plan, self.return_home
        )
        self.assertFalse(unsupported.accepted)
        self.assertEqual((unsupported.domain, unsupported.code), ("MISSION", 6))

    def test_ambiguous_graph_is_rejected_before_admission(self) -> None:
        ambiguous = TaskPlanSpec(
            self.plan_identity,
            self.map_identity,
            self.plan.policy_version,
            self.plan.steps,
            self.plan.edges + (TaskEdgeSpec(u(10), u(0), 1, True, 1),),
        )
        decision = self.core.admit(
            self.goal,
            ambiguous,
            run_id=self.run_id,
            channel_session_id=self.channel_id,
        )
        self.assertFalse(decision.accepted)
        self.assertEqual((decision.domain, decision.code), ("MISSION", 6))

    def test_edge_visit_limit_stops_cycles(self) -> None:
        loop_plan = TaskPlanSpec(
            self.plan_identity,
            self.map_identity,
            self.plan.policy_version,
            (self.wait,),
            (TaskEdgeSpec(self.wait.step_id, self.wait.step_id, 1, False, 1),),
        )
        loop_goal = TaskGoalSpec(
            u(51),
            self.plan_identity,
            self.map_identity,
            self.plan.policy_version,
            self.run_id,
            self.channel_id,
        )
        self.assertTrue(
            self.core.admit(
                loop_goal,
                loop_plan,
                run_id=self.run_id,
                channel_session_id=self.channel_id,
            ).accepted
        )
        self.assertTrue(self.core.begin_step(loop_goal.mission_id, loop_plan, self.wait).accepted)
        self.assertTrue(self.core.complete_step(loop_goal.mission_id, loop_plan, self.wait).accepted)
        self.assertTrue(self.core.begin_step(loop_goal.mission_id, loop_plan, self.wait).accepted)
        exceeded = self.core.complete_step(loop_goal.mission_id, loop_plan, self.wait)
        self.assertFalse(exceeded.accepted)
        self.assertEqual((exceeded.domain, exceeded.code), ("MISSION", 6))


if __name__ == "__main__":
    unittest.main()
