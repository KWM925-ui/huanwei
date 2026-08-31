from __future__ import annotations

import threading
import time
import unittest
import uuid

from dg202604_runtime.core.navigation_adapter import (
    NavigationAdapterCore,
    NavigationFeedback,
    NavigationIdentity,
    NavigationOutcome,
    NavigationPose,
    NavigationProviderResult,
    NavigationStepSpec,
)
from dg202604_runtime.core.mission_plan import MissionPlanIdentity
from dg202604_runtime.core.task_executor import TaskMapIdentity


def u(number: int) -> uuid.UUID:
    return uuid.UUID(int=number)


class CountingProvider:
    """测试用 provider：记录调用次数并返回一个明确的成功结果。"""

    def __init__(self) -> None:
        self.calls = 0
        self.feedback_calls = 0

    def execute(self, step, *, feedback, stop_requested):
        del step, stop_requested
        self.calls += 1
        feedback(
            NavigationFeedback(
                phase=3,
                progress=0.75,
                distance_remaining_m=0.2,
                detail="测试 provider 已到达最终对准阶段",
            )
        )
        self.feedback_calls += 1
        return NavigationProviderResult(
            outcome=NavigationOutcome.COMPLETED,
            domain="COMMON",
            code=0,
            detail="测试 provider 完成",
            position_error_m=0.02,
            yaw_error_rad=0.03,
            path_length_m=4.5,
        )


class BlockingProvider:
    """测试适配器单活动约束的可控长任务。"""

    def __init__(self) -> None:
        self.started = threading.Event()
        self.release = threading.Event()
        self.calls = 0

    def execute(self, step, *, feedback, stop_requested):
        del step, feedback
        self.calls += 1
        self.started.set()
        while not self.release.is_set():
            reason = stop_requested()
            if reason is not None:
                return NavigationProviderResult(
                    outcome=(
                        NavigationOutcome.CANCELED
                        if reason == "CANCEL"
                        else NavigationOutcome.SAFETY_STOPPED
                    ),
                    domain="COMMON" if reason == "CANCEL" else "MISSION",
                    code=9 if reason == "CANCEL" else 6,
                    detail="测试 provider 收到停止请求",
                )
            time.sleep(0.001)
        return NavigationProviderResult(
            outcome=NavigationOutcome.COMPLETED,
            domain="COMMON",
            code=0,
            detail="测试 provider 完成",
        )


class NavigationAdapterCoreTests(unittest.TestCase):
    """验证 P1-09 导航适配器的身份、幂等、停止和并发边界。"""

    def setUp(self) -> None:
        self.map_identity = TaskMapIdentity(
            u(2), 1, "map", "sha256:" + "2" * 64
        )
        self.identity = NavigationIdentity(
            mission_id=u(10),
            step_id=u(11),
            task_id=u(12),
            plan_identity=MissionPlanIdentity(
                u(1), 1, "sha256:" + "1" * 64
            ),
            map_identity=self.map_identity,
        )
        self.step = NavigationStepSpec(
            target_pose=NavigationPose(
                frame_id="map",
                x_m=1.0,
                y_m=2.0,
                z_m=0.0,
                qx=0.0,
                qy=0.0,
                qz=0.0,
                qw=1.0,
            ),
            has_named_location=False,
            named_location="",
            position_tolerance_m=0.1,
            yaw_tolerance_rad=0.2,
            unreachable_policy=1,
            strategy_id="p1_test",
        )

    def execute(self, adapter, identity=None, step=None, *, stop_reason=None, feedback=None):
        return adapter.execute(
            identity or self.identity,
            step or self.step,
            feedback=feedback or (lambda _item: None),
            stop_requested=lambda: stop_reason,
        )

    def test_invalid_frame_is_rejected_before_provider(self) -> None:
        provider = CountingProvider()
        wrong_frame = NavigationStepSpec(
            **{**self.step.__dict__, "target_pose": NavigationPose(
                frame_id="odom",
                x_m=1.0,
                y_m=2.0,
                z_m=0.0,
                qx=0.0,
                qy=0.0,
                qz=0.0,
                qw=1.0,
            )}
        )
        execution = self.execute(NavigationAdapterCore(provider), step=wrong_frame)
        self.assertEqual(execution.result.outcome, NavigationOutcome.FAILED)
        self.assertEqual((execution.result.domain, execution.result.code), ("COMMON", 1))
        self.assertEqual(provider.calls, 0)

    def test_default_provider_fails_explicitly(self) -> None:
        execution = self.execute(NavigationAdapterCore())
        self.assertEqual(execution.result.outcome, NavigationOutcome.FAILED)
        self.assertEqual((execution.result.domain, execution.result.code), ("MISSION", 6))
        self.assertIn("尚未配置", execution.result.detail)

    def test_success_feedback_and_idempotent_replay(self) -> None:
        provider = CountingProvider()
        feedback = []
        adapter = NavigationAdapterCore(provider)
        first = self.execute(adapter, feedback=feedback.append)
        replay = self.execute(adapter, feedback=feedback.append)
        self.assertEqual(first.result.outcome, NavigationOutcome.COMPLETED)
        self.assertFalse(first.replayed)
        self.assertTrue(replay.replayed)
        self.assertEqual(replay.result, first.result)
        self.assertEqual(provider.calls, 1)
        self.assertEqual(provider.feedback_calls, 1)
        self.assertEqual(len(feedback), 1)

    def test_same_business_id_with_changed_payload_is_rejected(self) -> None:
        provider = CountingProvider()
        adapter = NavigationAdapterCore(provider)
        self.execute(adapter)
        changed_step = NavigationStepSpec(
            **{**self.step.__dict__, "strategy_id": "changed"}
        )
        conflict = self.execute(adapter, step=changed_step)
        self.assertEqual(conflict.result.outcome, NavigationOutcome.FAILED)
        self.assertEqual((conflict.result.domain, conflict.result.code), ("COMMON", 4))
        self.assertEqual(provider.calls, 1)

    def test_cancel_and_safety_stop_are_stable_terminal_results(self) -> None:
        adapter = NavigationAdapterCore(CountingProvider())
        canceled = self.execute(adapter, stop_reason="CANCEL")
        self.assertEqual(canceled.result.outcome, NavigationOutcome.CANCELED)
        self.assertEqual((canceled.result.domain, canceled.result.code), ("COMMON", 9))

        safety_identity = NavigationIdentity(
            mission_id=u(20),
            step_id=u(21),
            task_id=u(22),
            plan_identity=self.identity.plan_identity,
            map_identity=self.map_identity,
        )
        stopped = self.execute(adapter, identity=safety_identity, stop_reason="SAFETY")
        self.assertEqual(stopped.result.outcome, NavigationOutcome.SAFETY_STOPPED)
        self.assertEqual((stopped.result.domain, stopped.result.code), ("MISSION", 6))

    def test_only_one_provider_execution_can_be_active(self) -> None:
        provider = BlockingProvider()
        adapter = NavigationAdapterCore(provider)
        first_result = []

        worker = threading.Thread(
            target=lambda: first_result.append(self.execute(adapter)),
            daemon=True,
        )
        worker.start()
        self.assertTrue(provider.started.wait(timeout=1.0))

        second_identity = NavigationIdentity(
            mission_id=u(30),
            step_id=u(31),
            task_id=u(32),
            plan_identity=self.identity.plan_identity,
            map_identity=self.map_identity,
        )
        second = self.execute(adapter, identity=second_identity)
        self.assertEqual(second.result.outcome, NavigationOutcome.FAILED)
        self.assertEqual((second.result.domain, second.result.code), ("COMMON", 3))
        self.assertEqual(provider.calls, 1)

        provider.release.set()
        worker.join(timeout=1.0)
        self.assertFalse(worker.is_alive())
        self.assertEqual(first_result[0].result.outcome, NavigationOutcome.COMPLETED)


if __name__ == "__main__":
    unittest.main()
