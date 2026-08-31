#!/usr/bin/env python3
"""P1-09 导航领域 Action 的原生 ROS2 wire smoke。

脚本只验证导航 Action 的 session/授权边界和内部轨迹 provider 的明确失败语义：
Goal 能被 ActionServer 接收，trajectory_controller 未启动时返回 TRANSPORT/1，
且导航节点没有车辆候选命令 publisher。它不把 synthetic 输入当成导航、车辆
或赛事证据。
"""

from __future__ import annotations

import time
import uuid

import rclpy
from dg202604_interfaces.action import NavigateToPose
from dg202604_interfaces.msg import (
    ExecutionAuthorization,
    MissionState,
    TransportSessionState,
)
from dg202604_runtime.nodes.common import (
    lease_qos,
    set_context,
    set_freshness,
    set_result,
    state_snapshot_qos,
    uuid_from_msg,
    uuid_to_msg,
)
from dg202604_runtime.nodes.navigation_executor import NavigationExecutorNode
from dg202604_runtime.nodes.session_manager import SessionManager
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.node import Node
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock


def _spin_until(
    executor: MultiThreadedExecutor,
    probe: "WireProbe",
    predicate,
    timeout_s: float,
    *,
    diagnostic: str = "",
) -> None:
    """持续发布测试输入并用稳态时钟限制等待。"""

    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline and not predicate():
        probe.publish_inputs()
        executor.spin_once(timeout_sec=0.05)
    if not predicate():
        raise TimeoutError(
            "P1-09 navigation wire smoke 等待条件超时: "
            f"session_messages={len(probe.session_messages)} {diagnostic}"
        )


class WireProbe(Node):
    """提供受控 /clock、session 绑定授权和任务状态，仅用于 wire 验证。"""

    def __init__(self) -> None:
        super().__init__("p109_navigation_wire_probe")
        self.clock_publisher = self.create_publisher(Clock, "/clock", 10)
        self.session_messages: list[TransportSessionState] = []
        self.create_subscription(
            TransportSessionState,
            "transport/session_state",
            self._on_session,
            lease_qos(deadline_ms=200, lifespan_ms=100),
        )
        self.authorization_publisher = self.create_publisher(
            ExecutionAuthorization,
            "mission/execution_authorization",
            lease_qos(deadline_ms=200, lifespan_ms=150),
        )
        self.state_publisher = self.create_publisher(
            MissionState,
            "mission/state",
            state_snapshot_qos(),
        )
        self._sim_origin_steady_ns = time.monotonic_ns()
        self._sequence = 0
        self._boot_id = uuid.uuid4()
        self._lease_id = uuid.uuid4()
        self.mission_id = uuid.uuid4()

    def _on_session(self, message: TransportSessionState) -> None:
        """缓存收到的 session 消息；命名回调避免把 list.append 返回值当作样本。"""

        self.session_messages.append(message)

    @property
    def sim_now_ns(self) -> int:
        elapsed_ns = time.monotonic_ns() - self._sim_origin_steady_ns
        return 1_000_000_000 + max(0, elapsed_ns)

    def publish_inputs(self) -> None:
        now_ns = self.sim_now_ns
        clock = Clock()
        clock.clock.sec = now_ns // 1_000_000_000
        clock.clock.nanosec = now_ns % 1_000_000_000
        self.clock_publisher.publish(clock)
        if not self.session_messages:
            return
        session = self.session_messages[-1]
        run_id = uuid_from_msg(session.context.run_id)
        channel_id = uuid_from_msg(session.context.channel_session_id)
        self._sequence += 1

        authorization = ExecutionAuthorization()
        set_context(
            authorization.lease.context,
            run_id=run_id,
            producer_boot_id=self._boot_id,
            channel_session_id=channel_id,
            sequence=self._sequence,
            source="mission_supervisor",
        )
        authorization.lease.lease_id = uuid_to_msg(self._lease_id)
        set_freshness(
            authorization.lease.freshness,
            stamp_ns=now_ns,
            max_age_ms=200,
            valid_for_ms=600,
            sim_time=True,
        )
        authorization.lease.revoked = False
        set_result(
            authorization.lease.revoke_status,
            success=True,
            domain="COMMON",
            code=0,
            detail="wire smoke synthetic authorization",
        )
        authorization.mission_id = uuid_to_msg(self.mission_id)
        authorization.mode = ExecutionAuthorization.MODE_AUTONOMOUS
        authorization.allowed_sources = ["task_executor"]
        self.authorization_publisher.publish(authorization)

        state = MissionState()
        state.header.stamp = clock.clock
        set_context(
            state.context,
            run_id=run_id,
            producer_boot_id=self._boot_id,
            channel_session_id=channel_id,
            sequence=self._sequence,
            source="mission_supervisor",
        )
        state.has_mission_id = True
        state.mission_id = uuid_to_msg(self.mission_id)
        state.state = MissionState.RUNNING
        state.state_revision = self._sequence
        state.overall_progress = 0.0
        set_result(
            state.last_transition,
            success=True,
            domain="COMMON",
            code=0,
            detail="wire smoke synthetic RUNNING",
        )
        state.can_pause = True
        state.can_resume = False
        state.can_return_home = True
        state.can_cancel = True
        self.state_publisher.publish(state)


def _goal(probe: WireProbe, navigation: NavigationExecutorNode, session: TransportSessionState) -> NavigateToPose.Goal:
    """构造一个完整、坐标系一致的导航 Goal。"""

    goal = NavigateToPose.Goal()
    goal.request.context = session.context
    goal.request.request_id = uuid_to_msg(uuid.uuid4())
    goal.request.subject_id = "p109-wire-probe"
    goal.request.authz_context_id = "wire-smoke"
    goal.mission_id = uuid_to_msg(probe.mission_id)
    goal.step_id = uuid_to_msg(uuid.uuid4())
    goal.task_id = uuid_to_msg(uuid.uuid4())
    goal.mission_plan.plan_id = uuid_to_msg(uuid.uuid4())
    goal.mission_plan.revision = 1
    goal.mission_plan.plan_hash = "sha256:" + "1" * 64
    goal.map.map_id = uuid_to_msg(uuid.uuid4())
    goal.map.revision = 1
    goal.map.frame_id = "map"
    goal.map.artifact_hash = "sha256:" + "2" * 64
    goal.step.target_pose.header.frame_id = "map"
    goal.step.target_pose.pose.orientation.w = 1.0
    goal.step.position_tolerance_m = 0.1
    goal.step.yaw_tolerance_rad = 0.2
    goal.step.unreachable_policy = 1
    goal.step.strategy_id = "p1_wire"
    return goal


def main() -> int:
    rclpy.init()
    session = SessionManager()
    navigation = NavigationExecutorNode()
    probe = WireProbe()
    executor = MultiThreadedExecutor(num_threads=5)
    action_client = ActionClient(probe, NavigateToPose, "task/navigate_to_pose")
    try:
        for node in (session, navigation):
            node.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
            executor.add_node(node)
        executor.add_node(probe)

        if session.trigger_configure() != TransitionCallbackReturn.SUCCESS:
            raise RuntimeError("session_manager configure 失败")
        if navigation.trigger_configure() != TransitionCallbackReturn.SUCCESS:
            raise RuntimeError("navigation_executor configure 失败")
        if session.trigger_activate() != TransitionCallbackReturn.SUCCESS:
            raise RuntimeError("session_manager activate 失败")
        if navigation.trigger_activate() != TransitionCallbackReturn.SUCCESS:
            raise RuntimeError("navigation_executor activate 失败")

        # 这两个节点都是手动触发的 LifecycleNode，测试探针不能假设第一条
        # heartbeat 会自动被 executor 调度；先显式产生一条 session 状态。
        session._publish_state()

        _spin_until(
            executor,
            probe,
            lambda: bool(probe.session_messages)
            and navigation.epoch is not None
            and action_client.server_is_ready(),
            5.0,
            diagnostic=(
                f"navigation_epoch={navigation.epoch}, "
                f"action_server={action_client.server_is_ready()}, "
                f"navigation_authority_boot={getattr(navigation, '_session_authority_boot_id', None)}, "
                f"navigation_sequence={getattr(navigation, '_session_sequence', None)}"
            ),
        )
        # Use the epoch observed by navigation_executor itself. The probe can
        # receive a transiently earlier sample during startup; mixing epochs
        # would intentionally trigger the server's stale-session rejection.
        current = navigation.epoch
        session_message = next(
            message
            for message in reversed(probe.session_messages)
            if uuid_from_msg(message.context.run_id) == current.run_id
            and uuid_from_msg(message.context.channel_session_id) == current.channel_session_id
        )
        goal_future = action_client.send_goal_async(_goal(probe, navigation, session_message))
        _spin_until(executor, probe, goal_future.done, 3.0)
        goal_handle = goal_future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError("有效导航 Goal 不应在 Action 层被拒绝")
        result_future = goal_handle.get_result_async()
        _spin_until(executor, probe, result_future.done, 5.0)
        result = result_future.result().result
        if result.outcome != NavigateToPose.Result.FAILED:
            raise RuntimeError(
                "内部轨迹 provider 应 FAILED，实际 outcome="
                f"{result.outcome}, status={result.status.code.domain}/"
                f"{result.status.code.code}, detail={result.status.detail}"
            )
        if result.status.code.domain != "TRANSPORT" or result.status.code.code != 1:
            raise RuntimeError(
                "内部轨迹 provider 不可用时返回码不符合 TRANSPORT/1: "
                f"{result.status.code.domain}/{result.status.code.code}"
            )
        print("navigation_goal_and_unavailable_trajectory_provider=PASS")

        topics = navigation.get_topic_names_and_types()
        if any(name == "/vehicle/command_candidate" for name, _ in topics):
            raise RuntimeError("navigation_executor 不得发布 vehicle/command_candidate")
        print("navigation_vehicle_command_boundary=PASS")
        print("p1_09_navigation_wire_smoke=PASS")
        return 0
    finally:
        for node in (navigation, session):
            try:
                node.trigger_deactivate()
                node.trigger_cleanup()
            except Exception:
                pass
        for node in (session, navigation, probe):
            try:
                executor.remove_node(node)
            except Exception:
                pass
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
