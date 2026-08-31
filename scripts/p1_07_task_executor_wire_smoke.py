#!/usr/bin/env python3
"""P1-07 task_executor 真实 ROS2 wire smoke。

脚本只验证 Action、GetMissionPlan 和授权边界：计划读取成功后，因当前没有
RUNNING 的执行授权，Goal 必须稳定返回 MISSION/2，且 task_executor 不得发布
车辆候选命令。它不把受控 fixture 当成车辆或赛事闭环证据。
"""

from __future__ import annotations

import json
import time
import uuid

import rclpy
from dg202604_interfaces.action import ExecuteMission
from dg202604_interfaces.msg import TransportSessionState
from dg202604_runtime.nodes.common import uuid_to_msg
from dg202604_runtime.nodes.immutable_plan_store import ImmutablePlanStoreNode
from dg202604_runtime.nodes.session_manager import SessionManager
from dg202604_runtime.nodes.task_executor import TaskExecutorNode
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.node import Node
from rclpy.parameter import Parameter


def _spin_until(executor: MultiThreadedExecutor, predicate, timeout_s: float) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline and not predicate():
        executor.spin_once(timeout_sec=0.05)
    if not predicate():
        raise TimeoutError("ROS2 wire smoke 等待条件超时")


def main() -> int:
    rclpy.init()
    session = SessionManager()
    store = ImmutablePlanStoreNode()
    executor_node = TaskExecutorNode()
    probe = Node("p107_task_executor_wire_probe")
    executor = MultiThreadedExecutor(num_threads=4)
    received: list[TransportSessionState] = []
    try:
        for node in (session, store, executor_node):
            node.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        probe.create_subscription(
            TransportSessionState,
            "transport/session_state",
            received.append,
            10,
        )
        action_client = ActionClient(probe, ExecuteMission, "mission/execute")
        for node in (session, store, executor_node, probe):
            executor.add_node(node)

        if session.trigger_configure() != TransitionCallbackReturn.SUCCESS:
            raise RuntimeError("session_manager configure 失败")
        if store.trigger_configure() != TransitionCallbackReturn.SUCCESS:
            raise RuntimeError("immutable_plan_store configure 失败")
        if executor_node.trigger_configure() != TransitionCallbackReturn.SUCCESS:
            raise RuntimeError("task_executor configure 失败")
        if session.trigger_activate() != TransitionCallbackReturn.SUCCESS:
            raise RuntimeError("session_manager activate 失败")
        if store.trigger_activate() != TransitionCallbackReturn.SUCCESS:
            raise RuntimeError("immutable_plan_store activate 失败")
        if executor_node.trigger_activate() != TransitionCallbackReturn.SUCCESS:
            raise RuntimeError("task_executor activate 失败")

        _spin_until(executor, lambda: bool(received), 3.0)
        if not action_client.wait_for_server(timeout_sec=2.0):
            raise RuntimeError("mission/execute ActionServer 未出现")

        from ament_index_python.packages import get_package_share_directory

        fixture_path = (
            get_package_share_directory("dg202604_runtime")
            + "/config/profiles/p1_pc_sil_plan_fixture.json"
        )
        with open(fixture_path, encoding="utf-8") as stream:
            fixture = json.load(stream)
        goal = ExecuteMission.Goal()
        goal.context = received[-1].context
        goal.mission_id = uuid_to_msg(uuid.uuid4())
        goal.mission_plan.plan_id = uuid_to_msg(uuid.UUID(fixture["plan_id"]))
        goal.mission_plan.revision = fixture["revision"]
        goal.mission_plan.plan_hash = fixture["plan_hash"]
        goal.map.map_id = uuid_to_msg(uuid.UUID(fixture["map"]["map_id"]))
        goal.map.revision = fixture["map"]["revision"]
        goal.map.frame_id = fixture["map"]["frame_id"]
        goal.map.artifact_hash = fixture["map"]["artifact_hash"]
        goal.policy_version = fixture["policy_version"]

        goal_future = action_client.send_goal_async(goal)
        _spin_until(executor, goal_future.done, 3.0)
        goal_handle = goal_future.result()
        if not goal_handle.accepted:
            raise RuntimeError("有效 Goal 不应在 Action 层被拒绝")
        result_future = goal_handle.get_result_async()
        _spin_until(executor, result_future.done, 5.0)
        result = result_future.result().result
        if result.outcome != ExecuteMission.Result.FAILED:
            raise RuntimeError(f"无执行授权时应 FAILED，实际 outcome={result.outcome}")
        if result.status.code.domain != "MISSION" or result.status.code.code != 2:
            raise RuntimeError(
                "无执行授权返回码不符合 MISSION/2: "
                f"{result.status.code.domain}/{result.status.code.code}"
            )
        print("plan_read_and_authorization_gate=PASS")

        topics = executor_node.get_topic_names_and_types()
        if any(name == "/vehicle/command_candidate" for name, _ in topics):
            raise RuntimeError("task_executor 不得发布 vehicle/command_candidate")
        print("vehicle_command_boundary=PASS")
        return 0
    finally:
        for node in (executor_node, store, session):
            try:
                node.trigger_deactivate()
                node.trigger_cleanup()
            except Exception:
                pass
        for node in (session, store, executor_node, probe):
            try:
                executor.remove_node(node)
            except Exception:
                pass
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
