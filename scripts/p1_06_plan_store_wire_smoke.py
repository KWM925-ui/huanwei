#!/usr/bin/env python3
"""P1-06 GetMissionPlan 真实 ROS2 wire smoke。

脚本在同一个 ROS2 进程内启动 session_manager 和 immutable_plan_store，
通过真实 DDS service client 验证：
1. 当前 session 的有效计划引用能返回 typed MissionPlan；
2. 相同 plan_id/revision 的错误 hash 被稳定拒绝为 MISSION/4。

它只验证计划读取边界，不启动车辆、导航或任务执行器。
"""

from __future__ import annotations

import json
import time
import uuid

import rclpy
from dg202604_interfaces.msg import TransportSessionState
from dg202604_interfaces.srv import GetMissionPlan
from dg202604_runtime.nodes.common import uuid_to_msg
from dg202604_runtime.nodes.immutable_plan_store import ImmutablePlanStoreNode
from dg202604_runtime.nodes.session_manager import SessionManager
from rclpy.executors import SingleThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.node import Node
from rclpy.parameter import Parameter


def _spin_until(executor: SingleThreadedExecutor, predicate, timeout_s: float) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline and not predicate():
        executor.spin_once(timeout_sec=0.05)
    if not predicate():
        raise TimeoutError("ROS2 wire smoke 等待条件超时")


def main() -> int:
    rclpy.init()
    session = SessionManager()
    store = ImmutablePlanStoreNode()
    probe = Node("p106_plan_wire_probe")
    executor = SingleThreadedExecutor()
    received: list[TransportSessionState] = []
    try:
        # 脚本没有 launch 参数注入，因此显式打开与 P1 profile 一致的仿真时间。
        for node in (session, store):
            node.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        probe.create_subscription(
            TransportSessionState,
            "transport/session_state",
            received.append,
            10,
        )
        client = probe.create_client(GetMissionPlan, "mission/plan/get")
        for node in (session, store, probe):
            executor.add_node(node)

        if session.trigger_configure() != TransitionCallbackReturn.SUCCESS:
            raise RuntimeError("session_manager configure 失败")
        if store.trigger_configure() != TransitionCallbackReturn.SUCCESS:
            raise RuntimeError("immutable_plan_store configure 失败")
        if session.trigger_activate() != TransitionCallbackReturn.SUCCESS:
            raise RuntimeError("session_manager activate 失败")
        if store.trigger_activate() != TransitionCallbackReturn.SUCCESS:
            raise RuntimeError("immutable_plan_store activate 失败")

        _spin_until(executor, lambda: bool(received), 3.0)
        if not client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError("mission/plan/get service 未出现")

        from ament_index_python.packages import get_package_share_directory

        fixture_path = (
            get_package_share_directory("dg202604_runtime")
            + "/config/profiles/p1_pc_sil_plan_fixture.json"
        )
        fixture = json.loads(open(fixture_path, encoding="utf-8").read())
        request = GetMissionPlan.Request()
        request.request.request_id = uuid_to_msg(uuid.uuid4())
        request.request.subject_id = "p106_wire_smoke"
        request.request.authz_context_id = "p106_wire_smoke"
        request.request.context = received[-1].context
        request.mission_plan.plan_id = uuid_to_msg(uuid.UUID(fixture["plan_id"]))
        request.mission_plan.revision = fixture["revision"]
        request.mission_plan.plan_hash = fixture["plan_hash"]

        future = client.call_async(request)
        _spin_until(executor, future.done, 3.0)
        response = future.result()
        if not response.status.success or not response.has_mission_plan:
            raise RuntimeError(f"有效计划读取失败: {response.status.detail}")
        if len(response.mission_plan.steps) != 2:
            raise RuntimeError("有效计划返回的步骤数量不符合 fixture")
        print("valid_lookup=PASS")

        request.mission_plan.plan_hash = "sha256:" + "0" * 64
        future = client.call_async(request)
        _spin_until(executor, future.done, 3.0)
        response = future.result()
        if response.status.success:
            raise RuntimeError("错误 hash 不应被接受")
        if response.status.code.domain != "MISSION" or response.status.code.code != 4:
            raise RuntimeError(
                "错误 hash 返回码不符合 MISSION/4: "
                f"{response.status.code.domain}/{response.status.code.code}"
            )
        print("hash_mismatch=PASS")
        return 0
    finally:
        for node, deactivate, cleanup in (
            (store, True, True),
            (session, True, True),
        ):
            try:
                if deactivate:
                    node.trigger_deactivate()
                if cleanup:
                    node.trigger_cleanup()
            except Exception:
                pass
        for node in (session, store, probe):
            try:
                executor.remove_node(node)
            except Exception:
                pass
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
