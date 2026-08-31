#!/usr/bin/env python3
"""P1-07 supervisor 与 task_executor 的端到端 ROS 2 wire smoke。

本脚本只提供测试所需的 /clock 和 SystemReadiness 输入，然后通过
MissionControl 发送 START。它验证任务监督器与执行器的真实握手：任务先处于
STARTING，Goal 被执行器接受后才进入 RUNNING，fixture 中已落地的 WAIT 执行完后，
未接入的 RETURN_HOME 必须以 MISSION/6 失败结束。这里的 readiness、时钟和任务计划
都是受控测试输入，不代表实体车、真实感知模型或赛事验收结果。
"""

from __future__ import annotations

import json
import time
import uuid

import rclpy
from ament_index_python.packages import get_package_share_directory
from dg202604_interfaces.action import ExecuteMission
from dg202604_interfaces.msg import MissionState, SystemReadiness, TransportSessionState
from dg202604_interfaces.srv import GetMissionPlan, MissionControl
from dg202604_runtime.nodes.common import (
    lease_qos,
    set_context,
    set_freshness,
    set_result,
    state_snapshot_qos,
    uuid_from_msg,
    uuid_to_msg,
)
from dg202604_runtime.nodes.immutable_plan_store import ImmutablePlanStoreNode
from dg202604_runtime.nodes.mission_supervisor import MissionSupervisorNode
from dg202604_runtime.nodes.session_manager import SessionManager
from dg202604_runtime.nodes.task_executor import TaskExecutorNode
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.node import Node
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock


def _spin_until(executor: MultiThreadedExecutor, probe: "WireProbe", predicate, timeout_s: float) -> None:
    """用单调时钟限时，同时持续推进受控 /clock 和 readiness。"""

    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline and not predicate():
        probe.publish_inputs()
        executor.spin_once(timeout_sec=0.05)
    if not predicate():
        raise TimeoutError("P1-07 supervisor/executor wire smoke 等待条件超时")


class WireProbe(Node):
    """只负责测试输入与观测，不参与任务状态决策。"""

    def __init__(self) -> None:
        super().__init__("p107_supervisor_executor_wire_probe")
        self.clock_publisher = self.create_publisher(Clock, "/clock", 10)
        self.readiness_publisher = self.create_publisher(
            SystemReadiness,
            "system/readiness",
            lease_qos(deadline_ms=400, lifespan_ms=200),
        )
        self.session_messages: list[TransportSessionState] = []
        self.mission_states: list[MissionState] = []
        self.create_subscription(
            TransportSessionState,
            "transport/session_state",
            self.session_messages.append,
            lease_qos(deadline_ms=200, lifespan_ms=100),
        )
        self.create_subscription(
            MissionState,
            "mission/state",
            self.mission_states.append,
            state_snapshot_qos(),
        )
        self.control_client = self.create_client(MissionControl, "mission/control")
        self.plan_client = self.create_client(GetMissionPlan, "mission/plan/get")
        self._sim_origin_steady_ns = time.monotonic_ns()
        self._readiness_sequence = 0
        self._readiness_boot_id = uuid.uuid4()
        self._readiness_lease_id = uuid.uuid4()

    @property
    def sim_now_ns(self) -> int:
        # 测试时钟从一个非零值开始，避免 freshness 校验把有效样本当成无效。
        elapsed_ns = time.monotonic_ns() - self._sim_origin_steady_ns
        return 1_000_000_000 + max(0, elapsed_ns)

    def publish_inputs(self) -> None:
        """发布递增的测试时钟和当前 session 绑定的合成 readiness。"""

        now_ns = self.sim_now_ns
        clock = Clock()
        clock.clock.sec = now_ns // 1_000_000_000
        clock.clock.nanosec = now_ns % 1_000_000_000
        self.clock_publisher.publish(clock)
        if not self.session_messages:
            return
        session = self.session_messages[-1]
        run_id = uuid_from_msg(session.context.run_id)
        channel_session_id = uuid_from_msg(session.context.channel_session_id)
        readiness = SystemReadiness()
        self._readiness_sequence += 1
        set_context(
            readiness.lease.context,
            run_id=run_id,
            producer_boot_id=self._readiness_boot_id,
            channel_session_id=channel_session_id,
            sequence=self._readiness_sequence,
            source="system_manager",
        )
        readiness.lease.lease_id = uuid_to_msg(self._readiness_lease_id)
        set_freshness(
            readiness.lease.freshness,
            stamp_ns=now_ns,
            max_age_ms=200,
            valid_for_ms=600,
            sim_time=True,
        )
        readiness.lease.revoked = False
        set_result(
            readiness.lease.revoke_status,
            success=True,
            domain="COMMON",
            code=0,
            detail="wire smoke synthetic readiness",
        )
        readiness.profile = SystemReadiness.PROFILE_PC_SIL
        readiness.config_version = "wire-smoke"
        readiness.config_hash = "wire-smoke"
        readiness.tf_complete = True
        readiness.time_mode_consistent = True
        readiness.backend_sessions_ready = True
        readiness.capabilities_verified = True
        readiness.can_accept_start = True
        readiness.motion_ready = True
        readiness.work_ready = True
        set_result(
            readiness.status,
            success=True,
            domain="COMMON",
            code=0,
            detail="wire smoke synthetic readiness",
        )
        self.readiness_publisher.publish(readiness)

    def call_control(self, request: MissionControl.Request, executor: MultiThreadedExecutor):
        # 控制请求前主动刷新一次受控 readiness，避免计划查询期间租约自然过期
        # 后把测试时序误判为监督器故障；真实系统仍必须持续发布独立 readiness。
        self.publish_inputs()
        future = self.control_client.call_async(request)
        _spin_until(executor, self, future.done, 5.0)
        return future.result()


def _load_fixture() -> dict:
    path = (
        get_package_share_directory("dg202604_runtime")
        + "/config/profiles/p1_pc_sil_plan_fixture.json"
    )
    with open(path, encoding="utf-8") as stream:
        return json.load(stream)


def _start_request(
    fixture: dict,
    request_number: int,
    session_message: TransportSessionState | None = None,
) -> MissionControl.Request:
    request = MissionControl.Request()
    if session_message is not None:
        set_context(
            request.request.context,
            run_id=uuid_from_msg(session_message.context.run_id),
            producer_boot_id=uuid.uuid4(),
            channel_session_id=uuid_from_msg(session_message.context.channel_session_id),
            sequence=request_number,
            source="operator_gateway",
        )
    else:
        request.request.context.source = "operator_gateway"
    request.request.request_id = uuid_to_msg(uuid.UUID(int=request_number))
    request.request.subject_id = "wire-smoke-operator"
    request.request.authz_context_id = "wire-smoke-authz"
    request.intent = MissionControl.Request.START
    request.has_mission_plan = True
    request.mission_plan.plan_id = uuid_to_msg(uuid.UUID(fixture["plan_id"]))
    request.mission_plan.revision = fixture["revision"]
    request.mission_plan.plan_hash = fixture["plan_hash"]
    return request


def main() -> int:
    rclpy.init()
    session = SessionManager()
    store = ImmutablePlanStoreNode()
    executor_node = TaskExecutorNode()
    supervisor = MissionSupervisorNode()
    probe = WireProbe()
    ros_executor = MultiThreadedExecutor(num_threads=6)
    action_probe = ActionClient(probe, ExecuteMission, "mission/execute")
    try:
        for node in (session, store, executor_node, supervisor):
            node.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
            ros_executor.add_node(node)
        ros_executor.add_node(probe)

        if session.trigger_configure() != TransitionCallbackReturn.SUCCESS:
            raise RuntimeError("session_manager configure 失败")
        for node, name in (
            (store, "immutable_plan_store"),
            (executor_node, "task_executor"),
            (supervisor, "mission_supervisor"),
        ):
            if node.trigger_configure() != TransitionCallbackReturn.SUCCESS:
                raise RuntimeError(f"{name} configure 失败")
        if session.trigger_activate() != TransitionCallbackReturn.SUCCESS:
            raise RuntimeError("session_manager activate 失败")
        for node, name in (
            (store, "immutable_plan_store"),
            (executor_node, "task_executor"),
            (supervisor, "mission_supervisor"),
        ):
            if node.trigger_activate() != TransitionCallbackReturn.SUCCESS:
                raise RuntimeError(f"{name} activate 失败")

        _spin_until(
            ros_executor,
            probe,
            lambda: bool(probe.session_messages)
            and probe.control_client.service_is_ready()
            and probe.plan_client.service_is_ready()
            and action_probe.server_is_ready(),
            5.0,
        )
        _spin_until(
            ros_executor,
            probe,
            lambda: supervisor.epoch is not None
            and supervisor._plan_client is not None
            and supervisor._plan_client.service_is_ready()
            and supervisor._executor_action_ready()
            and supervisor._readiness_received_steady_ns is not None
            and supervisor._readiness_allows_start(),
            5.0,
        )
        fixture = _load_fixture()

        # 旧 session 或未绑定 session 的控制请求必须在 supervisor 边界被拒绝。
        stale = _start_request(fixture, 90)
        stale_response = probe.call_control(stale, ros_executor)
        if stale_response.accepted or stale_response.status.code.domain != "TRANSPORT" or stale_response.status.code.code != 1:
            raise RuntimeError("未绑定当前 session 的 START 应返回 TRANSPORT/1")
        print("stale_control_session_rejected=PASS")

        # 第一次请求触发 supervisor 对 immutable_plan_store 的异步校验。
        current_session = probe.session_messages[-1]
        first = probe.call_control(_start_request(fixture, 1, current_session), ros_executor)
        if first.accepted or first.status.code.domain != "MISSION" or first.status.code.code != 2:
            raise RuntimeError("首次 START 应返回计划校验中的 MISSION/2")
        print("start_plan_lookup_pending=PASS")

        # 控制服务的响应和 supervisor 内部的 GetMissionPlan 完成回调是两条
        # 独立的 ROS 事件；必须等缓存落地后再发第二次 START，避免把正常异步
        # 调度误判为计划校验失败。
        _spin_until(ros_executor, probe, lambda: bool(supervisor._plan_cache), 3.0)

        second = probe.call_control(_start_request(fixture, 2, current_session), ros_executor)
        if not second.accepted or second.state.state != MissionState.STARTING:
            raise RuntimeError(
                "计划校验后 START 应接受并进入 STARTING，"
                f"实际 accepted={second.accepted}, state={second.state.state}, "
                f"code={second.status.code.domain}/{second.status.code.code}, "
                f"detail={second.status.detail}"
            )
        mission_id = uuid_from_msg(second.mission_id)
        print("start_entered_starting=PASS")

        _spin_until(
            ros_executor,
            probe,
            lambda: any(
                state.state == MissionState.RUNNING
                and state.has_mission_id
                and uuid_from_msg(state.mission_id) == mission_id
                for state in probe.mission_states
            ),
            5.0,
        )
        print("executor_goal_acceptance_promoted_running=PASS")

        _spin_until(
            ros_executor,
            probe,
            lambda: any(
                state.state == MissionState.FAILED
                and state.has_mission_id
                and uuid_from_msg(state.mission_id) == mission_id
                for state in probe.mission_states
            ),
            8.0,
        )
        terminal = [
            state
            for state in probe.mission_states
            if state.has_mission_id and uuid_from_msg(state.mission_id) == mission_id
        ][-1]
        if terminal.last_transition.code.domain != "MISSION" or terminal.last_transition.code.code != 6:
            raise RuntimeError(
                "RETURN_HOME 未接入时应由 task_executor 返回 MISSION/6，"
                f"实际为 {terminal.last_transition.code.domain}/{terminal.last_transition.code.code}"
            )
        print("executor_result_failed_unimplemented_step=PASS")
        print("supervisor_executor_handshake_wire_smoke=PASS")
        return 0
    finally:
        for node in (supervisor, executor_node, store, session):
            try:
                node.trigger_deactivate()
                node.trigger_cleanup()
            except Exception:
                pass
        for node in (session, store, executor_node, supervisor, probe):
            try:
                ros_executor.remove_node(node)
            except Exception:
                pass
            node.destroy_node()
        ros_executor.shutdown()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
