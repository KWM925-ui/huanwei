"""P1-07 任务执行器 ROS 2 契约骨架。

本节点只做计划读取、Goal 校验和已接入步骤的编排。它不拥有 mission state，
不发布车辆/作业候选命令，也不把未接入的导航、覆盖清扫或返航动作伪装成成功。
"""

from __future__ import annotations

import time
import threading
import uuid
import copy

import rclpy
from dg202604_interfaces.action import ExecuteMission, NavigateToPose
from dg202604_interfaces.msg import ExecutionAuthorization, MissionPlan, MissionState
from dg202604_interfaces.msg import MissionStepResult, ResultStatus
from dg202604_interfaces.srv import GetMissionPlan
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor

from ..core.mission_plan import MissionPlanIdentity, ZERO_UUID
from ..core.navigation_adapter import NavigationOutcome, NavigationPose, NavigationStepSpec
from ..core.task_executor import (
    NAVIGATE_STEP,
    TaskEdgeSpec,
    TaskExecutorCore,
    TaskGoalSpec,
    TaskMapIdentity,
    TaskPlanSpec,
    TaskStepSpec,
    task_id_for_step,
)
from .common import (
    duration_to_ns,
    freshness_time_quality_valid,
    lease_qos,
    set_result,
    state_snapshot_qos,
    time_from_msg,
    uuid_from_msg,
    uuid_to_msg,
)
from .p1_03_base import P103LifecycleNode


SNAPSHOT_MAX_AGE_NS = 400_000_000
# Goal 被接受后等待 supervisor 发布 RUNNING 与短期授权的最长时间。
AUTHORIZATION_WAIT_NS = 3_000_000_000
# 下游导航 Action 的握手和终态等待都必须有上限，避免一个失联 provider
# 把任务执行线程永久占住。
NAVIGATION_GOAL_RESPONSE_TIMEOUT_SEC = 3.0
NAVIGATION_RESULT_TIMEOUT_SEC = 30.0


def _mission_state_allows_execution(
    state,
    mission_id: uuid.UUID,
    epoch,
    *,
    received_steady_ns: int | None,
    now_steady_ns: int,
) -> bool:
    """只接受当前 session 中、明确属于该任务且处于 RUNNING 的新鲜状态快照。"""

    if state is None or received_steady_ns is None:
        return False
    # MissionState 没有独立租约，必须用本机稳态时钟限制缓存寿命，避免仿真时钟暂停时
    # 一条很久以前收到的 RUNNING 快照继续给任务执行器授权。
    if now_steady_ns < received_steady_ns or now_steady_ns - received_steady_ns > SNAPSHOT_MAX_AGE_NS:
        return False
    if uuid_from_msg(state.context.run_id) != epoch.run_id:
        return False
    if uuid_from_msg(state.context.channel_session_id) != epoch.channel_session_id:
        return False
    if not state.has_mission_id or uuid_from_msg(state.mission_id) != mission_id:
        return False
    return state.state == MissionState.RUNNING


def _authorization_snapshot_valid(
    message,
    mission_state,
    mission_id: uuid.UUID,
    epoch,
    *,
    now_ros_ns: int,
    now_steady_ns: int,
    authorization_received_steady_ns: int | None,
    mission_state_received_steady_ns: int | None,
) -> bool:
    """集中执行授权、状态、撤销和双时钟新鲜度的只读判定。"""

    if message is None or authorization_received_steady_ns is None:
        return False
    freshness = message.lease.freshness
    generated_ros_ns = time_from_msg(freshness.generated_stamp)
    max_transport_age_ns = duration_to_ns(freshness.max_transport_age)
    valid_for_ns = duration_to_ns(freshness.valid_for)
    # 所有声明的时间都必须明确为正数；否则不能安全推导授权的有效窗口。
    if generated_ros_ns <= 0 or max_transport_age_ns <= 0 or valid_for_ns <= 0:
        return False
    authorization_age_ns = now_steady_ns - authorization_received_steady_ns
    if authorization_age_ns < 0 or authorization_age_ns > min(valid_for_ns, SNAPSHOT_MAX_AGE_NS):
        return False
    # ROS 时间用于验证消息来源的新鲜度；稳态时间用于防止仿真暂停延长本地租约。
    if now_ros_ns < generated_ros_ns:
        return False
    origin_age_ns = now_ros_ns - generated_ros_ns
    if origin_age_ns > min(max_transport_age_ns, SNAPSHOT_MAX_AGE_NS):
        return False
    if uuid_from_msg(message.lease.context.run_id) != epoch.run_id:
        return False
    if uuid_from_msg(message.lease.context.channel_session_id) != epoch.channel_session_id:
        return False
    if uuid_from_msg(message.mission_id) != mission_id:
        return False
    if message.lease.revoked or not message.lease.revoke_status.success:
        return False
    if not _mission_state_allows_execution(
        mission_state,
        mission_id,
        epoch,
        received_steady_ns=mission_state_received_steady_ns,
        now_steady_ns=now_steady_ns,
    ):
        return False
    return freshness_time_quality_valid(freshness)


class TaskExecutorNode(P103LifecycleNode):
    """以 ActionServer 暴露受约束任务执行入口。"""

    def __init__(self) -> None:
        super().__init__("task_executor")
        self._action_server = None
        self._plan_client = None
        self._navigation_client = None
        self._authorization_subscription = None
        self._mission_subscription = None
        self._authorization: ExecutionAuthorization | None = None
        self._authorization_received_steady_ns: int | None = None
        self._mission_state: MissionState | None = None
        self._mission_state_received_steady_ns: int | None = None
        self._core = TaskExecutorCore({4, NAVIGATE_STEP})
        self._reserved_missions: set[uuid.UUID] = set()
        self._active_missions: set[uuid.UUID] = set()
        self._mission_lock = threading.Lock()

    def _configure_component(self) -> None:
        # ActionServer 在 inactive 时仍可能被发现，因此所有入口都再次检查 _active。
        self._action_server = ActionServer(
            self,
            ExecuteMission,
            "mission/execute",
            execute_callback=self._execute_goal,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
        )
        # task_executor 只调用领域导航 Action；导航节点再负责 provider 和候选命令链。
        self._navigation_client = ActionClient(
            self, NavigateToPose, "task/navigate_to_pose"
        )
        # 任务执行器只能通过只读服务拿到计划，不能读取 fixture 或写回计划存储。
        self._plan_client = self.create_client(GetMissionPlan, "mission/plan/get")
        self._authorization_subscription = self.create_subscription(
            ExecutionAuthorization,
            "mission/execution_authorization",
            self._on_authorization,
            lease_qos(deadline_ms=200, lifespan_ms=150),
        )
        self._mission_subscription = self.create_subscription(
            MissionState,
            "mission/state",
            self._on_mission_state,
            # supervisor 发布的是 transient-local 状态快照；这里必须使用同一
            # QoS 契约，不能用带 deadline 的短租约 QoS，否则 DDS 会拒绝匹配。
            state_snapshot_qos(),
        )

    def _cleanup_component(self) -> None:
        if self._action_server is not None:
            self._action_server.destroy()
            self._action_server = None
        if self._plan_client is not None:
            self.destroy_client(self._plan_client)
            self._plan_client = None
        if self._navigation_client is not None:
            self._navigation_client.destroy()
            self._navigation_client = None
        if self._authorization_subscription is not None:
            self.destroy_subscription(self._authorization_subscription)
            self._authorization_subscription = None
        if self._mission_subscription is not None:
            self.destroy_subscription(self._mission_subscription)
            self._mission_subscription = None
        self._authorization = None
        self._mission_state = None
        self._authorization_received_steady_ns = None
        self._mission_state_received_steady_ns = None
        self._core = TaskExecutorCore({4, NAVIGATE_STEP})
        with self._mission_lock:
            self._reserved_missions.clear()
            self._active_missions.clear()

    def _session_changed(self, epoch) -> None:
        # 新 session 立即撤销本地授权快照；正在运行的 Goal 会在下一检查点安全停止。
        self._authorization = None
        self._mission_state = None
        self._authorization_received_steady_ns = None
        self._mission_state_received_steady_ns = None
        self._core = TaskExecutorCore({4, NAVIGATE_STEP})

    def _before_deactivate(self) -> None:
        # 停用不是成功完成；执行中的 Goal 会因 _active=false 走安全停止路径。
        self._authorization = None
        self._mission_state = None
        self._authorization_received_steady_ns = None
        self._mission_state_received_steady_ns = None

    def _on_authorization(self, message: ExecutionAuthorization) -> None:
        self._authorization = message
        self._authorization_received_steady_ns = self.steady_now_ns

    def _on_mission_state(self, message: MissionState) -> None:
        self._mission_state = message
        self._mission_state_received_steady_ns = self.steady_now_ns

    def _goal_callback(self, goal_request: ExecuteMission.Goal) -> GoalResponse:
        """只做快速边界校验；计划内容校验留给执行线程的 GetPlan 结果。"""

        if not self._active or self.epoch is None:
            return GoalResponse.REJECT
        if uuid_from_msg(goal_request.mission_id) == ZERO_UUID:
            return GoalResponse.REJECT
        if uuid_from_msg(goal_request.mission_plan.plan_id) == ZERO_UUID:
            return GoalResponse.REJECT
        if uuid_from_msg(goal_request.map.map_id) == ZERO_UUID:
            return GoalResponse.REJECT
        if (
            uuid_from_msg(goal_request.context.run_id) != self.epoch.run_id
            or uuid_from_msg(goal_request.context.channel_session_id)
            != self.epoch.channel_session_id
        ):
            return GoalResponse.REJECT
        mission_id = uuid_from_msg(goal_request.mission_id)
        with self._mission_lock:
            if mission_id in self._reserved_missions or mission_id in self._active_missions:
                # 同一领域任务不允许并发执行两个 Goal，避免重复发起下游动作。
                return GoalResponse.REJECT
            self._reserved_missions.add(mission_id)
        return GoalResponse.ACCEPT

    @staticmethod
    def _cancel_callback(_goal_handle) -> CancelResponse:
        # 取消请求只改变 Action 生命周期；安全收尾在执行线程中完成后才返回结果。
        return CancelResponse.ACCEPT

    def _execute_goal(self, goal_handle):
        """同步执行回调运行在 MultiThreadedExecutor 的工作线程中。"""

        goal = goal_handle.request
        mission_id = uuid_from_msg(goal.mission_id)
        step_results: list[MissionStepResult] = []
        with self._mission_lock:
            self._reserved_missions.discard(mission_id)
            self._active_missions.add(mission_id)
        try:
            goal_epoch = self.epoch
            if goal_epoch is None:
                return self._finish_action(
                    goal_handle,
                    self._result_failed("TRANSPORT", 1, "当前没有有效 session", step_results),
                )
            # 为本 Goal 固定一份核心引用；session 轮换时节点会换新核心，旧 Goal
            # 仍能在自己的记录上安全收尾，不会把新 session 的记录误当成旧任务。
            core = self._core
            plan_response = self._lookup_plan(goal, goal_handle)
            if plan_response is None:
                return self._finish_action(
                    goal_handle,
                    self._result_failed("TRANSPORT", 1, "GetMissionPlan 调用超时", step_results),
                )
            if not plan_response.status.success or not plan_response.has_mission_plan:
                return self._finish_action(
                    goal_handle,
                    self._result_failed(
                        str(plan_response.status.code.domain),
                        int(plan_response.status.code.code),
                        str(plan_response.status.detail),
                        step_results,
                    ),
                )
            plan = _plan_from_message(plan_response.mission_plan)
            task_goal = _goal_from_message(goal)
            admission = core.admit(
                task_goal,
                plan,
                run_id=goal_epoch.run_id,
                channel_session_id=goal_epoch.channel_session_id,
            )
            if not admission.accepted:
                return self._finish_action(
                    goal_handle,
                    self._result_failed(admission.domain, admission.code, admission.detail, step_results),
                )
            if admission.replayed and admission.terminal:
                # 终态重试只复用记录，不重新读取下游或发布命令。
                outcome, detail = core.terminal_result(mission_id)
                if outcome == 2:
                    return self._finish_action(
                        goal_handle,
                        self._result_terminal(2, "COMMON", 0, detail, step_results),
                        canceled=True,
                    )
                if outcome == 5:
                    return self._finish_action(
                        goal_handle,
                        self._result_terminal(5, "MISSION", 6, detail, step_results),
                    )
                if outcome == 4:
                    return self._finish_action(
                        goal_handle,
                        self._result_failed("MISSION", 6, detail, step_results),
                    )
                return self._finish_action(
                    goal_handle,
                    self._result_completed(
                        "idempotent replay: 任务已经有终态结果",
                        step_results,
                    ),
                )
            # supervisor 先收到 Goal 接受，再发布 RUNNING 授权；这里短暂等待两条消息
            # 同步到达，避免合法启动被 DDS 调度顺序误判为未授权。
            authorization_deadline = time.monotonic() + AUTHORIZATION_WAIT_NS / 1_000_000_000
            while not self._authorization_valid(mission_id, goal_epoch):
                if not self._session_is_current(goal_epoch):
                    decision = core.cancel(mission_id, safety=True)
                    return self._finish_action(
                        goal_handle,
                        self._result_terminal(
                            5,
                            decision.domain,
                            decision.code,
                            decision.detail,
                            step_results,
                        ),
                    )
                if goal_handle.is_cancel_requested:
                    decision = core.cancel(mission_id)
                    return self._finish_action(
                        goal_handle,
                        self._result_terminal(2, decision.domain, decision.code, decision.detail, step_results),
                        canceled=True,
                    )
                if time.monotonic() >= authorization_deadline:
                    detail = '执行授权在限定时间内未生效，任务保持未执行'
                    core.finish_failure(mission_id, 'MISSION', 2, detail)
                    return self._finish_action(
                        goal_handle,
                        self._result_failed('MISSION', 2, detail, step_results),
                    )
                time.sleep(0.02)

            step_index = admission.next_step_index
            while step_index is not None:
                if not self._session_is_current(goal_epoch):
                    decision = core.cancel(mission_id, safety=True)
                    return self._finish_action(
                        goal_handle,
                        self._result_terminal(
                            5,
                            decision.domain,
                            decision.code,
                            decision.detail,
                            step_results,
                        ),
                    )
                if goal_handle.is_cancel_requested:
                    decision = core.cancel(mission_id)
                    return self._finish_action(
                        goal_handle,
                        self._result_terminal(2, decision.domain, decision.code, decision.detail, step_results),
                        canceled=True,
                    )
                if not self._authorization_valid(mission_id, goal_epoch):
                    decision = core.cancel(mission_id, safety=True)
                    return self._finish_action(
                        goal_handle,
                        self._result_terminal(
                            5,
                            decision.domain,
                            decision.code,
                            decision.detail,
                            step_results,
                        ),
                    )
                step = plan.steps[step_index]
                prepared = core.begin_step(mission_id, plan, step)
                self._publish_feedback(goal_handle, step, len(plan.steps), prepared)
                if not prepared.accepted:
                    core.finish_failure(mission_id, prepared.domain, prepared.code, prepared.detail)
                    self._append_step_result(
                        step_results,
                        step,
                        success=False,
                        domain=prepared.domain,
                        code=prepared.code,
                        detail=prepared.detail,
                    )
                    return self._finish_action(
                        goal_handle,
                        self._result_failed(prepared.domain, prepared.code, prepared.detail, step_results),
                    )
                if step.step_type == NAVIGATE_STEP:
                    navigation_result = self._execute_navigation(
                        goal_handle, goal, goal_epoch, step, plan, mission_id
                    )
                    self._append_step_result(
                        step_results,
                        step,
                        success=navigation_result.outcome == NavigateToPose.Result.COMPLETED,
                        domain=str(navigation_result.status.code.domain),
                        code=int(navigation_result.status.code.code),
                        detail=str(navigation_result.status.detail),
                    )
                    if navigation_result.outcome != NavigateToPose.Result.COMPLETED:
                        if navigation_result.outcome == NavigateToPose.Result.CANCELED:
                            outcome = ExecuteMission.Result.CANCELED
                            core.cancel(mission_id)
                        elif navigation_result.outcome in (
                            NavigateToPose.Result.STOPPED,
                            NavigateToPose.Result.SAFETY_STOPPED,
                        ):
                            outcome = ExecuteMission.Result.SAFETY_STOPPED
                            core.cancel(mission_id, safety=True)
                        else:
                            outcome = ExecuteMission.Result.FAILED
                            core.finish_failure(
                                mission_id,
                                str(navigation_result.status.code.domain),
                                int(navigation_result.status.code.code),
                                str(navigation_result.status.detail),
                            )
                        return self._finish_action(
                            goal_handle,
                            self._result_terminal(
                                outcome,
                                str(navigation_result.status.code.domain),
                                int(navigation_result.status.code.code),
                                str(navigation_result.status.detail),
                                step_results,
                            ),
                            canceled=outcome == ExecuteMission.Result.CANCELED,
                        )
                    completed = core.complete_step(mission_id, plan, step)
                    self._publish_feedback(goal_handle, step, len(plan.steps), completed)
                    if not completed.accepted:
                        core.finish_failure(mission_id, completed.domain, completed.code, completed.detail)
                        return self._finish_action(
                            goal_handle,
                            self._result_failed(completed.domain, completed.code, completed.detail, step_results),
                        )
                    if completed.terminal:
                        return self._finish_action(
                            goal_handle,
                            self._result_completed(completed.detail, step_results),
                            succeeded=True,
                        )
                    step_index = completed.next_step_index
                    continue

                # WAIT 是当前已实现的本地步骤；其它动作保留稳定失败语义。
                wait_until = time.monotonic() + step.wait_timeout_ns / 1_000_000_000
                while time.monotonic() < wait_until:
                    if goal_handle.is_cancel_requested:
                        decision = core.cancel(mission_id)
                        return self._finish_action(
                            goal_handle,
                            self._result_terminal(2, decision.domain, decision.code, decision.detail, step_results),
                            canceled=True,
                        )
                    if not self._session_is_current(goal_epoch) or not self._authorization_valid(
                        mission_id, goal_epoch
                    ):
                        decision = core.cancel(mission_id, safety=True)
                        return self._finish_action(
                            goal_handle,
                            self._result_terminal(5, decision.domain, decision.code, decision.detail, step_results),
                        )
                    time.sleep(0.02)
                completed = core.complete_step(mission_id, plan, step)
                self._publish_feedback(goal_handle, step, len(plan.steps), completed)
                self._append_step_result(
                    step_results,
                    step,
                    success=completed.accepted,
                    domain=completed.domain,
                    code=completed.code,
                    detail=completed.detail,
                )
                if not completed.accepted:
                    core.finish_failure(mission_id, completed.domain, completed.code, completed.detail)
                    return self._finish_action(
                        goal_handle,
                        self._result_failed(completed.domain, completed.code, completed.detail, step_results),
                    )
                if completed.terminal:
                    return self._finish_action(
                        goal_handle,
                        self._result_completed(completed.detail, step_results),
                        succeeded=True,
                    )
                step_index = completed.next_step_index
            return self._finish_action(
                goal_handle,
                self._result_failed("MISSION", 6, "任务没有可执行的下一步骤", step_results),
            )
        finally:
            with self._mission_lock:
                self._active_missions.discard(mission_id)

    def _execute_navigation(self, goal_handle, mission_goal, epoch, step, plan, mission_id):
        """将一个 typed NavigateStep 映射到独立领域 Action，并传播反馈/取消。"""

        if self._navigation_client is None:
            return _navigation_failure("导航 ActionClient 尚未配置", domain="MISSION", code=2)
        if not self._navigation_client.wait_for_server(timeout_sec=0.5):
            return _navigation_failure("导航 ActionServer 尚未就绪", domain="MISSION", code=2)
        if step.navigation is None:
            return _navigation_failure("导航步骤缺少 typed payload", domain="COMMON", code=1)
        request = NavigateToPose.Goal()
        # Action 的 request 字段是完整 RequestContext；上层 Goal 只有其中的
        # MessageContext，不能把两种 ROS 消息直接赋值。request_id 也必须稳定，
        # 便于下游按同一业务请求做幂等处理。
        request.request.context = copy.deepcopy(mission_goal.context)
        request.request.request_id = uuid_to_msg(
            task_id_for_step(mission_id, step.step_id)
        )
        request.request.subject_id = "task_executor"
        request.request.authz_context_id = "mission_execute"
        request.mission_id = uuid_to_msg(mission_id)
        request.step_id = uuid_to_msg(step.step_id)
        request.task_id = uuid_to_msg(task_id_for_step(mission_id, step.step_id))
        request.mission_plan.plan_id = uuid_to_msg(plan.identity.plan_id)
        request.mission_plan.revision = plan.identity.revision
        request.mission_plan.plan_hash = plan.identity.plan_hash
        request.map.map_id = uuid_to_msg(plan.map_identity.map_id)
        request.map.revision = plan.map_identity.revision
        request.map.frame_id = plan.map_identity.frame_id
        request.map.artifact_hash = plan.map_identity.artifact_hash
        _copy_navigation_step(request.step, step.navigation)
        try:
            future = self._navigation_client.send_goal_async(
                request,
                feedback_callback=lambda feedback: self._publish_navigation_feedback(
                    goal_handle, feedback.feedback
                ),
            )
        except Exception as exc:  # noqa: BLE001 - DDS 发送失败也必须返回 Action Result
            return _navigation_failure(f"发送导航 Goal 异常: {exc}", domain="TRANSPORT", code=1)
        deadline = time.monotonic() + NAVIGATION_GOAL_RESPONSE_TIMEOUT_SEC
        stop_reason: str | None = None
        while not future.done() and time.monotonic() < deadline:
            if stop_reason is None:
                if goal_handle.is_cancel_requested:
                    stop_reason = "CANCEL"
                elif not self._session_is_current(epoch) or not self._authorization_valid(mission_id, epoch):
                    stop_reason = "SAFETY"
            time.sleep(0.01)
        if not future.done():
            if stop_reason is not None:
                return _navigation_stop_result(stop_reason)
            return _navigation_failure("导航 Goal 响应超时", domain="TRANSPORT", code=1)
        try:
            handle = future.result()
        except Exception as exc:  # noqa: BLE001
            if stop_reason is not None:
                return _navigation_stop_result(stop_reason)
            return _navigation_failure(f"导航 Goal 响应异常: {exc}", domain="TRANSPORT", code=1)
        if handle is None or not handle.accepted:
            if stop_reason is not None:
                return _navigation_stop_result(stop_reason)
            return _navigation_failure("导航 ActionServer 拒绝 Goal", domain="MISSION", code=2)
        result_future = handle.get_result_async()
        result_deadline = time.monotonic() + NAVIGATION_RESULT_TIMEOUT_SEC
        cancel_sent = False
        while not result_future.done() and time.monotonic() < result_deadline:
            requested_reason = None
            if stop_reason is not None:
                requested_reason = stop_reason
            elif goal_handle.is_cancel_requested:
                requested_reason = "CANCEL"
            elif not self._session_is_current(epoch) or not self._authorization_valid(mission_id, epoch):
                requested_reason = "SAFETY"
            if requested_reason is not None and not cancel_sent:
                cancel_sent = True
                stop_reason = requested_reason
                try:
                    # 一个下游 Goal 最多发送一次取消请求；后续只等待有限时间，
                    # 不在循环里重复创建 DDS 请求。
                    handle.cancel_goal_async()
                except Exception as exc:  # noqa: BLE001
                    return _navigation_failure(
                        f"发送导航取消请求异常: {exc}",
                        domain="TRANSPORT",
                        code=1,
                    )
            time.sleep(0.01)
        if not result_future.done():
            if cancel_sent:
                return _navigation_stop_result(stop_reason or "SAFETY")
            return _navigation_failure("导航 Result 响应超时", domain="TRANSPORT", code=1)
        try:
            result = result_future.result().result
        except Exception as exc:  # noqa: BLE001
            return _navigation_failure(f"读取导航 Result 异常: {exc}", domain="TRANSPORT", code=1)
        # 父任务的取消/安全停止意图优先于下游迟到的普通失败或成功，避免
        # supervisor 已经收口后又被一个旧 Result 改写成“完成”。
        if stop_reason is not None:
            if stop_reason == "CANCEL" and result.outcome != NavigateToPose.Result.CANCELED:
                return _navigation_stop_result("CANCEL")
            if stop_reason == "SAFETY" and result.outcome != NavigateToPose.Result.SAFETY_STOPPED:
                return _navigation_stop_result("SAFETY")
        return result

    @staticmethod
    def _publish_navigation_feedback(goal_handle, feedback) -> None:
        """将下游领域反馈映射为上层 ExecuteMission 的当前步骤进度。"""

        message = ExecuteMission.Feedback()
        message.overall_progress = max(0.0, min(1.0, float(feedback.progress)))
        message.degraded = bool(feedback.degraded)
        message.latest_event = feedback.latest_event
        goal_handle.publish_feedback(message)

    def _lookup_plan(self, goal, goal_handle):
        if self._plan_client is None or not self._plan_client.service_is_ready():
            return None
        request = GetMissionPlan.Request()
        request.request.context = goal.context
        request.request.request_id = uuid_to_msg(uuid_from_msg(goal_handle.goal_id))
        request.request.subject_id = "task_executor"
        request.request.authz_context_id = "mission_execute"
        request.mission_plan = goal.mission_plan
        future = self._plan_client.call_async(request)
        deadline = time.monotonic() + 3.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            return None
        try:
            return future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"GetMissionPlan 调用异常: {exc}")
            return None

    def _authorization_valid(self, mission_id: uuid.UUID, epoch) -> bool:
        return _authorization_snapshot_valid(
            self._authorization,
            self._mission_state,
            mission_id,
            epoch,
            now_ros_ns=self.ros_now_ns,
            now_steady_ns=self.steady_now_ns,
            authorization_received_steady_ns=self._authorization_received_steady_ns,
            mission_state_received_steady_ns=self._mission_state_received_steady_ns,
        )

    def _session_is_current(self, epoch) -> bool:
        return self._active and self.epoch == epoch

    @staticmethod
    def _publish_feedback(goal_handle, step, step_count: int, decision) -> None:
        feedback = ExecuteMission.Feedback()
        feedback.has_current_step_id = True
        feedback.current_step_id = uuid_to_msg(step.step_id)
        feedback.overall_progress = float(step.step_index / max(step_count, 1))
        temp = ResultStatus()
        set_result(
            temp,
            success=decision.accepted,
            domain=decision.domain,
            code=decision.code,
            detail=decision.detail,
        )
        feedback.latest_event = temp.code
        goal_handle.publish_feedback(feedback)

    @staticmethod
    def _append_step_result(step_results, step, *, success: bool, domain: str, code: int, detail: str) -> None:
        """把每步结果写入最终 Action Result，保持可审计的 step index。"""

        step_result = MissionStepResult()
        step_result.step_id = uuid_to_msg(step.step_id)
        step_result.step_index = step.step_index
        step_result.outcome = MissionStepResult.COMPLETED if success else MissionStepResult.FAILED
        step_result.attempt_count = 1
        set_result(
            step_result.status,
            success=success,
            domain=domain,
            code=code,
            detail=detail,
        )
        step_results.append(step_result)

    @staticmethod
    def _finish_action(goal_handle, result, *, succeeded: bool = False, canceled: bool = False):
        if canceled:
            goal_handle.canceled()
        elif succeeded:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    @staticmethod
    def _result_failed(domain: str, code: int, detail: str, step_results):
        return TaskExecutorNode._result_terminal(4, domain, code, detail, step_results)

    @staticmethod
    def _result_completed(detail: str, step_results):
        return TaskExecutorNode._result_terminal(1, "COMMON", 0, detail, step_results)

    @staticmethod
    def _result_terminal(outcome: int, domain: str, code: int, detail: str, step_results):
        result = ExecuteMission.Result()
        result.outcome = outcome
        result.step_results = list(step_results)
        set_result(result.status, success=(outcome == 1 and code == 0), domain=domain, code=code, detail=detail)
        return result


def _goal_from_message(goal) -> TaskGoalSpec:
    return TaskGoalSpec(
        mission_id=uuid_from_msg(goal.mission_id),
        plan_identity=MissionPlanIdentity(
            uuid_from_msg(goal.mission_plan.plan_id),
            int(goal.mission_plan.revision),
            str(goal.mission_plan.plan_hash),
        ),
        map_identity=TaskMapIdentity(
            uuid_from_msg(goal.map.map_id),
            int(goal.map.revision),
            str(goal.map.frame_id),
            str(goal.map.artifact_hash),
        ),
        policy_version=str(goal.policy_version),
        run_id=uuid_from_msg(goal.context.run_id),
        channel_session_id=uuid_from_msg(goal.context.channel_session_id),
    )


def _plan_from_message(message: MissionPlan) -> TaskPlanSpec:
    steps = []
    for step in message.steps:
        timeout_ns = duration_to_ns(step.wait.timeout) if step.has_wait else 0
        steps.append(
            TaskStepSpec(
                step_id=uuid_from_msg(step.step_id),
                step_index=int(step.step_index),
                step_type=int(step.step_type),
                wait_timeout_ns=timeout_ns,
                navigation=_navigation_step_from_message(step) if step.has_navigate else None,
            )
        )
    edges = [
        TaskEdgeSpec(
            from_step_id=uuid_from_msg(edge.from_step_id),
            to_step_id=uuid_from_msg(edge.to_step_id),
            trigger=int(edge.trigger),
            terminal=bool(edge.terminal),
            max_visits=int(edge.max_visits),
        )
        for edge in message.edges
    ]
    return TaskPlanSpec(
        identity=MissionPlanIdentity(
            uuid_from_msg(message.plan_id),
            int(message.revision),
            str(message.plan_hash),
        ),
        map_identity=TaskMapIdentity(
            uuid_from_msg(message.map.map_id),
            int(message.map.revision),
            str(message.map.frame_id),
            str(message.map.artifact_hash),
        ),
        policy_version=str(message.policy_version),
        steps=tuple(steps),
        edges=tuple(edges),
    )


def _navigation_step_from_message(step) -> NavigationStepSpec:
    """从 MissionStep 的 typed payload 提取导航适配器输入。"""

    payload = step.navigate
    pose = payload.target_pose
    return NavigationStepSpec(
        target_pose=NavigationPose(
            frame_id=str(pose.header.frame_id),
            x_m=float(pose.pose.position.x),
            y_m=float(pose.pose.position.y),
            z_m=float(pose.pose.position.z),
            qx=float(pose.pose.orientation.x),
            qy=float(pose.pose.orientation.y),
            qz=float(pose.pose.orientation.z),
            qw=float(pose.pose.orientation.w),
        ),
        has_named_location=bool(payload.has_named_location),
        named_location=str(payload.named_location),
        position_tolerance_m=float(payload.position_tolerance_m),
        yaw_tolerance_rad=float(payload.yaw_tolerance_rad),
        unreachable_policy=int(payload.unreachable_policy),
        strategy_id=str(payload.strategy_id),
    )


def _copy_navigation_step(target, source: NavigationStepSpec) -> None:
    """将纯逻辑导航参数写回领域 Action 的 typed payload。"""

    target.target_pose.header.frame_id = source.target_pose.frame_id
    target.target_pose.pose.position.x = source.target_pose.x_m
    target.target_pose.pose.position.y = source.target_pose.y_m
    target.target_pose.pose.position.z = source.target_pose.z_m
    target.target_pose.pose.orientation.x = source.target_pose.qx
    target.target_pose.pose.orientation.y = source.target_pose.qy
    target.target_pose.pose.orientation.z = source.target_pose.qz
    target.target_pose.pose.orientation.w = source.target_pose.qw
    target.has_named_location = source.has_named_location
    target.named_location = source.named_location
    target.position_tolerance_m = source.position_tolerance_m
    target.yaw_tolerance_rad = source.yaw_tolerance_rad
    target.unreachable_policy = source.unreachable_policy
    target.strategy_id = source.strategy_id


def _navigation_failure(detail: str, *, domain: str, code: int):
    """构造下游不可用时的稳定 NavigateToPose Result。"""

    result = NavigateToPose.Result()
    result.outcome = NavigateToPose.Result.FAILED
    set_result(result.status, success=False, domain=domain, code=code, detail=detail)
    return result


def _navigation_stop_result(reason: str):
    """把上层已确认的取消或安全停止映射为稳定的导航终态。"""

    result = NavigateToPose.Result()
    if reason == "CANCEL":
        result.outcome = NavigateToPose.Result.CANCELED
        set_result(result.status, success=False, domain="COMMON", code=9, detail="导航步骤已取消")
    else:
        result.outcome = NavigateToPose.Result.SAFETY_STOPPED
        set_result(
            result.status,
            success=False,
            domain="MISSION",
            code=6,
            detail="导航步骤因 session 或安全许可失效而停止",
        )
    return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TaskExecutorNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
