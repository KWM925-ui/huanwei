"""独立任务监督器 ROS 2 节点。

本节点是任务状态的唯一发布者，也是 M1/PWA、语音入口和定时器共享的唯一控制服务。
它只接受高层意图、校验任务状态并发布状态/执行授权；它明确不做路径规划、不做感知、
不直接发布车辆命令，也不直接访问 Gazebo、CAN 或真实底盘。
"""

from __future__ import annotations

import uuid

import rclpy
from dg202604_interfaces.action import ExecuteMission
from dg202604_interfaces.msg import ExecutionAuthorization, MissionState, SystemReadiness
from dg202604_interfaces.msg import MissionPlan
from dg202604_interfaces.srv import GetMissionPlan, MissionControl
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType

from ..core.mission import (
    START,
    MissionPlanIdentity,
    MissionRequest,
    MissionSupervisorCore,
    ZERO_UUID,
    EXECUTION_CANCELED,
    EXECUTION_COMPLETED,
    EXECUTION_FAILED,
    EXECUTION_SAFETY_STOPPED,
    EXECUTION_STOPPED,
)
from .common import (
    lease_qos,
    set_context,
    set_freshness,
    set_result,
    spin_node_until_shutdown,
    state_snapshot_qos,
    duration_to_ns,
    freshness_time_quality_valid,
    time_from_msg,
    uuid_from_msg,
    uuid_to_msg,
    time_to_msg,
)
from .p1_03_base import P103LifecycleNode


class MissionSupervisorNode(P103LifecycleNode):
    """把业务意图转换成受版本保护的任务状态，不越权替代安全链。"""

    def __init__(self) -> None:
        super().__init__("mission_supervisor")
        self._core = MissionSupervisorCore()
        self._state_publisher = None
        self._authorization_publisher = None
        self._readiness_subscription = None
        self._control_service = None
        self._plan_client = None
        self._executor_client = None
        self._plan_cache: dict[
            MissionPlanIdentity, tuple[bool, str, int, str, MissionPlan | None]
        ] = {}
        self._plan_lookup_pending: set[MissionPlanIdentity] = set()
        self._executor_goal_handle = None
        self._executor_goal_future = None
        self._executor_result_future = None
        self._executor_mission_id: uuid.UUID | None = None
        self._executor_epoch = None
        self._executor_sequence = 0
        self._timer = None
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._readiness: SystemReadiness | None = None
        self._readiness_received_steady_ns: int | None = None
        self._state_sequence = 0
        self._authorization_sequence = 0
        self._authorization_lease_id = uuid.uuid4()

    def _configure_component(self) -> None:
        # 状态快照使用 transient_local，使重连的上位机直接看到唯一真实状态。
        self._state_publisher = self.create_lifecycle_publisher(
            MissionState, "mission/state", state_snapshot_qos()
        )
        # 执行授权是短租约，不使用 transient_local，旧授权不能在重启后复活。
        self._authorization_publisher = self.create_lifecycle_publisher(
            ExecutionAuthorization,
            "mission/execution_authorization",
            lease_qos(deadline_ms=200, lifespan_ms=150),
        )
        self._readiness_subscription = self.create_subscription(
            SystemReadiness,
            "system/readiness",
            self._on_readiness,
            lease_qos(deadline_ms=400, lifespan_ms=200),
        )
        self._control_service = self.create_service(
            MissionControl, "mission/control", self._on_control
        )
        # supervisor 只通过只读服务确认计划，绝不复制 plan store 的内部数据。
        # supervisor 只发起领域任务 Goal；真正的步骤执行和下游 Action 仍归 task_executor。
        self._executor_client = ActionClient(self, ExecuteMission, 'mission/execute')
        self._plan_client = self.create_client(GetMissionPlan, "mission/plan/get")
        # 授权需要心跳；状态消息也随同一份快照更新，保持 sequence 可审计。
        self._timer = self.create_timer(0.1, self._publish_outputs, clock=self._steady_clock)

    def _cleanup_component(self) -> None:
        # 生命周期清理必须撤销本地缓存，防止旧任务在下一次 session 中被复用。
        self._cancel_executor_goal()
        self._clear_executor_tracking()
        if self._timer is not None:
            self.destroy_timer(self._timer)
            self._timer = None
        if self._readiness_subscription is not None:
            self.destroy_subscription(self._readiness_subscription)
            self._readiness_subscription = None
        if self._control_service is not None:
            self.destroy_service(self._control_service)
            self._control_service = None
        if self._plan_client is not None:
            self.destroy_client(self._plan_client)
            self._plan_client = None
        if self._executor_client is not None:
            self._executor_client.destroy()
            self._executor_client = None
        self._plan_cache.clear()
        self._plan_lookup_pending.clear()
        if self._state_publisher is not None:
            self.destroy_publisher(self._state_publisher)
            self._state_publisher = None
        if self._authorization_publisher is not None:
            self.destroy_publisher(self._authorization_publisher)
            self._authorization_publisher = None
        self._core = MissionSupervisorCore()
        self._readiness = None
        self._readiness_received_steady_ns = None
        self._state_sequence = 0
        self._authorization_sequence = 0
        self._authorization_lease_id = uuid.uuid4()

    def _before_activate(self) -> None:
        # 激活不自动恢复任务；当前快照若来自同一配置周期仍需重新观察授权条件。
        self._authorization_lease_id = uuid.uuid4()
        self._state_sequence = 0
        self._authorization_sequence = 0

    def _before_deactivate(self) -> None:
        # 停用时先请求执行器取消，再清掉本地句柄，避免旧 Goal 影响下一次激活。
        self._cancel_executor_goal()
        self._clear_executor_tracking()

    def _session_changed(self, epoch) -> None:
        # session 轮换会使旧 readiness 和旧执行授权失效，不能自动继续运动。
        self._cancel_executor_goal()
        self._clear_executor_tracking()
        self._readiness = None
        self._readiness_received_steady_ns = None
        # 会话轮换同时结束旧业务任务；否则旧 mission_id 可能在新 run 中被误认为仍可控。
        self._core = MissionSupervisorCore()
        self._plan_cache.clear()
        self._plan_lookup_pending.clear()
        self._authorization_lease_id = uuid.uuid4()
        if self._active:
            self._publish_outputs()

    def _on_readiness(self, message: SystemReadiness) -> None:
        self._readiness = message
        # readiness 的 ROS 时间可能因仿真暂停而停止，所以同时记录本机 steady
        # 时间；START 不能只依赖一条可能已经长时间滞留的 DDS 样本。
        self._readiness_received_steady_ns = self.steady_now_ns

    def _clear_executor_tracking(self) -> None:
        '''清除本地 Action 引用；回调仍会用 epoch 检查并丢弃旧结果。'''

        self._executor_goal_handle = None
        self._executor_goal_future = None
        self._executor_result_future = None
        self._executor_mission_id = None
        self._executor_epoch = None

    def _cancel_executor_goal(self) -> None:
        '''尽力取消当前 Goal；真正的安全终态由执行器 Result 决定。'''

        goal_handle = self._executor_goal_handle
        if goal_handle is None:
            return
        try:
            goal_handle.cancel_goal_async()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(f'请求 task_executor 取消 Goal 失败: {exc}')

    def _executor_action_ready(self) -> bool:
        '''ActionServer 未出现时拒绝 START，避免任务卡在 STARTING。'''

        return bool(self._executor_client is not None and self._executor_client.server_is_ready())

    def _on_control(self, request: MissionControl.Request, response: MissionControl.Response):
        """处理高层意图；START 先经过 immutable_plan_store 的只读校验。"""

        if not self._active or self.epoch is None:
            decision = self._core.reject(
                "COMMON", 2, "mission_supervisor is not active or session is not ready"
            )
        elif not self._control_context_matches_session(request):
            # 上位机请求也必须绑定当前 session；否则旧连接在 session 轮换后
            # 仍可能提交控制意图，尤其是对已有 mission 的 PAUSE/STOP。
            decision = self._core.reject(
                "TRANSPORT", 1, "控制请求不属于当前 run/channel session"
            )
        else:
            normalized = self._request_from_wire(request)
            plan_check = self._ensure_plan_validated(request, normalized)
            if normalized.intent == START and plan_check is None:
                # 服务调用是异步的，不能在单线程 ROS 回调中阻塞等待。
                decision = self._core.reject(
                    "MISSION", 2, "计划正在由 immutable_plan_store 校验，请稍后重试"
                )
            elif normalized.intent == START and plan_check is not True:
                cached_error = (
                    self._plan_cache.get(normalized.mission_plan)
                    if normalized.mission_plan is not None
                    else None
                )
                if cached_error is None:
                    decision = self._core.reject(
                        "MISSION", 3, "任务计划不存在或未通过 immutable_plan_store 校验"
                    )
                else:
                    _, domain, code, detail, _ = cached_error
                    decision = self._core.reject(domain, code, detail)
            elif normalized.intent == START:
                cached_plan = self._plan_cache.get(normalized.mission_plan)
                if cached_plan is None or cached_plan[4] is None:
                    decision = self._core.reject(
                        "MISSION", 3, "任务计划校验通过但内容快照不可用"
                    )
                elif not self._executor_action_ready():
                    decision = self._core.reject(
                        "MISSION", 2, "task_executor ActionServer 尚未就绪"
                    )
                else:
                    decision = self._core.handle(
                        normalized,
                        can_accept_start=self._readiness_allows_start(),
                    )
                    if decision.accepted and not decision.replayed:
                        self._send_executor_goal(decision.snapshot, cached_plan[4])
            else:
                decision = self._core.handle(
                    normalized,
                    can_accept_start=self._readiness_allows_start(),
                )
        response.accepted = decision.accepted
        response.has_mission_id = decision.snapshot.mission_id is not None
        if response.has_mission_id:
            response.mission_id = uuid_to_msg(decision.snapshot.mission_id)
        response.state = self._state_message(decision.snapshot)
        set_result(
            response.status,
            success=decision.accepted,
            domain=decision.domain,
            code=decision.code,
            detail=("idempotent replay: " if decision.replayed else "") + decision.detail,
        )
        if decision.accepted:
            self._publish_outputs()
        return response

    def _control_context_matches_session(self, request: MissionControl.Request) -> bool:
        """校验控制请求携带的 run/channel 身份，阻断旧上位机请求重放。"""

        epoch = self.epoch
        if epoch is None:
            return False
        context = request.request.context
        return (
            uuid_from_msg(context.run_id) == epoch.run_id
            and uuid_from_msg(context.channel_session_id) == epoch.channel_session_id
        )

    def _ensure_plan_validated(
        self,
        wire_request: MissionControl.Request,
        normalized: MissionRequest,
    ) -> bool | None:
        """返回 True/False；None 表示已发起异步查询但结果尚未回来。"""

        if normalized.intent != START:
            return True
        identity = normalized.mission_plan
        if identity is None:
            return False
        cached = self._plan_cache.get(identity)
        if cached is not None:
            return cached[0]
        if not identity.valid:
            self._plan_cache[identity] = (
                False,
                "COMMON",
                1,
                "任务计划引用格式无效",
                None,
            )
            return False
        if identity in self._plan_lookup_pending:
            return None
        if self._plan_client is None or not self._plan_client.service_is_ready():
            return None

        service_request = GetMissionPlan.Request()
        service_request.request = wire_request.request
        service_request.mission_plan.plan_id = uuid_to_msg(identity.plan_id)
        service_request.mission_plan.revision = identity.revision
        service_request.mission_plan.plan_hash = identity.plan_hash
        request_epoch = self.epoch
        self._plan_lookup_pending.add(identity)
        future = self._plan_client.call_async(service_request)

        def done(completed) -> None:
            self._plan_lookup_pending.discard(identity)
            # session 轮换后，旧服务响应不能回写新 session 的计划缓存。
            if request_epoch != self.epoch:
                return
            try:
                result = completed.result()
                returned = result.mission_plan
                returned_identity = MissionPlanIdentity(
                    uuid_from_msg(returned.plan_id),
                    int(returned.revision),
                    str(returned.plan_hash),
                )
                valid = bool(
                    result.status.success
                    and result.has_mission_plan
                    and returned_identity == identity
                )
                domain = str(result.status.code.domain)
                code = int(result.status.code.code)
                detail = str(result.status.detail)
            except Exception as exc:  # noqa: BLE001
                valid = False
                domain, code, detail = "TRANSPORT", 1, f"计划读取服务调用失败: {exc}"
            # 计划内容的结果可以缓存；请求上下文/会话错误不能缓存。
            # 否则一次无效调用会把随后合法调用卡在旧失败结果上。
            if valid or domain != "TRANSPORT":
                self._plan_cache[identity] = (
                    valid,
                    domain,
                    code,
                    detail,
                    returned if valid else None,
                )

        future.add_done_callback(done)
        return None

    def _request_from_wire(self, request: MissionControl.Request) -> MissionRequest:
        context = request.request
        plan = None
        if request.has_mission_plan:
            plan = MissionPlanIdentity(
                plan_id=uuid_from_msg(request.mission_plan.plan_id),
                revision=int(request.mission_plan.revision),
                plan_hash=str(request.mission_plan.plan_hash),
            )
        target = uuid_from_msg(request.target_mission_id) if request.has_target_mission_id else None
        expected = (
            int(request.expected_state_revision)
            if request.has_expected_state_revision
            else None
        )
        return MissionRequest(
            request_id=uuid_from_msg(context.request_id),
            source=str(context.context.source),
            subject_id=str(context.subject_id),
            authz_context_id=str(context.authz_context_id),
            intent=int(request.intent),
            mission_plan=plan,
            target_mission_id=target,
            expected_state_revision=expected,
            reason=str(request.reason),
        )

    def _send_executor_goal(self, snapshot, plan: MissionPlan) -> None:
        '''把已校验的 typed 计划转换成唯一一个 ExecuteMission Goal。'''

        epoch = self.epoch
        mission_id = snapshot.mission_id
        if epoch is None or mission_id is None or self._executor_client is None:
            self._finish_executor_before_run('MISSION', 2, '执行器 Action 不可用')
            return
        goal = ExecuteMission.Goal()
        self._executor_sequence += 1
        set_context(
            goal.context,
            run_id=epoch.run_id,
            producer_boot_id=self.producer_boot_id,
            channel_session_id=epoch.channel_session_id,
            sequence=self._executor_sequence,
            source='mission_supervisor',
        )
        goal.mission_id = uuid_to_msg(mission_id)
        goal.mission_plan.plan_id = plan.plan_id
        goal.mission_plan.revision = plan.revision
        goal.mission_plan.plan_hash = plan.plan_hash
        goal.map = plan.map
        goal.policy_version = plan.policy_version
        self._executor_mission_id = mission_id
        self._executor_epoch = epoch
        try:
            future = self._executor_client.send_goal_async(
                goal,
                feedback_callback=lambda message: self._on_executor_feedback(
                    message, epoch, mission_id
                ),
            )
        except Exception as exc:  # noqa: BLE001
            self._finish_executor_before_run('TRANSPORT', 1, f'发送任务 Goal 失败: {exc}')
            return
        self._executor_goal_future = future
        future.add_done_callback(
            lambda completed: self._on_executor_goal_response(
                completed, epoch, mission_id
            )
        )

    def _on_executor_goal_response(self, future, epoch, mission_id: uuid.UUID) -> None:
        '''Goal 被接受后才把 STARTING 推进到 RUNNING，并开启授权租约。'''

        try:
            goal_handle = future.result()
        except Exception as exc:  # noqa: BLE001
            if self._executor_epoch == epoch and self.epoch == epoch:
                self._finish_executor_before_run('TRANSPORT', 1, f'执行器 Goal 响应失败: {exc}')
            return
        if (
            self._executor_epoch != epoch
            or self.epoch != epoch
            or self._executor_mission_id != mission_id
        ):
            if goal_handle is not None and goal_handle.accepted:
                goal_handle.cancel_goal_async()
            return
        self._executor_goal_future = None
        if not goal_handle.accepted:
            self._finish_executor_before_run('MISSION', 2, 'task_executor 拒绝了任务 Goal')
            return
        self._executor_goal_handle = goal_handle
        ready = self._core.executor_ready(mission_id)
        if not ready.accepted:
            # 任务可能在 Goal 返回前已经被取消；让执行器收到取消请求后自行收口。
            goal_handle.cancel_goal_async()
            return
        self._publish_outputs()
        result_future = goal_handle.get_result_async()
        self._executor_result_future = result_future
        result_future.add_done_callback(
            lambda completed: self._on_executor_result(
                completed, epoch, mission_id
            )
        )

    def _on_executor_feedback(self, feedback_message, epoch, mission_id: uuid.UUID) -> None:
        '''只把当前 session 的 Action 反馈映射为显示进度，不改变授权语义。'''

        if (
            self._executor_epoch != epoch
            or self.epoch != epoch
            or self._executor_mission_id != mission_id
        ):
            return
        feedback = feedback_message.feedback
        decision = self._core.executor_feedback(
            mission_id,
            overall_progress=float(feedback.overall_progress),
            detail='task_executor 已回报当前步骤进度',
        )
        if decision.accepted:
            self._publish_outputs()

    def _on_executor_result(self, future, epoch, mission_id: uuid.UUID) -> None:
        '''Action Result 是业务终态的唯一来源；异常按失败处理。'''

        if (
            self._executor_epoch != epoch
            or self.epoch != epoch
            or self._executor_mission_id != mission_id
        ):
            return
        try:
            result = future.result().result
            outcome = int(result.outcome)
            domain = str(result.status.code.domain)
            code = int(result.status.code.code)
            detail = str(result.status.detail)
        except Exception as exc:  # noqa: BLE001
            outcome = EXECUTION_FAILED
            domain, code, detail = 'TRANSPORT', 1, f'读取执行器 Result 失败: {exc}'
        self._clear_executor_tracking()
        decision = self._core.executor_result(
            mission_id,
            outcome=outcome,
            domain=domain,
            code=code,
            detail=detail,
        )
        if decision.accepted:
            self._publish_outputs()

    def _finish_executor_before_run(self, domain: str, code: int, detail: str) -> None:
        '''Goal 尚未进入 RUNNING 时的失败统一收口，避免留下 STARTING。'''

        mission_id = self._executor_mission_id
        epoch = self._executor_epoch
        if mission_id is None or epoch is None or self.epoch != epoch:
            self._clear_executor_tracking()
            return
        self._clear_executor_tracking()
        decision = self._core.executor_result(
            mission_id,
            outcome=EXECUTION_FAILED,
            domain=domain,
            code=code,
            detail=detail,
        )
        if decision.accepted:
            self._publish_outputs()

    def _readiness_allows_start(self) -> bool:
        """只把当前 session 的完整 readiness 租约当成可开始依据。"""

        message = self._readiness
        if message is None or self.epoch is None:
            return False
        if self._readiness_received_steady_ns is None:
            return False
        age_ns = self.steady_now_ns - self._readiness_received_steady_ns
        valid_for_ns = duration_to_ns(message.lease.freshness.valid_for)
        origin_age_ns = duration_to_ns(message.lease.freshness.max_transport_age)
        generated_ros_ns = time_from_msg(message.lease.freshness.generated_stamp)
        now_ros_ns = self.ros_now_ns
        if age_ns < 0 or valid_for_ns <= 0 or origin_age_ns <= 0 or generated_ros_ns <= 0:
            return False
        if age_ns > min(valid_for_ns, self.profile.readiness_valid_for_ns):
            return False
        # Receipt age alone cannot prove that a message was generated recently:
        # a delayed but newly received sample must also satisfy its declared
        # ROS-time transport-age budget.
        if now_ros_ns < generated_ros_ns or now_ros_ns - generated_ros_ns > min(
            origin_age_ns, self.profile.readiness_max_origin_age_ns
        ):
            return False
        return bool(
            message.status.success
            and message.can_accept_start
            and message.motion_ready
            and message.work_ready
            and uuid_from_msg(message.lease.context.run_id) == self.epoch.run_id
            and uuid_from_msg(message.lease.context.channel_session_id)
            == self.epoch.channel_session_id
            and not message.lease.revoked
            and message.lease.context.source == "system_manager"
            and freshness_time_quality_valid(message.lease.freshness)
        )

    def _identity(self) -> tuple[uuid.UUID, uuid.UUID]:
        if self.epoch is None:
            return ZERO_UUID, ZERO_UUID
        return self.epoch.run_id, self.epoch.channel_session_id

    def _state_message(self, snapshot):
        run_id, channel_session_id = self._identity()
        message = MissionState()
        now_ns = self.ros_now_ns
        message.header.stamp = time_to_msg(now_ns)
        self._state_sequence += 1
        set_context(
            message.context,
            run_id=run_id,
            producer_boot_id=self.producer_boot_id,
            channel_session_id=channel_session_id,
            sequence=self._state_sequence,
            source="mission_supervisor",
        )
        message.has_mission_id = snapshot.mission_id is not None
        if message.has_mission_id:
            message.mission_id = uuid_to_msg(snapshot.mission_id)
        message.state = snapshot.state
        message.state_revision = snapshot.state_revision
        message.has_current_step_id = False
        message.overall_progress = float(snapshot.overall_progress)
        set_result(
            message.last_transition,
            success=snapshot.last_code == 0,
            domain=snapshot.last_domain,
            code=snapshot.last_code,
            detail=snapshot.last_detail,
        )
        allowed = snapshot.next_allowed_intents
        message.can_pause = MissionState.INTENT_PAUSE in allowed
        message.can_resume = MissionState.INTENT_RESUME in allowed
        message.can_return_home = MissionState.INTENT_RETURN_HOME in allowed
        message.can_cancel = MissionState.INTENT_CANCEL in allowed
        message.next_allowed_intents = list(allowed)
        return message

    def _publish_outputs(self) -> None:
        if not self._active or self._state_publisher is None or self.epoch is None:
            return
        if not self._state_publisher.is_activated:
            return
        snapshot = self._core.snapshot
        self._state_publisher.publish(self._state_message(snapshot))
        if self._authorization_publisher is not None and self._authorization_publisher.is_activated:
            self._authorization_publisher.publish(self._authorization_message(snapshot))

    def _authorization_message(self, snapshot):
        run_id, channel_session_id = self._identity()
        message = ExecutionAuthorization()
        now_ns = self.ros_now_ns
        self._authorization_sequence += 1
        set_context(
            message.lease.context,
            run_id=run_id,
            producer_boot_id=self.producer_boot_id,
            channel_session_id=channel_session_id,
            sequence=self._authorization_sequence,
            source="mission_supervisor",
        )
        message.lease.lease_id = uuid_to_msg(self._authorization_lease_id)
        active = snapshot.state == MissionState.RUNNING and snapshot.mission_id is not None
        set_freshness(
            message.lease.freshness,
            stamp_ns=now_ns,
            max_age_ms=150,
            valid_for_ms=400,
            sim_time=True,
        )
        message.lease.revoked = not active
        set_result(
            message.lease.revoke_status,
            success=active,
            domain="COMMON" if active else "MISSION",
            code=0 if active else 1,
            detail=(
                "execution authorization active"
                if active
                else "execution authorization revoked"
            ),
        )
        message.mission_id = uuid_to_msg(snapshot.mission_id or ZERO_UUID)
        message.mode = ExecutionAuthorization.MODE_AUTONOMOUS
        message.allowed_sources = ["trajectory_controller"] if active else []
        return message


def main(args=None) -> None:
    rclpy.init(args=args)
    spin_node_until_shutdown(MissionSupervisorNode())


if __name__ == "__main__":
    main()
