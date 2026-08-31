"""P1-09 导航领域 ActionServer。

本节点只负责把 ``NavigateToPose`` 的领域契约交给可替换的 navigation
provider，并把结果映射回 Action。当前 provider 通过内部
``trajectory/follow`` Action 调用独立的 ``trajectory_controller``；导航节点
本身绝不发布车辆命令，也不绕过
``command_arbiter -> safety_gate -> vehicle_backend``。
"""

from __future__ import annotations

import copy
import threading
import time
import uuid

import rclpy
from dg202604_interfaces.action import FollowTrajectory, NavigateToPose
from dg202604_interfaces.msg import ExecutionAuthorization, MissionState, ResultStatus
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor

from ..core.mission_plan import MissionPlanIdentity, ZERO_UUID
from ..core.navigation_adapter import (
    NavigationAdapterCore,
    NavigationFeedback,
    NavigationIdentity,
    NavigationOutcome,
    NavigationPose,
    NavigationProviderResult,
    NavigationStepSpec,
)
from ..core.task_executor import TaskMapIdentity, task_id_for_step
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
TRAJECTORY_GOAL_RESPONSE_TIMEOUT_SEC = 3.0
TRAJECTORY_RESULT_TIMEOUT_SEC = 30.0


def _pose_from_message(message) -> NavigationPose:
    """把 ROS PoseStamped 转为不依赖 ROS 的 provider 输入。"""

    pose = message.pose
    return NavigationPose(
        frame_id=str(message.header.frame_id),
        x_m=float(pose.position.x),
        y_m=float(pose.position.y),
        z_m=float(pose.position.z),
        qx=float(pose.orientation.x),
        qy=float(pose.orientation.y),
        qz=float(pose.orientation.z),
        qw=float(pose.orientation.w),
    )


def _step_from_goal(goal) -> NavigationStepSpec:
    """复制 typed NavigateStep，避免 provider 持有可变 ROS 消息。"""

    step = goal.step
    return NavigationStepSpec(
        target_pose=_pose_from_message(step.target_pose),
        has_named_location=bool(step.has_named_location),
        named_location=str(step.named_location),
        position_tolerance_m=float(step.position_tolerance_m),
        yaw_tolerance_rad=float(step.yaw_tolerance_rad),
        unreachable_policy=int(step.unreachable_policy),
        strategy_id=str(step.strategy_id),
    )


class _RosTrajectoryProvider:
    """把纯逻辑 provider 调用转为 trajectory_controller Action 请求。"""

    def __init__(self, node: "NavigationExecutorNode") -> None:
        self._node = node

    def execute_for_identity(
        self,
        identity: NavigationIdentity,
        step: NavigationStepSpec,
        *,
        feedback,
        stop_requested,
    ) -> NavigationProviderResult:
        client = self._node._trajectory_client
        if client is None:
            return _provider_failure("轨迹控制 ActionClient 尚未配置", "TRANSPORT", 1)
        if not client.wait_for_server(timeout_sec=0.5):
            return _provider_failure("轨迹控制 ActionServer 尚未就绪", "TRANSPORT", 1)
        stop = stop_requested()
        if stop is not None:
            return _provider_stop(stop)
        epoch = self._node.epoch
        if epoch is None:
            return _provider_stop("SAFETY")
        goal = FollowTrajectory.Goal()
        goal.request.context.run_id = uuid_to_msg(epoch.run_id)
        goal.request.context.channel_session_id = uuid_to_msg(epoch.channel_session_id)
        goal.request.context.producer_boot_id = uuid_to_msg(self._node.producer_boot_id)
        goal.request.context.schema_version.major = 1
        goal.request.context.schema_version.minor = 0
        goal.request.context.schema_version.patch = 0
        goal.request.context.sequence = 1
        goal.request.context.source = "navigation_executor"
        goal.request.request_id = uuid_to_msg(identity.task_id)
        goal.request.subject_id = "navigation_executor"
        goal.request.authz_context_id = "mission_execute"
        goal.mission_id = uuid_to_msg(identity.mission_id)
        goal.step_id = uuid_to_msg(identity.step_id)
        goal.task_id = uuid_to_msg(identity.task_id)
        goal.mission_plan.plan_id = uuid_to_msg(identity.plan_identity.plan_id)
        goal.mission_plan.revision = identity.plan_identity.revision
        goal.mission_plan.plan_hash = identity.plan_identity.plan_hash
        goal.map.map_id = uuid_to_msg(identity.map_identity.map_id)
        goal.map.revision = identity.map_identity.revision
        goal.map.frame_id = identity.map_identity.frame_id
        goal.map.artifact_hash = identity.map_identity.artifact_hash
        _copy_step_to_wire(goal.step, step)
        try:
            future = client.send_goal_async(
                goal,
                feedback_callback=lambda item: feedback(_feedback_from_wire(item.feedback)),
            )
        except Exception as exc:  # noqa: BLE001 - 传输边界必须收敛
            return _provider_failure(f"发送轨迹 Goal 异常: {exc}", "TRANSPORT", 1)

        deadline = time.monotonic() + TRAJECTORY_GOAL_RESPONSE_TIMEOUT_SEC
        stop_reason = None
        while not future.done() and time.monotonic() < deadline:
            stop_reason = stop_requested()
            if stop_reason is not None:
                break
            time.sleep(0.01)
        if not future.done():
            if stop_reason is not None:
                return _provider_stop(stop_reason)
            return _provider_failure("轨迹 Goal 响应超时", "TRANSPORT", 1)
        try:
            handle = future.result()
        except Exception as exc:  # noqa: BLE001
            return _provider_failure(f"轨迹 Goal 响应异常: {exc}", "TRANSPORT", 1)
        if handle is None or not handle.accepted:
            return _provider_failure("trajectory_controller 拒绝 Goal", "MISSION", 2)

        result_future = handle.get_result_async()
        deadline = time.monotonic() + TRAJECTORY_RESULT_TIMEOUT_SEC
        cancel_sent = False
        while not result_future.done() and time.monotonic() < deadline:
            requested = stop_requested()
            if requested is not None and not cancel_sent:
                cancel_sent = True
                stop_reason = requested
                try:
                    handle.cancel_goal_async()
                except Exception as exc:  # noqa: BLE001
                    return _provider_failure(f"发送轨迹取消请求异常: {exc}", "TRANSPORT", 1)
            time.sleep(0.01)
        if not result_future.done():
            if cancel_sent:
                return _provider_stop(stop_reason or "SAFETY")
            return _provider_failure("轨迹 Result 响应超时", "TRANSPORT", 1)
        try:
            wire = result_future.result().result
        except Exception as exc:  # noqa: BLE001
            return _provider_failure(f"读取轨迹 Result 异常: {exc}", "TRANSPORT", 1)
        if cancel_sent and stop_reason is not None:
            if stop_reason == "CANCEL" and wire.outcome != FollowTrajectory.Result.CANCELED:
                return _provider_stop("CANCEL")
            if stop_reason == "SAFETY" and wire.outcome != FollowTrajectory.Result.SAFETY_STOPPED:
                return _provider_stop("SAFETY")
        return _provider_result(wire)


def _copy_step_to_wire(target, source: NavigationStepSpec) -> None:
    """把 ROS 无关步骤写回内部 Action 的 typed 字段。"""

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


def _feedback_from_wire(message) -> NavigationFeedback:
    return NavigationFeedback(
        phase=int(message.phase),
        progress=float(message.progress),
        distance_remaining_m=float(message.distance_remaining_m),
        replan_count=int(message.replan_count),
        degraded=bool(message.degraded),
        detail="trajectory_controller 正在执行",
    )


def _provider_failure(detail: str, domain: str, code: int) -> NavigationProviderResult:
    return NavigationProviderResult(
        outcome=NavigationOutcome.FAILED,
        domain=domain,
        code=code,
        detail=detail,
    )


def _provider_stop(reason: str) -> NavigationProviderResult:
    if reason == "CANCEL":
        return NavigationProviderResult(
            outcome=NavigationOutcome.CANCELED,
            domain="COMMON",
            code=9,
            detail="轨迹控制请求已取消",
        )
    return NavigationProviderResult(
        outcome=NavigationOutcome.SAFETY_STOPPED,
        domain="MISSION",
        code=6,
        detail="轨迹控制因 session 或安全许可失效而停止",
    )


def _provider_result(message) -> NavigationProviderResult:
    outcome = int(message.outcome)
    if outcome not in {int(item) for item in NavigationOutcome}:
        return _provider_failure("trajectory_controller 返回未知 outcome", "INTERFACE", 1)
    final_pose = _pose_from_message(message.final_pose) if message.has_final_pose else None
    status = message.status
    position_error = float(message.position_error_m) if message.has_error_metrics else None
    yaw_error = float(message.yaw_error_rad) if message.has_error_metrics else None
    path_length = float(message.path_length_m) if message.has_error_metrics else None
    if outcome == NavigationOutcome.COMPLETED and not status.success:
        return _provider_failure("trajectory_controller 成功结果缺少成功状态", "BACKEND", 2)
    return NavigationProviderResult(
        outcome=outcome,
        domain=str(status.code.domain),
        code=int(status.code.code),
        detail=str(status.detail),
        final_pose=final_pose,
        position_error_m=position_error,
        yaw_error_rad=yaw_error,
        path_length_m=path_length,
        replan_count=max(0, int(message.replan_count)),
        attempt_count=max(1, int(message.attempt_count)),
    )


class NavigationExecutorNode(P103LifecycleNode):
    """暴露导航领域 Action，并绑定当前 session 与执行租约。"""

    def __init__(self) -> None:
        super().__init__("navigation_executor")
        self._action_server = None
        self._trajectory_client = None
        # 外层 Action 执行会同步等待内部 trajectory/follow。两者必须位于
        # 可重入组，才能让第二个 executor 线程处理内部 Goal/Result、取消请求；
        # session、任务和授权订阅继续留在默认组并在执行期间刷新。
        self._action_callback_group = ReentrantCallbackGroup()
        # 领域订阅单独命名，不能覆盖 rclpy.Node 内部的 ``_subscriptions``。
        # Node 依靠该内部列表把所有 DDS 订阅交给 executor 调度。
        self._domain_subscriptions = []
        self._authorization: ExecutionAuthorization | None = None
        self._authorization_received_steady_ns: int | None = None
        self._mission_state: MissionState | None = None
        self._mission_state_received_steady_ns: int | None = None
        self._adapter = NavigationAdapterCore()
        self._reserved: set[tuple[uuid.UUID, uuid.UUID, uuid.UUID]] = set()
        self._active_keys: set[tuple[uuid.UUID, uuid.UUID, uuid.UUID]] = set()
        self._lock = threading.RLock()
        self._last_stop_diagnostic: str | None = None
        # ActionServer 在节点尚未 ACTIVE 或 session 正在轮换时仍可能先被
        # DDS 发现。只记录一次具体拒绝字段，便于区分生命周期竞态、身份
        # 不匹配和重复任务；该诊断不改变 fail-closed 的 Goal 判定。
        self._last_goal_reject_diagnostic: str | None = None

    def _configure_component(self) -> None:
        # ActionServer 在 inactive 时也可能被发现；Goal 和执行回调都再次检查 _active。
        self._action_server = ActionServer(
            self,
            NavigateToPose,
            "task/navigate_to_pose",
            execute_callback=self._execute_goal,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._action_callback_group,
        )
        # 导航执行器只调用内部轨迹 Action；候选命令由独立控制器发布。
        self._trajectory_client = ActionClient(
            self,
            FollowTrajectory,
            "trajectory/follow",
            callback_group=self._action_callback_group,
        )
        self._domain_subscriptions = [
            self.create_subscription(
                ExecutionAuthorization,
                "mission/execution_authorization",
                self._on_authorization,
                lease_qos(deadline_ms=200, lifespan_ms=150),
            ),
            self.create_subscription(
                MissionState,
                "mission/state",
                self._on_mission_state,
                state_snapshot_qos(),
            ),
        ]

    def _cleanup_component(self) -> None:
        if self._action_server is not None:
            self._action_server.destroy()
            self._action_server = None
        if self._trajectory_client is not None:
            self._trajectory_client.destroy()
            self._trajectory_client = None
        for subscription in self._domain_subscriptions:
            self.destroy_subscription(subscription)
        self._domain_subscriptions = []
        self._adapter = NavigationAdapterCore()
        with self._lock:
            self._authorization = None
            self._mission_state = None
            self._authorization_received_steady_ns = None
            self._mission_state_received_steady_ns = None
            self._reserved.clear()
            self._active_keys.clear()
            self._last_stop_diagnostic = None
            self._last_goal_reject_diagnostic = None

    def _before_activate(self) -> None:
        with self._lock:
            self._authorization = None
            self._mission_state = None
            self._authorization_received_steady_ns = None
            self._mission_state_received_steady_ns = None
            self._reserved.clear()
            self._active_keys.clear()
            self._last_stop_diagnostic = None
            self._last_goal_reject_diagnostic = None
        if self._trajectory_client is not None:
            self._adapter = NavigationAdapterCore(_RosTrajectoryProvider(self))

    def _session_changed(self, _epoch) -> None:
        # session 轮换立即撤销缓存授权；正在执行的 provider 由 stop_requested 收口。
        with self._lock:
            self._authorization = None
            self._mission_state = None
            self._authorization_received_steady_ns = None
            self._mission_state_received_steady_ns = None
            self._last_goal_reject_diagnostic = None
        self._adapter = NavigationAdapterCore(_RosTrajectoryProvider(self))

    def _before_deactivate(self) -> None:
        with self._lock:
            self._authorization = None
            self._mission_state = None
            self._authorization_received_steady_ns = None
            self._mission_state_received_steady_ns = None

    def _on_authorization(self, message: ExecutionAuthorization) -> None:
        snapshot = copy.deepcopy(message)
        received = self.steady_now_ns
        with self._lock:
            self._authorization = snapshot
            self._authorization_received_steady_ns = received

    def _on_mission_state(self, message: MissionState) -> None:
        snapshot = copy.deepcopy(message)
        received = self.steady_now_ns
        with self._lock:
            self._mission_state = snapshot
            self._mission_state_received_steady_ns = received

    def _goal_callback(self, goal_request: NavigateToPose.Goal) -> GoalResponse:
        """快速检查身份；地图/策略和 provider 结果在执行线程中再次校验。"""

        if not self._active or self.epoch is None:
            return self._reject_goal("navigation_inactive_or_session_missing", goal_request)
        mission_id = uuid_from_msg(goal_request.mission_id)
        step_id = uuid_from_msg(goal_request.step_id)
        task_id = uuid_from_msg(goal_request.task_id)
        if ZERO_UUID in (mission_id, step_id, task_id):
            return self._reject_goal("mission_step_or_task_id_zero", goal_request)
        if ZERO_UUID in (
            uuid_from_msg(goal_request.mission_plan.plan_id),
            uuid_from_msg(goal_request.map.map_id),
        ):
            return self._reject_goal("plan_or_map_id_zero", goal_request)
        if (
            uuid_from_msg(goal_request.request.context.run_id) != self.epoch.run_id
            or uuid_from_msg(goal_request.request.context.channel_session_id)
            != self.epoch.channel_session_id
        ):
            return self._reject_goal("request_session_identity_mismatch", goal_request)
        key = (mission_id, step_id, task_id)
        with self._lock:
            if key in self._reserved or key in self._active_keys:
                return self._reject_goal("duplicate_goal_key", goal_request)
            self._reserved.add(key)
        self._last_goal_reject_diagnostic = None
        return GoalResponse.ACCEPT

    def _reject_goal(self, reason: str, goal_request: NavigateToPose.Goal) -> GoalResponse:
        """记录一次 Goal 拒绝的具体身份/生命周期原因，保持原有拒绝语义。"""

        current = self.epoch
        request_context = goal_request.request.context
        try:
            request_epoch = (
                uuid_from_msg(request_context.run_id),
                uuid_from_msg(request_context.channel_session_id),
            )
        except (TypeError, ValueError):
            request_epoch = "invalid"
        diagnostic = (
            f"reason={reason} active={self._active} current_epoch={current} "
            f"request_epoch={request_epoch} session_sequence={self._session_sequence}"
        )
        if diagnostic != self._last_goal_reject_diagnostic:
            self.get_logger().warning(f"navigation goal rejected: {diagnostic}")
            self._last_goal_reject_diagnostic = diagnostic
        return GoalResponse.REJECT

    @staticmethod
    def _cancel_callback(_goal_handle) -> CancelResponse:
        # provider 通过 stop_requested 观察取消；Action 生命周期在执行线程中收口。
        return CancelResponse.ACCEPT

    def _execute_goal(self, goal_handle):
        goal = goal_handle.request
        key = (
            uuid_from_msg(goal.mission_id),
            uuid_from_msg(goal.step_id),
            uuid_from_msg(goal.task_id),
        )
        with self._lock:
            self._reserved.discard(key)
            self._active_keys.add(key)
        try:
            epoch = self.epoch
            if epoch is None:
                return self._finish(goal_handle, self._result(
                    NavigationOutcome.SAFETY_STOPPED,
                    "TRANSPORT",
                    1,
                    "当前没有有效 session",
                ))
            try:
                identity = NavigationIdentity(
                    mission_id=key[0],
                    step_id=key[1],
                    task_id=key[2],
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
                )
                step = _step_from_goal(goal)
            except (TypeError, ValueError, OverflowError) as exc:
                return self._finish(goal_handle, self._result(
                    NavigationOutcome.FAILED,
                    "COMMON",
                    1,
                    f"导航 Goal 转换失败: {exc}",
                ))

            def stop_requested() -> str | None:
                if goal_handle.is_cancel_requested:
                    return "CANCEL"
                if not self._execution_is_current(key[0], epoch):
                    diagnostic = self._execution_diagnostic(key[0], epoch)
                    if diagnostic != self._last_stop_diagnostic:
                        self.get_logger().warning(
                            f"navigation execution lease failed: {diagnostic}"
                        )
                        self._last_stop_diagnostic = diagnostic
                    return "SAFETY"
                self._last_stop_diagnostic = None
                return None

            execution = self._adapter.execute(
                identity,
                step,
                feedback=lambda item: self._publish_feedback(goal_handle, item),
                stop_requested=stop_requested,
            )
            result = execution.result
            # provider 不能忽略已经到达的取消/安全停止请求。
            final_stop = stop_requested()
            if final_stop is not None and result.outcome == NavigationOutcome.COMPLETED:
                result = self._stop_result(final_stop)
            wire_result = self._result(
                result.outcome,
                result.domain,
                result.code,
                result.detail,
                result=result,
            )
            return self._finish(goal_handle, wire_result)
        finally:
            with self._lock:
                self._active_keys.discard(key)

    @staticmethod
    def _stop_result(reason: str):
        """把 provider 忽略的最后一刻停止请求收敛为 Action 结果。"""

        if reason == "CANCEL":
            return NavigationAdapterCore._stop_result(reason)
        return NavigationAdapterCore._stop_result("SAFETY")

    def _execution_is_current(self, mission_id: uuid.UUID, epoch) -> bool:
        """动作服务端独立检查短租约，防止任意客户端绕过 supervisor 直接执行。"""

        if not self._active or self.epoch != epoch:
            return False
        with self._lock:
            state = self._mission_state
            state_received = self._mission_state_received_steady_ns
            message = self._authorization
            received = self._authorization_received_steady_ns
        if state is None or state_received is None:
            return False
        if self.steady_now_ns - state_received > SNAPSHOT_MAX_AGE_NS:
            return False
        if (
            uuid_from_msg(state.context.run_id) != epoch.run_id
            or uuid_from_msg(state.context.channel_session_id) != epoch.channel_session_id
            or not state.has_mission_id
            or uuid_from_msg(state.mission_id) != mission_id
            or state.state != MissionState.RUNNING
        ):
            return False
        if message is None or received is None:
            return False
        freshness = message.lease.freshness
        generated_ns = time_from_msg(freshness.generated_stamp)
        max_age_ns = duration_to_ns(freshness.max_transport_age)
        valid_for_ns = duration_to_ns(freshness.valid_for)
        if generated_ns <= 0 or max_age_ns <= 0 or valid_for_ns <= 0:
            return False
        if self.steady_now_ns - received > min(valid_for_ns, SNAPSHOT_MAX_AGE_NS):
            return False
        now_ros_ns = self.ros_now_ns
        if now_ros_ns < generated_ns or now_ros_ns - generated_ns > min(max_age_ns, SNAPSHOT_MAX_AGE_NS):
            return False
        return (
            uuid_from_msg(message.lease.context.run_id) == epoch.run_id
            and uuid_from_msg(message.lease.context.channel_session_id)
            == epoch.channel_session_id
            and uuid_from_msg(message.mission_id) == mission_id
            and not message.lease.revoked
            and freshness_time_quality_valid(freshness)
        )

    def _execution_diagnostic(self, mission_id: uuid.UUID, epoch) -> str:
        """返回导航执行租约的首个拒绝字段，不改变实际安全判定。"""

        if not self._active or self.epoch != epoch:
            return (
                f"controller_active={self._active},current_epoch={self.epoch},"
                f"expected_epoch={epoch}"
            )
        with self._lock:
            state = self._mission_state
            state_received = self._mission_state_received_steady_ns
            message = self._authorization
            received = self._authorization_received_steady_ns
        now_steady = self.steady_now_ns
        if state is None or state_received is None:
            return "mission/state 未收到"
        state_age_ns = now_steady - state_received
        if state_age_ns < 0 or state_age_ns > SNAPSHOT_MAX_AGE_NS:
            return f"mission/state 本地接收已过期: age_ns={state_age_ns}"
        if uuid_from_msg(state.context.run_id) != epoch.run_id:
            return "mission/state run_id 与当前 session 不匹配"
        if uuid_from_msg(state.context.channel_session_id) != epoch.channel_session_id:
            return "mission/state channel_session_id 与当前 session 不匹配"
        if not state.has_mission_id or uuid_from_msg(state.mission_id) != mission_id:
            return "mission/state mission_id 不匹配"
        if state.state != MissionState.RUNNING:
            return f"mission/state 不是 RUNNING: state={state.state}"
        if message is None or received is None:
            return "mission/execution_authorization 未收到"
        freshness = message.lease.freshness
        generated_ns = time_from_msg(freshness.generated_stamp)
        max_age_ns = duration_to_ns(freshness.max_transport_age)
        valid_for_ns = duration_to_ns(freshness.valid_for)
        local_age_ns = now_steady - received
        now_ros_ns = self.ros_now_ns
        source_age_ns = now_ros_ns - generated_ns
        summary = (
            f"local_age_ns={local_age_ns},source_age_ns={source_age_ns},"
            f"max_transport_age_ns={max_age_ns},valid_for_ns={valid_for_ns},"
            f"revoked={bool(message.lease.revoked)},"
            f"time_quality={bool(freshness.time_quality.source_stamp_valid)}/"
            f"{int(freshness.time_quality.sync_state)}"
        )
        if generated_ns <= 0 or max_age_ns <= 0 or valid_for_ns <= 0:
            return f"execution authorization freshness bound 无效: {summary}"
        if local_age_ns < 0 or local_age_ns > min(valid_for_ns, SNAPSHOT_MAX_AGE_NS):
            return f"execution authorization valid_for 已过期: {summary}"
        if now_ros_ns < generated_ns:
            return f"execution authorization source timestamp 超前 ROS time: {summary}"
        if source_age_ns > min(max_age_ns, SNAPSHOT_MAX_AGE_NS):
            return f"execution authorization source timestamp 已过期: {summary}"
        if uuid_from_msg(message.lease.context.run_id) != epoch.run_id:
            return f"execution authorization run_id 不匹配: {summary}"
        if uuid_from_msg(message.lease.context.channel_session_id) != epoch.channel_session_id:
            return f"execution authorization channel_session_id 不匹配: {summary}"
        if uuid_from_msg(message.mission_id) != mission_id:
            return f"execution authorization mission_id 不匹配: {summary}"
        if message.lease.revoked:
            return f"execution authorization 已撤销: {summary}"
        if not freshness_time_quality_valid(freshness):
            return f"execution authorization time quality 无效: {summary}"
        return f"execution authorization 已满足: {summary}"

    def _publish_feedback(self, goal_handle, feedback: NavigationFeedback) -> None:
        message = NavigateToPose.Feedback()
        message.phase = int(feedback.phase)
        message.progress = max(0.0, min(1.0, float(feedback.progress)))
        message.distance_remaining_m = max(0.0, float(feedback.distance_remaining_m))
        message.replan_count = max(0, int(feedback.replan_count))
        message.degraded = bool(feedback.degraded)
        status = ResultStatus()
        set_result(status, success=True, domain="COMMON", code=0, detail=feedback.detail or "导航执行中")
        message.latest_event = status.code
        goal_handle.publish_feedback(message)

    @staticmethod
    def _result(outcome: int, domain: str, code: int, detail: str, *, result=None):
        message = NavigateToPose.Result()
        message.outcome = int(outcome)
        set_result(message.status, success=outcome == NavigationOutcome.COMPLETED and code == 0,
                   domain=domain, code=code, detail=detail)
        if result is not None:
            if result.final_pose is not None:
                message.has_final_pose = True
                message.final_pose.header.frame_id = result.final_pose.frame_id
                message.final_pose.pose.position.x = result.final_pose.x_m
                message.final_pose.pose.position.y = result.final_pose.y_m
                message.final_pose.pose.position.z = result.final_pose.z_m
                message.final_pose.pose.orientation.x = result.final_pose.qx
                message.final_pose.pose.orientation.y = result.final_pose.qy
                message.final_pose.pose.orientation.z = result.final_pose.qz
                message.final_pose.pose.orientation.w = result.final_pose.qw
            if result.position_error_m is not None:
                message.has_error_metrics = True
                message.position_error_m = float(result.position_error_m)
                message.yaw_error_rad = float(result.yaw_error_rad or 0.0)
                message.path_length_m = float(result.path_length_m or 0.0)
            message.replan_count = max(0, int(result.replan_count))
            message.attempt_count = max(1, int(result.attempt_count))
        return message

    @staticmethod
    def _finish(goal_handle, result):
        if result.outcome == NavigateToPose.Result.CANCELED:
            goal_handle.canceled()
        elif result.outcome == NavigateToPose.Result.COMPLETED:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = NavigationExecutorNode()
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
