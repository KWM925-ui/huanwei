"""P1-13 独立阿克曼轨迹控制器 ROS 2 节点。

本节点是 ``navigation_executor`` 与车辆命令链之间的唯一控制适配器：

``FollowTrajectory`` -> 规划器/轨迹安全检查 -> 纯逻辑控制器
-> ``vehicle/command_candidate`` -> command_arbiter -> safety_gate。

节点只把 ROS 消息转换成已有的纯逻辑对象，不在这里重写几何或安全算法。
它订阅定位、障碍、地图、车辆状态、车辆能力和两类运行许可；任何输入缺失、
过期、身份不匹配或安全许可撤销都会停止当前轨迹并停止继续发布候选命令。
"""

from __future__ import annotations

import copy
import math
import threading
import time
import uuid
from dataclasses import dataclass, replace

import rclpy
from dg202604_interfaces.action import FollowTrajectory
from dg202604_interfaces.msg import (
    ExecutionAuthorization,
    CommandMetadata,
    LocalizationState,
    MapState,
    MissionState,
    ObstacleTrackArray,
    ResultStatus,
    SafetyPermit,
    VehicleCapabilities,
    VehicleCommandCandidate,
    VehicleState,
)
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rosgraph_msgs.msg import Clock as ClockMessage

from ..core.ackermann_navigation import (
    AckermannLimits,
    AckermannNavigationProvider,
    AckermannTrajectoryPlanner,
    PlanarPose,
)
from ..core.backend import SessionEpoch, VehicleCommandValues
from ..core.identity_clock import MonotonicMessageGuard
from ..core.mission_plan import ZERO_UUID
from ..core.navigation_adapter import NavigationFeedback, NavigationOutcome, NavigationPose, NavigationStepSpec
from ..core.task_executor import TaskMapIdentity
from ..core.trajectory_controller import AckermannTrajectoryController, VehicleFeedback
from ..core.trajectory_guard import (
    GuardScene,
    ObstacleTrack,
    Polygon2D,
    TrajectorySafetyGuard,
)
from .common import (
    duration_to_ns,
    clock_qos,
    freshness_time_quality_valid,
    lease_qos,
    set_context,
    set_freshness,
    set_result,
    state_snapshot_qos,
    time_from_msg,
    uuid_from_msg,
    uuid_to_msg,
)
from .p1_03_base import P103LifecycleNode
from .safety_ros import (
    LOCALIZATION_STATE_LATEST_QOS,
    OBSTACLE_STATE_LATEST_QOS,
    SAFETY_PERMIT_QOS,
    VEHICLE_STATE_LATEST_QOS,
    VEHICLE_CANDIDATE_QOS,
    healthy_vehicle_state_can_wait_for_clock,
)


SNAPSHOT_MAX_AGE_NS = 400_000_000
STATE_MAX_AGE_NS = 100_000_000
OBSTACLE_MAX_AGE_NS = 200_000_000
COMMAND_VALID_FOR_MS = 50
# 这不是放宽命令租约：每条 candidate 仍只有 50 ms 的原始有效期。
# /clock 到达后先给 20 ms 主控制循环一个很短的 steady 调度机会；若同一
# source timestamp 尚未产生 candidate，fallback 才把已通过当前快照检查的
# 控制输出重新封装为一条新 candidate。时钟不推进时没有新 source timestamp，
# 因而不会在 Gazebo pause 期间续命。
COMMAND_KEEPALIVE_GRACE_NS = 5_000_000
COMMAND_KEEPALIVE_TIMER_PERIOD_S = 0.005
RUNTIME_INPUT_WAIT_TIMEOUT_SEC = 2.0


@dataclass(frozen=True)
class _CandidateKeepalive:
    """动作线程当前可续发的候选命令，不是对旧命令延长 TTL 的缓存。"""

    key: tuple[uuid.UUID, uuid.UUID, uuid.UUID]
    epoch: SessionEpoch
    map_identity: TaskMapIdentity
    guard: TrajectorySafetyGuard
    command: VehicleCommandValues
    # 这是 wire candidate 的真实 generated_stamp，不是收包或墙钟时刻。
    # backend 依此计算 origin age，故续发决策必须与它处于同一时钟域。
    last_candidate_ros_ns: int


def _pose_from_goal(goal) -> NavigationPose:
    """把 Action 中的目标位姿复制成 ROS 无关的值对象。"""

    pose = goal.step.target_pose
    return NavigationPose(
        frame_id=str(pose.header.frame_id),
        x_m=float(pose.pose.position.x),
        y_m=float(pose.pose.position.y),
        z_m=float(pose.pose.position.z),
        qx=float(pose.pose.orientation.x),
        qy=float(pose.pose.orientation.y),
        qz=float(pose.pose.orientation.z),
        qw=float(pose.pose.orientation.w),
    )


def _step_from_goal(goal) -> NavigationStepSpec:
    """复制 typed NavigateStep，避免控制线程持有可变 ROS 消息。"""

    step = goal.step
    return NavigationStepSpec(
        target_pose=_pose_from_goal(goal),
        has_named_location=bool(step.has_named_location),
        named_location=str(step.named_location),
        position_tolerance_m=float(step.position_tolerance_m),
        yaw_tolerance_rad=float(step.yaw_tolerance_rad),
        unreachable_policy=int(step.unreachable_policy),
        strategy_id=str(step.strategy_id),
    )


def _map_identity_from_goal(goal) -> TaskMapIdentity:
    """从 Goal 生成下游定位/地图匹配使用的稳定地图身份。"""

    return TaskMapIdentity(
        uuid_from_msg(goal.map.map_id),
        int(goal.map.revision),
        str(goal.map.frame_id),
        str(goal.map.artifact_hash),
    )


def _time_quality_valid(time_quality, stamp_ns: int) -> bool:
    """验证没有 FreshnessMetadata 包装的定位/障碍时间质量。"""

    return bool(
        stamp_ns > 0
        and time_quality.source_stamp_valid
        and time_quality.sync_state == time_quality.SYNC_SYNCED
    )


def _runtime_message_matches_epoch(message: object, epoch: SessionEpoch) -> bool:
    """判断已接收运行证据是否属于新的权威 session。

    DDS 不保证不同 topic 间的到达顺序；新 epoch 的 transient-local
    capabilities 可能先于 session_state 到达。只保留身份完全匹配的
    样本，其 TTL、时间质量和 backend 身份仍由各自使用点复核。
    """

    context = getattr(message, "context", None)
    if context is None:
        metadata = getattr(message, "metadata", None)
        context = getattr(metadata, "context", None)
    if context is None:
        lease = getattr(message, "lease", None)
        context = getattr(lease, "context", None)
    if context is None:
        return False
    try:
        return (
            uuid_from_msg(context.run_id) == epoch.run_id
            and uuid_from_msg(context.channel_session_id)
            == epoch.channel_session_id
        )
    except (TypeError, ValueError):
        return False


def _defer_future_allow_permit(permit: SafetyPermit, now_ros_ns: int) -> bool:
    """判断一个未来时间戳的 permit 能否在本地时钟追上前暂存。

    仿真 /clock 与 permit 分属不同 DDS 回调，permit 可能比 controller
    本地时钟领先一个物理步长。仅可暂存已明确 ALLOW、未撤销、无锁存故障
    的正常 permit；DENY、撤销或异常消息必须马上进入主缓存，使旧 ALLOW
    立即失效，不能因为因果排序而延迟安全停车。
    """

    generated_ns = time_from_msg(permit.lease.freshness.generated_stamp)
    return bool(
        generated_ns > now_ros_ns
        and permit.decision == SafetyPermit.ALLOW
        and not permit.lease.revoked
        and permit.lease.revoke_status.success
        and not permit.latched_faults
        and freshness_time_quality_valid(permit.lease.freshness)
    )


def _defer_future_healthy_vehicle_state(
    vehicle: VehicleState, now_ros_ns: int
) -> bool:
    """仅暂存因 /clock DDS 乱序而未来的健康车辆反馈。

    Gazebo lockstep 的 ``/clock`` 和 ``vehicle/state`` 分属不同 DDS topic，
    后者可能先到达 controller 一个物理步长。健康状态只能等本地时钟追上；
    状态失败、执行器不可用、故障或时间质量异常必须立刻进入正式缓存，令
    后续反馈检查 fail-closed，不能因缓存延迟安全降级。
    """

    return healthy_vehicle_state_can_wait_for_clock(vehicle, now_ros_ns)


def _quaternion_to_yaw(orientation) -> float:
    """从 ROS 四元数提取平面航向；零四元数直接拒绝。"""

    qx = float(orientation.x)
    qy = float(orientation.y)
    qz = float(orientation.z)
    qw = float(orientation.w)
    values = (qx, qy, qz, qw)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("姿态四元数包含非有限数值")
    norm = math.sqrt(sum(value * value for value in values))
    if norm <= 1e-6:
        raise ValueError("姿态四元数不能为零")
    qx, qy, qz, qw = (value / norm for value in values)
    return math.atan2(
        2.0 * (qw * qz + qx * qy),
        1.0 - 2.0 * (qy * qy + qz * qz),
    )


def _transform_points(points, pose) -> Polygon2D:
    """把障碍局部轮廓按其 pose 转换到数组 header 的平面坐标系。"""

    yaw = _quaternion_to_yaw(pose.orientation)
    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    return tuple(
        (
            float(pose.position.x) + cosine * float(point.x) - sine * float(point.y),
            float(pose.position.y) + sine * float(point.x) + cosine * float(point.y),
        )
        for point in points
    )


class TrajectoryControllerNode(P103LifecycleNode):
    """承载轨迹控制 Action，并唯一发布 trajectory_controller 候选。"""

    def __init__(self) -> None:
        super().__init__("trajectory_controller")
        self._action_server = None
        self._publisher = None
        self._candidate_keepalive_clock_subscription = None
        self._candidate_keepalive_timer = None
        # 领域订阅单独保存，不能覆盖 rclpy.Node 内部的订阅列表。
        self._domain_subscriptions = []
        # Action 执行回调会持续跟踪轨迹；领域快照必须放在独立回调组，
        # 才能在 Action 运行期间继续接收。领域回调本身都要取得同一把
        # ``_lock``，因此组内串行化更合适：可重入组会让多个高频回调占满
        # executor 线程后一起等锁，进而饿死 lifecycle 服务。独立互斥组
        # 仍与 Action/default 组并发，不改变控制循环或消息新鲜度。
        self._domain_callback_group = MutuallyExclusiveCallbackGroup()
        # /clock 只负责唤醒控制线程，必须不被状态快照回调队列阻塞；keepalive
        # timer 也单独成组，避免 guard 评估的短时开销延迟下一帧时钟观察。
        # 两者仍通过下方 RLock 与控制执行线程共享同一份受保护状态。
        self._clock_callback_group = MutuallyExclusiveCallbackGroup()
        self._keepalive_callback_group = MutuallyExclusiveCallbackGroup()
        self._evidence: dict[str, tuple[object, int]] = {}
        # 仅保存一条未来的安全 ALLOW permit。它不是放行缓存：在 source
        # timestamp 到达前，_read("permit") 仍返回现有值或 None；任何
        # DENY/撤销会立刻清空此暂存并覆盖现有 permit。
        self._future_allow_permit: tuple[SafetyPermit, int] | None = None
        # 健康 vehicle/state 可能比本地 /clock 早一个 lockstep 步长；在
        # 时钟追上前保留上一帧有效反馈，任何不健康消息则立即覆盖。
        self._future_healthy_vehicle_state: tuple[VehicleState, int] | None = None
        # 保留的是当前控制器已经产生过的纯逻辑命令。/clock 回调每次仍会重新
        # 验证 mission、permit、反馈和场景后才生成一条新的 candidate；它绝不
        # 发布旧 wire message，也不把上次的 TTL 延长。
        self._candidate_keepalive: _CandidateKeepalive | None = None
        self._reserved: set[tuple[uuid.UUID, uuid.UUID, uuid.UUID]] = set()
        self._active_keys: set[tuple[uuid.UUID, uuid.UUID, uuid.UUID]] = set()
        self._lock = threading.RLock()
        # 轨迹执行线程必须按 /clock 而非墙钟推进。Condition 只传递时钟已推进
        # 的事件，不承载安全许可或车辆状态，避免把多个业务职责揉进调度层。
        self._control_clock_condition = threading.Condition(self._lock)
        self._latest_control_ros_ns = 0
        self._latest_control_clock_received_steady_ns = 0
        self._sequence = 0
        self._last_stop_diagnostic: str | None = None
        self._last_goal_reject_diagnostic: str | None = None
        self._last_feedback_diagnostic: str | None = None
        # safety/permit 是短时控制许可，不是 transient-local 状态；其
        # producer boot 与 sequence 必须单调，旧 writer/乱序包不能覆盖
        # 当前许可。会话轮换时由 _session_changed 原子清空该游标。
        self._permit_message_guard = MonotonicMessageGuard()

        self.declare_parameter("controller_period_s", 0.02)
        self.declare_parameter("final_stop_timeout_s", 2.0)
        self.declare_parameter("stopped_speed_epsilon_mps", 0.05)

    def _configure_component(self) -> None:
        self._publisher = self.create_lifecycle_publisher(
            VehicleCommandCandidate,
            "vehicle/command_candidate",
            VEHICLE_CANDIDATE_QOS,
        )
        self._candidate_keepalive_clock_subscription = self.create_subscription(
            ClockMessage,
            "/clock",
            self._on_keepalive_clock,
            clock_qos(),
            callback_group=self._clock_callback_group,
        )
        self._candidate_keepalive_timer = self.create_timer(
            COMMAND_KEEPALIVE_TIMER_PERIOD_S,
            self._on_candidate_keepalive_timer,
            callback_group=self._keepalive_callback_group,
            clock=self._steady_clock,
        )
        self._action_server = ActionServer(
            self,
            FollowTrajectory,
            "trajectory/follow",
            execute_callback=self._execute_goal,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
        )
        self._domain_subscriptions = [
            self.create_subscription(
                ExecutionAuthorization,
                "mission/execution_authorization",
                lambda message: self._remember("authorization", message),
                lease_qos(deadline_ms=200, lifespan_ms=150),
                callback_group=self._domain_callback_group,
            ),
            self.create_subscription(
                MissionState,
                "mission/state",
                lambda message: self._remember("mission", message),
                state_snapshot_qos(),
                callback_group=self._domain_callback_group,
            ),
            self.create_subscription(
                SafetyPermit,
                "safety/permit",
                lambda message: self._remember("permit", message),
                SAFETY_PERMIT_QOS,
                callback_group=self._domain_callback_group,
            ),
            self.create_subscription(
                VehicleState,
                "vehicle/state",
                lambda message: self._remember("vehicle", message),
                VEHICLE_STATE_LATEST_QOS,
                callback_group=self._domain_callback_group,
            ),
            self.create_subscription(
                VehicleCapabilities,
                "vehicle/capabilities",
                lambda message: self._remember("capabilities", message),
                state_snapshot_qos(),
                callback_group=self._domain_callback_group,
            ),
            self.create_subscription(
                LocalizationState,
                "localization/state",
                lambda message: self._remember("localization", message),
                LOCALIZATION_STATE_LATEST_QOS,
                callback_group=self._domain_callback_group,
            ),
            self.create_subscription(
                ObstacleTrackArray,
                "environment/obstacles",
                lambda message: self._remember("obstacles", message),
                OBSTACLE_STATE_LATEST_QOS,
                callback_group=self._domain_callback_group,
            ),
            self.create_subscription(
                MapState,
                "map/state",
                lambda message: self._remember("map", message),
                state_snapshot_qos(),
                callback_group=self._domain_callback_group,
            ),
        ]

    def _cleanup_component(self) -> None:
        if self._candidate_keepalive_timer is not None:
            self.destroy_timer(self._candidate_keepalive_timer)
            self._candidate_keepalive_timer = None
        if self._candidate_keepalive_clock_subscription is not None:
            self.destroy_subscription(self._candidate_keepalive_clock_subscription)
            self._candidate_keepalive_clock_subscription = None
        if self._action_server is not None:
            self._action_server.destroy()
            self._action_server = None
        for subscription in self._domain_subscriptions:
            self.destroy_subscription(subscription)
        self._domain_subscriptions = []
        if self._publisher is not None:
            self.destroy_publisher(self._publisher)
            self._publisher = None
        with self._lock:
            self._evidence.clear()
            self._future_allow_permit = None
            self._future_healthy_vehicle_state = None
            self._candidate_keepalive = None
            self._reserved.clear()
            self._active_keys.clear()
            self._sequence = 0
            self._permit_message_guard.reset()
            self._control_clock_condition.notify_all()

    def _before_activate(self) -> None:
        with self._lock:
            self._evidence.clear()
            self._future_allow_permit = None
            self._future_healthy_vehicle_state = None
            self._candidate_keepalive = None
            self._reserved.clear()
            self._active_keys.clear()
            self._sequence = 0
            self._last_feedback_diagnostic = None
            self._permit_message_guard.reset()

    def _before_deactivate(self) -> None:
        with self._lock:
            self._evidence.clear()
            self._future_allow_permit = None
            self._future_healthy_vehicle_state = None
            self._candidate_keepalive = None
            self._permit_message_guard.reset()
            self._control_clock_condition.notify_all()

    def _session_changed(self, epoch: SessionEpoch | None) -> None:
        # 旧 session 的证据不能跨 epoch 复用；但新 session 的消息
        # 可能因跨 topic 乱序而先到。保留已经与新 epoch 匹配的样本，
        # 避免把只发布一次的 transient-local capabilities 永久丢失。
        with self._lock:
            if epoch is None:
                self._evidence.clear()
                self._future_allow_permit = None
                self._future_healthy_vehicle_state = None
                self._candidate_keepalive = None
                self._control_clock_condition.notify_all()
                return
            self._evidence = {
                key: item
                for key, item in self._evidence.items()
                if _runtime_message_matches_epoch(item[0], epoch)
            }
            # 不跨 session 保留未来许可；新 epoch 必须从新的 permit 开始。
            self._future_allow_permit = None
            self._permit_message_guard.reset()
            # vehicle/state 也不能跨 session 轮换复用。
            self._future_healthy_vehicle_state = None
            # 新 session 必须显式从新的 Action/控制器输出开始，不能把上一轮
            # 的运动意图借由定时器带入新 epoch。
            self._candidate_keepalive = None
            self._control_clock_condition.notify_all()

    def _remember(self, key: str, message: object) -> None:
        with self._lock:
            copied = copy.deepcopy(message)
            received_steady_ns = self.steady_now_ns
            if key == "permit" and isinstance(copied, SafetyPermit):
                # permit 不允许像 capabilities 那样提前缓存未知会话：它
                # 一旦被误认会直接影响运动授权。当前 epoch 不存在或不匹配
                # 时立即丢弃；session 更新后由安全监视器重新发送新许可。
                context = copied.lease.context
                permit_epoch = (
                    uuid_from_msg(context.run_id),
                    uuid_from_msg(context.channel_session_id),
                )
                epoch = self.epoch
                if (
                    epoch is None
                    or permit_epoch != (epoch.run_id, epoch.channel_session_id)
                ):
                    return
                permit_boot_id = uuid_from_msg(context.producer_boot_id)
                permit_sequence = int(context.sequence)
                if self._permit_message_guard.same_epoch_restart(
                    permit_boot_id, permit_epoch
                ):
                    # producer 在同一 session 重启是边界错误；清掉旧
                    # ALLOW，宁可等待新 session 也不继续沿用旧许可。
                    self._permit_message_guard.retire_current_epoch()
                    self._evidence.pop("permit", None)
                    self._future_allow_permit = None
                    return
                if not self._permit_message_guard.accept(
                    permit_boot_id, permit_sequence, permit_epoch
                ):
                    return
                if _defer_future_allow_permit(copied, self.ros_now_ns):
                    # 保留最早到期的安全 ALLOW，避免连续到达的未来帧持续
                    # 覆盖而让本地时钟永远追不上。后续 DENY/撤销不会走这里。
                    pending = self._future_allow_permit
                    if pending is None or time_from_msg(
                        copied.lease.freshness.generated_stamp
                    ) < time_from_msg(pending[0].lease.freshness.generated_stamp):
                        self._future_allow_permit = (copied, received_steady_ns)
                    return
                # 非可暂存 permit（含 DENY/撤销）必须立刻生效并清除旧的
                # 安全 ALLOW 暂存，保证安全撤销没有一个 /clock 步长的延迟。
                self._future_allow_permit = None
            if key == "vehicle" and isinstance(copied, VehicleState):
                if _defer_future_healthy_vehicle_state(copied, self.ros_now_ns):
                    # 取最早可用帧，避免连续 future frame 无限推迟提升时刻。
                    # 若没有上一帧，读取仍返回 None，控制器自然 fail-closed。
                    pending = self._future_healthy_vehicle_state
                    if pending is None or time_from_msg(
                        copied.freshness.generated_stamp
                    ) < time_from_msg(pending[0].freshness.generated_stamp):
                        self._future_healthy_vehicle_state = (
                            copied,
                            received_steady_ns,
                        )
                    return
                # 不健康的 future state 不能等待时钟，必须立即撤销旧反馈。
                self._future_healthy_vehicle_state = None
            self._evidence[key] = (copied, received_steady_ns)
            # Gazebo 暂停时控制线程正等待 /clock。会改变当前执行授权的
            # 消息必须立刻叫醒它，由纯控制器复用既有 fail-closed STOP
            # 路径收口；普通状态更新不制造新的控制 tick。
            if key in {"authorization", "mission", "permit"}:
                self._control_clock_condition.notify_all()

    def _read(self, key: str):
        with self._lock:
            if key == "permit" and self._future_allow_permit is not None:
                pending, received_steady_ns = self._future_allow_permit
                if (
                    time_from_msg(pending.lease.freshness.generated_stamp)
                    <= self.ros_now_ns
                ):
                    self._evidence[key] = (pending, received_steady_ns)
                    self._future_allow_permit = None
            if key == "vehicle" and self._future_healthy_vehicle_state is not None:
                pending, received_steady_ns = self._future_healthy_vehicle_state
                if time_from_msg(pending.freshness.generated_stamp) <= self.ros_now_ns:
                    self._evidence[key] = (pending, received_steady_ns)
                    self._future_healthy_vehicle_state = None
            item = self._evidence.get(key)
            # _remember() 已在 DDS 回调入口完成一次深拷贝；缓存对象之后只替换、
            # 不原地修改。控制线程只读取这些快照，直接返回同一对象可避免每个
            # 20 ms 周期重复复制地图、障碍和车辆状态，降低 Python 调度延迟。
            return None if item is None else item

    def _goal_callback(self, goal_request: FollowTrajectory.Goal) -> GoalResponse:
        """只做快速身份检查；状态和环境新鲜度在执行线程中再次检查。"""

        if not self._active or self.epoch is None:
            return self._reject_goal("controller_inactive_or_session_missing")
        mission_id = uuid_from_msg(goal_request.mission_id)
        step_id = uuid_from_msg(goal_request.step_id)
        task_id = uuid_from_msg(goal_request.task_id)
        if ZERO_UUID in (mission_id, step_id, task_id):
            return self._reject_goal("mission_step_or_task_id_zero")
        if ZERO_UUID in (
            uuid_from_msg(goal_request.mission_plan.plan_id),
            uuid_from_msg(goal_request.map.map_id),
            uuid_from_msg(goal_request.request.request_id),
        ):
            return self._reject_goal("plan_map_or_request_id_zero")
        if (
            uuid_from_msg(goal_request.request.context.run_id) != self.epoch.run_id
            or uuid_from_msg(goal_request.request.context.channel_session_id)
            != self.epoch.channel_session_id
        ):
            return self._reject_goal("request_session_identity_mismatch")
        key = (mission_id, step_id, task_id)
        with self._lock:
            if key in self._reserved or key in self._active_keys:
                return self._reject_goal("duplicate_goal_key")
            self._reserved.add(key)
        self._last_goal_reject_diagnostic = None
        return GoalResponse.ACCEPT

    def _reject_goal(self, reason: str) -> GoalResponse:
        """记录一次快速 Goal 拒绝原因，保持所有身份门 fail-closed。"""

        diagnostic = (
            f"reason={reason} active={self._active} epoch={self.epoch} "
            f"last_session_sequence={self._session_sequence}"
        )
        if diagnostic != self._last_goal_reject_diagnostic:
            self.get_logger().warning(f"trajectory goal rejected: {diagnostic}")
            self._last_goal_reject_diagnostic = diagnostic
        return GoalResponse.REJECT

    def _cancel_callback(self, _goal_handle) -> CancelResponse:
        # 执行循环会观察取消并先发送 STOP 候选，再收口 Action 结果。
        # /clock 暂停时没有下一帧时钟可唤醒执行线程，因此只通知等待条件；
        # 不在 cancel 回调直接发布命令，仍由唯一的控制循环保持命令顺序。
        with self._control_clock_condition:
            self._control_clock_condition.notify_all()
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
                map_identity = _map_identity_from_goal(goal)
                step = _step_from_goal(goal)
            except (TypeError, ValueError, OverflowError) as exc:
                return self._finish(goal_handle, self._result(
                    NavigationOutcome.FAILED,
                    "COMMON",
                    1,
                    f"轨迹 Goal 转换失败: {exc}",
                ))

            if not self._execution_is_current(key[0], epoch):
                return self._finish(goal_handle, self._result(
                    NavigationOutcome.SAFETY_STOPPED,
                    "MISSION",
                    6,
                    "执行授权或任务状态不可用",
                ))
            runtime = self._wait_for_runtime_inputs(
                map_identity, goal_handle, key[0], epoch
            )
            if runtime is None:
                stop_reason = self._stop_reason(goal_handle, key[0], epoch)
                if stop_reason == 'CANCEL':
                    return self._finish(goal_handle, self._result(
                        NavigationOutcome.CANCELED,
                        'COMMON',
                        9,
                        '轨迹控制请求已取消',
                    ))
                if stop_reason == 'SAFETY':
                    return self._finish(goal_handle, self._result(
                        NavigationOutcome.SAFETY_STOPPED,
                        'SAFETY',
                        6,
                        '执行授权或安全许可在等待快照期间失效',
                    ))
                runtime_detail = self._runtime_input_diagnostic(map_identity)
                self.get_logger().warning(
                    f'runtime input snapshot rejected: {runtime_detail}'
                )
                return self._finish(goal_handle, self._result(
                    NavigationOutcome.FAILED,
                    "NAVIGATION",
                    2,
                    f"定位、地图、障碍或车辆能力尚未形成可用快照: {runtime_detail}",
                ))
            limits, footprint = runtime
            guard = TrajectorySafetyGuard(
                footprint=footprint,
                scene_source=lambda: self._scene_for_map(map_identity),
                clearance_m=0.05,
            )

            def publish_control_candidate(command: VehicleCommandValues) -> None:
                """原子发布本周期命令并替换续发登记，禁止 STOP 后旧速度插队。"""

                self._publish_and_arm_candidate(
                    key=key,
                    epoch=epoch,
                    map_identity=map_identity,
                    guard=guard,
                    command=command,
                )

            controller = AckermannTrajectoryController(
                limits=limits,
                command_sink=publish_control_candidate,
                feedback_source=lambda: self._feedback_source_with_diagnostic(map_identity),
                # 整轨检查只证明规划瞬间安全；执行期间必须用最新场景复核
                # 实际车体位姿，并把允许的横向误差绑定同一 clearance 预算。
                pose_safety_check=guard.evaluate_pose,
                tracking_error_limit_m=guard.clearance_m,
                # 轨迹推进、candidate source timestamp 和 backend origin-age
                # 都属于 Gazebo /clock。仅在 source time 走满控制周期后才
                # 调用纯控制器，暂停仿真时不虚构 tick；其余 executor 工作线程
                # 仍可继续处理安全与状态回调。
                clock=self._control_clock_s,
                interruptible_sleep=self._sleep_for_control_period,
                control_period_s=float(self.get_parameter("controller_period_s").value),
                final_stop_timeout_s=float(self.get_parameter("final_stop_timeout_s").value),
                stopped_speed_epsilon_mps=float(
                    self.get_parameter("stopped_speed_epsilon_mps").value
                ),
            )
            provider = AckermannNavigationProvider(
                planner=AckermannTrajectoryPlanner(limits),
                pose_source=lambda: self._pose_for_map(map_identity),
                trajectory_guard=guard,
                trajectory_executor=controller.execute,
            )
            execution = provider.execute(
                step,
                feedback=lambda item: self._publish_feedback(goal_handle, item),
                stop_requested=lambda: self._stop_reason(goal_handle, key[0], epoch),
            )
            return self._finish(
                goal_handle,
                self._result(
                    execution.outcome,
                    execution.domain,
                    execution.code,
                    execution.detail,
                    final_pose=execution.final_pose,
                    position_error_m=execution.position_error_m,
                    yaw_error_rad=execution.yaw_error_rad,
                    path_length_m=execution.path_length_m,
                    replan_count=execution.replan_count,
                ),
            )
        finally:
            with self._lock:
                self._active_keys.discard(key)
                if (
                    self._candidate_keepalive is not None
                    and self._candidate_keepalive.key == key
                ):
                    self._candidate_keepalive = None

    def _stop_reason(self, goal_handle, mission_id: uuid.UUID, epoch: SessionEpoch) -> str | None:
        if goal_handle.is_cancel_requested:
            return "CANCEL"
        execution_current = self._execution_is_current(mission_id, epoch)
        permit_current = self._permit_is_current(epoch)
        if not execution_current or not permit_current:
            if not execution_current:
                detail = self._execution_diagnostic(mission_id, epoch)
            else:
                detail = self._permit_diagnostic(epoch)
            diagnostic = f"execution={execution_current} permit={permit_current} detail={detail}"
            if diagnostic != self._last_stop_diagnostic:
                self.get_logger().warning(f"lease check failed: {diagnostic}")
                self._last_stop_diagnostic = diagnostic
            return "SAFETY"
        self._last_stop_diagnostic = None
        return None

    def _execution_is_current(self, mission_id: uuid.UUID, epoch: SessionEpoch) -> bool:
        """检查当前任务仍处于 RUNNING 且授权租约没有过期。"""

        if not self._active or self.epoch != epoch:
            return False
        mission_item = self._read("mission")
        auth_item = self._read("authorization")
        if mission_item is None or auth_item is None:
            return False
        mission, mission_received = mission_item
        authorization, authorization_received = auth_item
        now_steady = self.steady_now_ns
        if (
            now_steady < mission_received
            or now_steady - mission_received > SNAPSHOT_MAX_AGE_NS
            or now_steady < authorization_received
            or now_steady - authorization_received > SNAPSHOT_MAX_AGE_NS
        ):
            return False
        if (
            uuid_from_msg(mission.context.run_id) != epoch.run_id
            or uuid_from_msg(mission.context.channel_session_id) != epoch.channel_session_id
            or not mission.has_mission_id
            or uuid_from_msg(mission.mission_id) != mission_id
            or mission.state != MissionState.RUNNING
        ):
            return False
        freshness = authorization.lease.freshness
        generated_ns = time_from_msg(freshness.generated_stamp)
        max_age_ns = duration_to_ns(freshness.max_transport_age)
        valid_for_ns = duration_to_ns(freshness.valid_for)
        now_ros = self.ros_now_ns
        if (
            generated_ns <= 0
            or max_age_ns <= 0
            or valid_for_ns <= 0
            or now_ros < generated_ns
            or now_ros - generated_ns > min(max_age_ns, SNAPSHOT_MAX_AGE_NS)
            or now_steady - authorization_received > min(valid_for_ns, SNAPSHOT_MAX_AGE_NS)
        ):
            return False
        return bool(
            uuid_from_msg(authorization.lease.context.run_id) == epoch.run_id
            and uuid_from_msg(authorization.lease.context.channel_session_id)
            == epoch.channel_session_id
            and uuid_from_msg(authorization.mission_id) == mission_id
            and not authorization.lease.revoked
            and "trajectory_controller" in authorization.allowed_sources
            and freshness_time_quality_valid(freshness)
        )

    def _permit_is_current(self, epoch: SessionEpoch) -> bool:
        item = self._read("permit")
        if item is None:
            return False
        permit, received = item
        now_steady = self.steady_now_ns
        if now_steady < received or now_steady - received > SNAPSHOT_MAX_AGE_NS:
            return False
        freshness = permit.lease.freshness
        generated_ns = time_from_msg(freshness.generated_stamp)
        max_age_ns = duration_to_ns(freshness.max_transport_age)
        valid_for_ns = duration_to_ns(freshness.valid_for)
        now_ros = self.ros_now_ns
        return bool(
            permit.decision != SafetyPermit.DENY
            and not permit.lease.revoked
            and uuid_from_msg(permit.lease.context.run_id) == epoch.run_id
            and uuid_from_msg(permit.lease.context.channel_session_id)
            == epoch.channel_session_id
            and generated_ns > 0
            and max_age_ns > 0
            and valid_for_ns > 0
            and now_ros >= generated_ns
            and now_ros - generated_ns <= min(max_age_ns, SNAPSHOT_MAX_AGE_NS)
            and now_steady - received <= min(valid_for_ns, SNAPSHOT_MAX_AGE_NS)
            and freshness_time_quality_valid(freshness)
        )

    def _execution_diagnostic(self, mission_id: uuid.UUID, epoch: SessionEpoch) -> str:
        """返回 execution lease 的首个拒绝原因，不改变实际判定。"""

        if not self._active or self.epoch != epoch:
            return "控制器未激活或 session epoch 不一致"
        mission_item = self._read("mission")
        auth_item = self._read("authorization")
        if mission_item is None:
            return "mission/state 未收到"
        if auth_item is None:
            return "mission/execution_authorization 未收到"
        mission, mission_received = mission_item
        authorization, authorization_received = auth_item
        now_steady = self.steady_now_ns
        if now_steady < mission_received or now_steady - mission_received > SNAPSHOT_MAX_AGE_NS:
            return "mission/state 本地接收已过期"
        if now_steady < authorization_received or now_steady - authorization_received > SNAPSHOT_MAX_AGE_NS:
            return "mission/execution_authorization 本地接收已过期"
        if uuid_from_msg(mission.context.run_id) != epoch.run_id:
            return "mission/state run_id 与当前 session 不匹配"
        if uuid_from_msg(mission.context.channel_session_id) != epoch.channel_session_id:
            return "mission/state channel_session_id 与当前 session 不匹配"
        if not mission.has_mission_id or uuid_from_msg(mission.mission_id) != mission_id:
            return "mission/state mission_id 不匹配"
        if mission.state != MissionState.RUNNING:
            return f"mission/state 不是 RUNNING: state={mission.state}"
        freshness = authorization.lease.freshness
        generated_ns = time_from_msg(freshness.generated_stamp)
        max_age_ns = duration_to_ns(freshness.max_transport_age)
        valid_for_ns = duration_to_ns(freshness.valid_for)
        now_ros = self.ros_now_ns
        if generated_ns <= 0:
            return "execution authorization generated_stamp 无效"
        if max_age_ns <= 0 or valid_for_ns <= 0:
            return "execution authorization freshness bound 无效"
        if now_ros < generated_ns:
            return "execution authorization source timestamp 超前当前 ROS time"
        if now_ros - generated_ns > min(max_age_ns, SNAPSHOT_MAX_AGE_NS):
            return "execution authorization source timestamp 已过期"
        if now_steady - authorization_received > min(valid_for_ns, SNAPSHOT_MAX_AGE_NS):
            return "execution authorization valid_for 已过期"
        if uuid_from_msg(authorization.lease.context.run_id) != epoch.run_id:
            return "execution authorization run_id 与当前 session 不匹配"
        if uuid_from_msg(authorization.lease.context.channel_session_id) != epoch.channel_session_id:
            return "execution authorization channel_session_id 与当前 session 不匹配"
        if uuid_from_msg(authorization.mission_id) != mission_id:
            return "execution authorization mission_id 不匹配"
        if authorization.lease.revoked:
            return "execution authorization 已撤销"
        if "trajectory_controller" not in authorization.allowed_sources:
            return "execution authorization 未允许 trajectory_controller"
        if not freshness_time_quality_valid(freshness):
            return "execution authorization time quality 无效"
        return "execution lease 已满足"

    def _permit_diagnostic(self, epoch: SessionEpoch) -> str:
        """返回 safety permit 的首个拒绝原因，不改变实际判定。"""

        item = self._read("permit")
        if item is None:
            return "safety/permit 未收到"
        permit, received = item
        # 许可拒绝必须能回溯到具体的安全证据。这里仅格式化已经收到的
        # 消息，不参与放行判定；因此诊断失败也不能改变 fail-closed 行为。
        now_steady = self.steady_now_ns
        now_ros = self.ros_now_ns
        freshness = permit.lease.freshness
        generated_ns = time_from_msg(freshness.generated_stamp)
        max_age_ns = duration_to_ns(freshness.max_transport_age)
        valid_for_ns = duration_to_ns(freshness.valid_for)

        def _uuid_text(value) -> str:
            try:
                return str(uuid_from_msg(value))
            except (TypeError, ValueError):
                return "<invalid>"

        faults = ",".join(
            f"{fault.fault_id}:{fault.code.domain}/{fault.code.code}"
            f":active={bool(fault.active)}:latched={bool(fault.latched)}"
            for fault in permit.latched_faults
        ) or "none"
        wire_summary = (
            f"decision={int(permit.decision)},revoked={bool(permit.lease.revoked)},"
            f"revoke_status={bool(permit.lease.revoke_status.success)}/"
            f"{permit.lease.revoke_status.code.domain}/"
            f"{permit.lease.revoke_status.code.code}/"
            f"{permit.lease.revoke_status.detail!r},"
            f"local_age_ns={now_steady - received},"
            f"source_age_ns={now_ros - generated_ns if generated_ns > 0 else 'invalid'},"
            f"max_transport_age_ns={max_age_ns},valid_for_ns={valid_for_ns},"
            f"time_quality={bool(freshness.time_quality.source_stamp_valid)}/"
            f"{int(freshness.time_quality.sync_state)},"
            f"run_id={_uuid_text(permit.lease.context.run_id)},"
            f"channel_session_id={_uuid_text(permit.lease.context.channel_session_id)},"
            f"producer_boot_id={_uuid_text(permit.lease.context.producer_boot_id)},"
            f"expected_run_id={epoch.run_id},expected_channel_session_id={epoch.channel_session_id},"
            f"latched_faults=[{faults}]"
        )
        if now_steady < received or now_steady - received > SNAPSHOT_MAX_AGE_NS:
            return f"safety/permit 本地接收已过期 ({wire_summary})"
        if permit.decision == SafetyPermit.DENY:
            return f"safety/permit decision=DENY ({wire_summary})"
        if permit.lease.revoked:
            return f"safety/permit lease 已撤销 ({wire_summary})"
        if uuid_from_msg(permit.lease.context.run_id) != epoch.run_id:
            return f"safety/permit run_id 与当前 session 不匹配 ({wire_summary})"
        if uuid_from_msg(permit.lease.context.channel_session_id) != epoch.channel_session_id:
            return f"safety/permit channel_session_id 与当前 session 不匹配 ({wire_summary})"
        if generated_ns <= 0:
            return f"safety/permit generated_stamp 无效 ({wire_summary})"
        if max_age_ns <= 0 or valid_for_ns <= 0:
            return f"safety/permit freshness bound 无效 ({wire_summary})"
        if now_ros < generated_ns:
            return f"safety/permit source timestamp 超前当前 ROS time ({wire_summary})"
        if now_ros - generated_ns > min(max_age_ns, SNAPSHOT_MAX_AGE_NS):
            return (
                "safety/permit source timestamp 已过期 "
                f"(now_ros_ns={now_ros}, generated_ns={generated_ns}, "
                f"age_ns={now_ros - generated_ns}, "
                f"max_age_ns={min(max_age_ns, SNAPSHOT_MAX_AGE_NS)}; {wire_summary})"
            )
        if now_steady - received > min(valid_for_ns, SNAPSHOT_MAX_AGE_NS):
            return (
                "safety/permit valid_for 已过期 "
                f"(now_steady_ns={now_steady}, received_steady_ns={received}, "
                f"age_ns={now_steady - received}, "
                f"valid_for_ns={min(valid_for_ns, SNAPSHOT_MAX_AGE_NS)}; {wire_summary})"
            )
        if not freshness_time_quality_valid(freshness):
            return f"safety/permit time quality 无效 ({wire_summary})"
        return f"safety permit 已满足 ({wire_summary})"

    def _wait_for_runtime_inputs(
        self, map_identity: TaskMapIdentity, goal_handle, mission_id: uuid.UUID,
        epoch: SessionEpoch,
    ) -> tuple[AckermannLimits, Polygon2D] | None:
        # Goal 可能先于控制器本地订阅缓存到达；只等待固定窗口，且每轮
        # 重新检查任务授权、短租约和取消请求，不能用等待掩盖安全失效。
        deadline = time.monotonic() + RUNTIME_INPUT_WAIT_TIMEOUT_SEC
        while time.monotonic() < deadline:
            if goal_handle.is_cancel_requested:
                return None
            runtime = self._runtime_inputs(map_identity)
            if runtime is not None:
                # 只有当本地已收到任务、授权和安全许可，并且三者仍有效时，
                # 才把快照等待视为成功；消息尚未传播到本节点时继续等待。
                mission_item = self._read('mission')
                authorization_item = self._read('authorization')
                permit_item = self._read('permit')
                if (
                    mission_item is None
                    or authorization_item is None
                    or permit_item is None
                ):
                    time.sleep(0.02)
                    continue
                if not self._execution_is_current(mission_id, epoch):
                    return None
                if not self._permit_is_current(epoch):
                    return None
                return runtime
            time.sleep(0.02)
        return None

    def _runtime_inputs(
        self, map_identity: TaskMapIdentity
    ) -> tuple[AckermannLimits, Polygon2D] | None:
        item = self._read("capabilities")
        if item is None:
            return None
        capabilities, _received = item
        # 能力消息是 transient-local 状态快照，而不是短周期心跳；不能按
        # 车辆实际状态的 100 ms 新鲜度淘汰。下面仍会校验当前 session、
        # backend 会话、状态成功和全部运动学参数。
        if not capabilities.status.success or self.epoch is None:
            return None
        context = capabilities.metadata.context
        if (
            uuid_from_msg(context.run_id) != self.epoch.run_id
            or uuid_from_msg(context.channel_session_id) != self.epoch.channel_session_id
            or uuid_from_msg(capabilities.metadata.backend_session_id) == ZERO_UUID
        ):
            return None
        try:
            footprint = tuple((float(point.x), float(point.y)) for point in capabilities.footprint_points)
            limits = AckermannLimits(
                wheelbase_m=float(capabilities.wheelbase_m),
                max_front_wheel_angle_rad=float(capabilities.max_front_wheel_angle_rad),
                max_front_wheel_angle_rate_radps=float(
                    capabilities.max_front_wheel_angle_rate_radps
                ),
                max_forward_speed_mps=float(capabilities.max_forward_speed_mps),
                max_reverse_speed_mps=abs(float(capabilities.min_reverse_speed_mps)),
                max_acceleration_mps2=float(capabilities.max_acceleration_mps2),
                max_deceleration_mps2=float(capabilities.max_deceleration_mps2),
            )
        except (TypeError, ValueError, OverflowError):
            return None
        if len(footprint) < 3:
            return None
        map_item = self._read("map")
        if map_item is None:
            return None
        map_state, map_received = map_item
        epoch = self.epoch
        if epoch is None or not _runtime_message_matches_epoch(map_state, epoch):
            return None
        if not self._received_recently(map_received, SNAPSHOT_MAX_AGE_NS):
            return None
        if not map_state.active or not map_state.usable_for_navigation:
            return None
        if not self._map_matches(map_state.map, map_identity):
            return None
        return limits, footprint

    def _runtime_input_diagnostic(self, map_identity: TaskMapIdentity) -> str:
        """说明运行输入快照拒绝原因；只读诊断，不放宽任何安全门。"""

        item = self._read("capabilities")
        if item is None:
            return "vehicle/capabilities 未收到"
        capabilities, _received = item
        if not capabilities.status.success:
            return "vehicle/capabilities status.success=false"
        if self.epoch is None:
            return "当前没有有效 session"
        context = capabilities.metadata.context
        if uuid_from_msg(context.run_id) != self.epoch.run_id:
            return "vehicle/capabilities run_id 与当前 session 不匹配"
        if uuid_from_msg(context.channel_session_id) != self.epoch.channel_session_id:
            return "vehicle/capabilities channel_session_id 与当前 session 不匹配"
        backend_session_id = uuid_from_msg(capabilities.metadata.backend_session_id)
        if backend_session_id == ZERO_UUID:
            return "vehicle/capabilities backend_session_id 为零 UUID"
        try:
            footprint = tuple(
                (float(point.x), float(point.y))
                for point in capabilities.footprint_points
            )
            AckermannLimits(
                wheelbase_m=float(capabilities.wheelbase_m),
                max_front_wheel_angle_rad=float(
                    capabilities.max_front_wheel_angle_rad
                ),
                max_front_wheel_angle_rate_radps=float(
                    capabilities.max_front_wheel_angle_rate_radps
                ),
                max_forward_speed_mps=float(capabilities.max_forward_speed_mps),
                max_reverse_speed_mps=abs(float(capabilities.min_reverse_speed_mps)),
                max_acceleration_mps2=float(capabilities.max_acceleration_mps2),
                max_deceleration_mps2=float(capabilities.max_deceleration_mps2),
            )
        except (TypeError, ValueError, OverflowError) as exc:
            return f"vehicle/capabilities 运动学参数无效: {exc}"
        if len(footprint) < 3:
            return "vehicle/capabilities footprint_points 少于 3 个"
        map_item = self._read("map")
        if map_item is None:
            return "map/state 未收到"
        map_state, map_received = map_item
        if not self._received_recently(map_received, SNAPSHOT_MAX_AGE_NS):
            return "map/state 本地接收已过期"
        if not map_state.active:
            return "map/state active=false"
        if not map_state.usable_for_navigation:
            return "map/state usable_for_navigation=false"
        if not self._map_matches(map_state.map, map_identity):
            return (
                "map/state map identity 不匹配 "
                f"expected={map_identity.map_id}/{map_identity.revision}/"
                f"{map_identity.frame_id}/{map_identity.artifact_hash}"
            )
        return "能力与地图快照已满足运行输入门"

    def _pose_for_map(self, map_identity: TaskMapIdentity) -> PlanarPose | None:
        item = self._read("localization")
        if item is None:
            return None
        localization, received = item
        # 定位消息即使地图字段匹配，也必须属于当前 transport session。
        # DDS 跨 topic 乱序或旧 writer 延迟到达时，不能让旧 session 的位姿
        # 继续驱动车辆；缺少当前 epoch 身份时按 fail-closed 处理。
        epoch = self.epoch
        if epoch is None or not _runtime_message_matches_epoch(localization, epoch):
            return None
        if not self._received_recently(received, STATE_MAX_AGE_NS):
            return None
        stamp_ns = time_from_msg(localization.header.stamp)
        if (
            not localization.pose_valid
            or localization.state != LocalizationState.STATE_TRACKING
            or localization.quality == LocalizationState.QUALITY_LOST
            or localization.header.frame_id != map_identity.frame_id
            or not self._map_matches(localization.map, map_identity)
            or not _time_quality_valid(localization.time_quality, stamp_ns)
        ):
            return None
        try:
            pose = localization.pose.pose
            return PlanarPose(
                float(pose.position.x),
                float(pose.position.y),
                _quaternion_to_yaw(pose.orientation),
            )
        except (TypeError, ValueError, OverflowError):
            return None

    def _feedback_for_map(self, map_identity: TaskMapIdentity) -> VehicleFeedback | None:
        pose = self._pose_for_map(map_identity)
        item = self._read("vehicle")
        capabilities_item = self._read("capabilities")
        if pose is None or item is None or capabilities_item is None:
            return None
        vehicle, received = item
        capabilities, _capabilities_received = capabilities_item
        # vehicle/state 与 capabilities 必须同时绑定当前 session；只比较
        # backend_session_id 不足以阻断旧 run/channel 的延迟反馈。
        epoch = self.epoch
        if (
            epoch is None
            or not _runtime_message_matches_epoch(vehicle, epoch)
            or not _runtime_message_matches_epoch(capabilities, epoch)
        ):
            return None
        if (
            not self._received_recently(received, STATE_MAX_AGE_NS)
            or not self._vehicle_fresh(vehicle)
            or not vehicle.status.success
            or uuid_from_msg(vehicle.backend_session_id)
            != uuid_from_msg(capabilities.metadata.backend_session_id)
        ):
            return None
        try:
            speed = float(vehicle.speed_mps)
        except (TypeError, ValueError, OverflowError):
            return None
        return VehicleFeedback(pose, speed)

    def _feedback_source_with_diagnostic(
        self, map_identity: TaskMapIdentity
    ) -> VehicleFeedback | None:
        """在反馈快照被拒绝时只记录一次字段级原因，不改变 fail-closed 判定。"""

        feedback = self._feedback_for_map(map_identity)
        if feedback is None:
            detail = self._feedback_diagnostic(map_identity)
            if detail != self._last_feedback_diagnostic:
                self.get_logger().warning(
                    f"trajectory feedback snapshot rejected: {detail}"
                )
                self._last_feedback_diagnostic = detail
        return feedback

    def _feedback_diagnostic(self, map_identity: TaskMapIdentity) -> str:
        """汇总定位、车辆和能力快照的实际拒绝字段，供一次性日志使用。"""

        parts: list[str] = []
        localization_item = self._read("localization")
        if localization_item is None:
            parts.append("localization=missing")
        else:
            localization, received = localization_item
            age = self.steady_now_ns - received
            stamp_ns = time_from_msg(localization.header.stamp)
            parts.append(
                "localization="
                f"age_ns={age},frame={localization.header.frame_id!r},"
                f"pose_valid={bool(localization.pose_valid)},state={int(localization.state)},"
                f"map_match={self._map_matches(localization.map, map_identity)},"
                f"stamp_ns={stamp_ns},time_quality="
                f"{bool(localization.time_quality.source_stamp_valid)}/"
                f"{int(localization.time_quality.sync_state)}"
            )
        vehicle_item = self._read("vehicle")
        if vehicle_item is None:
            parts.append("vehicle=missing")
        else:
            vehicle, received = vehicle_item
            generated_ns = time_from_msg(vehicle.freshness.generated_stamp)
            parts.append(
                "vehicle="
                f"age_ns={self.steady_now_ns - received},status={bool(vehicle.status.success)},"
                f"source_age_ns={self.ros_now_ns - generated_ns},"
                f"max_age_ns={duration_to_ns(vehicle.freshness.max_transport_age)},"
                f"backend={uuid_from_msg(vehicle.backend_session_id)}"
            )
        capabilities_item = self._read("capabilities")
        if capabilities_item is None:
            parts.append("capabilities=missing")
        else:
            capabilities, _received = capabilities_item
            parts.append(
                "capabilities="
                f"status={bool(capabilities.status.success)},"
                f"backend={uuid_from_msg(capabilities.metadata.backend_session_id)}"
            )
        return "; ".join(parts)

    def _scene_for_map(self, map_identity: TaskMapIdentity) -> GuardScene | None:
        map_item = self._read("map")
        obstacle_item = self._read("obstacles")
        if map_item is None or obstacle_item is None:
            return None
        map_state, map_received = map_item
        obstacles, obstacle_received = obstacle_item
        # 地图和障碍是同一份运行场景快照的两个来源。两者任何一个来自
        # 旧 session 都必须拒绝，不能仅凭 map_id/frame_id 继续运动。
        epoch = self.epoch
        if (
            epoch is None
            or not _runtime_message_matches_epoch(map_state, epoch)
            or not _runtime_message_matches_epoch(obstacles, epoch)
        ):
            return None
        if (
            not self._received_recently(map_received, SNAPSHOT_MAX_AGE_NS)
            or not self._received_recently(obstacle_received, OBSTACLE_MAX_AGE_NS)
            or not map_state.active
            or not map_state.usable_for_navigation
            or not self._map_matches(map_state.map, map_identity)
        ):
            return None
        allowed_area = tuple((float(point.x), float(point.y)) for point in map_state.bounds_points)
        obstacle_age_s = duration_to_ns(obstacles.data_age) / 1_000_000_000.0
        array_stamp_ns = time_from_msg(obstacles.header.stamp)
        stream_valid = bool(
            obstacles.validity == ObstacleTrackArray.VALID
            and obstacles.status.success
            and obstacles.header.frame_id == map_identity.frame_id
            and _time_quality_valid(obstacles.time_quality, array_stamp_ns)
            and math.isfinite(obstacle_age_s)
            and obstacle_age_s >= 0.0
            and obstacle_age_s <= OBSTACLE_MAX_AGE_NS / 1_000_000_000.0
        )
        converted: list[ObstacleTrack] = []
        for track in obstacles.tracks:
            try:
                polygon = _transform_points(track.footprint_points, track.pose.pose)
                velocity = (
                    float(track.twist.twist.linear.x),
                    float(track.twist.twist.linear.y),
                )
                prediction_valid_for_s = duration_to_ns(track.prediction_valid_for) / 1_000_000_000.0
                if track.motion_class == ObstacleTrack.MOTION_DYNAMIC and not track.twist_valid:
                    velocity = (float("nan"), float("nan"))
                converted.append(
                    ObstacleTrack(
                        obstacle_id=str(uuid_from_msg(track.track_id)),
                        polygon=polygon,
                        motion_class=int(track.motion_class),
                        velocity_mps=velocity,
                        prediction_valid_for_s=prediction_valid_for_s,
                        validity=int(track.validity),
                    )
                )
            except (TypeError, ValueError, OverflowError):
                # 保留一个无效条目，让纯逻辑 guard 按 fail-closed 规则给出原因。
                converted.append(
                    ObstacleTrack(
                        obstacle_id="invalid-track",
                        polygon=(),
                        validity=0,
                    )
                )
        return GuardScene(
            allowed_area=allowed_area,
            obstacles=tuple(converted),
            obstacle_stream_valid=stream_valid,
            obstacle_data_age_s=obstacle_age_s,
            obstacle_max_age_s=OBSTACLE_MAX_AGE_NS / 1_000_000_000.0,
        )

    def _arm_candidate_keepalive(
        self,
        *,
        key: tuple[uuid.UUID, uuid.UUID, uuid.UUID],
        epoch: SessionEpoch,
        map_identity: TaskMapIdentity,
        guard: TrajectorySafetyGuard,
        command: VehicleCommandValues,
        last_candidate_ros_ns: int,
    ) -> None:
        """登记当前动作的候选续发条件，不持有任何已授权 wire 命令。"""

        with self._lock:
            # Action 已退出、session 轮换或并发 Goal 结束后均不能重新建立
            # 运动输出；调用方会由当前执行循环在下一次 tick 重新决定。
            if (
                not self._active
                or self.epoch != epoch
                or key not in self._active_keys
            ):
                return
            self._candidate_keepalive = _CandidateKeepalive(
                key=key,
                epoch=epoch,
                map_identity=map_identity,
                guard=guard,
                command=command,
                last_candidate_ros_ns=last_candidate_ros_ns,
            )

    def _publish_and_arm_candidate(
        self,
        *,
        key: tuple[uuid.UUID, uuid.UUID, uuid.UUID],
        epoch: SessionEpoch,
        map_identity: TaskMapIdentity,
        guard: TrajectorySafetyGuard,
        command: VehicleCommandValues,
    ) -> None:
        """把 wire candidate 发布和续发登记作为一个不可分割的控制状态转换。

        失败 STOP 也是普通的控制输出。若先发布 STOP、再更新 keepalive，旧 timer
        /clock 回调可能恰在两者之间重发前一条速度命令；因此必须用同一把重入锁覆盖
        两步。锁内不等待 DDS 回执，只有本地对象构造和 publisher enqueue。
        """

        with self._lock:
            candidate_ros_ns = self._publish_candidate(key, command)
            self._arm_candidate_keepalive(
                key=key,
                epoch=epoch,
                map_identity=map_identity,
                guard=guard,
                command=command,
                last_candidate_ros_ns=candidate_ros_ns,
            )

    def _on_keepalive_clock(self, message: ClockMessage) -> None:
        """记录 Gazebo source time，并唤醒等待同一时钟域的控制线程。

        keepalive 不在这个回调里直接发布。主控制线程先获得一个很短的 steady
        调度窗口；只有它没有为该 source timestamp 产生 candidate，独立定时器
        才执行一次 fallback。该订阅不拥有时钟权威，也不改变 ClockMonitor。
        """

        now_ros_ns = int(message.clock.sec) * 1_000_000_000 + int(
            message.clock.nanosec
        )
        if now_ros_ns > 0:
            with self._control_clock_condition:
                self._latest_control_ros_ns = now_ros_ns
                self._latest_control_clock_received_steady_ns = self.steady_now_ns
                self._control_clock_condition.notify_all()

    def _on_candidate_keepalive_timer(self) -> None:
        """主控制循环错过当前 /clock 时，补发一条重新校验的新 candidate。

        steady time 只用于给主线程调度宽限；是否允许补发仍由 source time 是否
        真正推进决定。这样既不会在暂停仿真时续命，也不会在主线程正常发布后
        再形成第二条周期控制流。
        """

        with self._lock:
            keepalive = self._candidate_keepalive
            latest_ros_ns = self._latest_control_ros_ns
            clock_received_steady_ns = self._latest_control_clock_received_steady_ns
        if (
            keepalive is None
            or latest_ros_ns <= keepalive.last_candidate_ros_ns
            or clock_received_steady_ns <= 0
        ):
            return
        now_steady_ns = self.steady_now_ns
        if (
            now_steady_ns < clock_received_steady_ns
            or now_steady_ns - clock_received_steady_ns
            < COMMAND_KEEPALIVE_GRACE_NS
        ):
            return
        self._refresh_candidate_keepalive(now_ros_ns=latest_ros_ns)

    def _control_clock_s(self) -> float:
        """返回轨迹执行使用的最新 /clock 时间，杜绝以墙钟推进运动学。"""

        with self._lock:
            source_ns = self._latest_control_ros_ns
        if source_ns <= 0:
            source_ns = self.ros_now_ns
        return source_ns / 1_000_000_000.0

    def _sleep_for_control_period(
        self,
        duration_s: float,
        interrupt_requested=None,
    ) -> None:
        """等待 /clock 或停止事件，暂停仿真时绝不虚构新的控制 tick。

        ``interrupt_requested`` 只检查取消、执行授权和 safety permit；命中
        后由纯控制器在同一控制循环发布 STOP，避免回调线程越过命令链。
        """

        wait_ns = max(1, int(round(float(duration_s) * 1_000_000_000)))
        with self._control_clock_condition:
            start_ns = self._latest_control_ros_ns
            if start_ns <= 0:
                start_ns = self.ros_now_ns
            target_ns = start_ns + wait_ns
            while self._active and rclpy.ok():
                if interrupt_requested is not None and interrupt_requested():
                    return
                current_ns = self._latest_control_ros_ns
                # 显式 /clock 订阅与 Node 的 use_sim_time 时钟可能在启动时
                # 相差一个 DDS 回调。起点已经回退到 ros_now_ns 时，比较侧也
                # 必须使用同一 source-time；否则零值会被误判成时钟倒退，控制
                # 线程会立刻产生下一条 candidate，违反 20 ms 控制周期。
                if current_ns <= 0:
                    current_ns = self.ros_now_ns
                # 时钟倒退必须让纯控制器看到；它会按既有 fail-closed 规则
                # 输出 STOP，而不是等到旧 target 再次出现。
                if current_ns < start_ns or current_ns >= target_ns:
                    return
                # 设定有限等待以便 ROS context 关闭后最迟 50 ms 返回。
                self._control_clock_condition.wait(timeout=0.05)

    def _refresh_candidate_keepalive(self, *, now_ros_ns: int | None = None) -> None:
        """按 ROS source time 续发当前控制输出，动作线程卡顿时仍守住租约。

        续发前重新读取每一类安全输入；任何失败直接清空登记，令已有命令按
        原 TTL 到期并由 backend 进入安全停止。这里绝不复制旧 candidate 或
        authorized command，因此每个发送周期都必须重新通过完整命令链。
        """

        with self._lock:
            keepalive = self._candidate_keepalive
        if keepalive is None:
            return
        if now_ros_ns is None:
            now_ros_ns = self.ros_now_ns
        if now_ros_ns <= keepalive.last_candidate_ros_ns:
            return
        if (
            not self._active
            or self.epoch != keepalive.epoch
            or keepalive.key not in self._active_keys
            or not self._execution_is_current(keepalive.key[0], keepalive.epoch)
            or not self._permit_is_current(keepalive.epoch)
        ):
            self._clear_candidate_keepalive(keepalive)
            return

        feedback = self._feedback_for_map(keepalive.map_identity)
        if feedback is None or feedback.pose is None:
            self._clear_candidate_keepalive(keepalive)
            return
        try:
            scene_result = keepalive.guard.evaluate_pose(feedback.pose)
        except Exception:  # noqa: BLE001 - /clock 续发异常一律停止续发
            self._clear_candidate_keepalive(keepalive)
            return
        if not scene_result.allowed:
            self._clear_candidate_keepalive(keepalive)
            return
        try:
            # 发布前再确认登记没有被动作线程替换。持锁跨过这一条短消息
            # 发送，防止旧 /clock 回调在新的转向/速度候选之后倒序覆盖它。
            with self._lock:
                if self._candidate_keepalive is not keepalive:
                    return
                candidate_ros_ns = self._publish_candidate(
                    keepalive.key,
                    keepalive.command,
                    source_stamp_ns=now_ros_ns,
                )
                # 这是新的 candidate（新的 command_id 和 source timestamp），
                # 不是延长旧消息；记录其发出时刻，等待下一次真正需要的补发。
                self._candidate_keepalive = replace(
                    keepalive,
                    last_candidate_ros_ns=candidate_ros_ns,
                )
        except (RuntimeError, TypeError, ValueError, OverflowError):
            # 当前 lease 或消息身份可能恰在检查后变化；保持 fail-closed，
            # 不让 /clock 回调异常逃出 executor，也不尝试使用旧命令重试。
            self._clear_candidate_keepalive(keepalive)

    def _clear_candidate_keepalive(self, expected: _CandidateKeepalive) -> None:
        """仅清除同一登记，避免旧 /clock 回调抹掉动作线程的新命令。"""

        with self._lock:
            if self._candidate_keepalive is expected:
                self._candidate_keepalive = None

    def _publish_candidate(
        self,
        key: tuple[uuid.UUID, uuid.UUID, uuid.UUID],
        command,
        *,
        source_stamp_ns: int | None = None,
    ) -> int:
        """把纯逻辑命令包装成带身份/租约的 candidate，并返回其 source stamp。"""

        if self._publisher is None or not self._publisher.is_activated:
            raise RuntimeError("trajectory_controller 候选发布器未激活")
        epoch = self.epoch
        authorization_item = self._read("authorization")
        capabilities_item = self._read("capabilities")
        if epoch is None or authorization_item is None or capabilities_item is None:
            raise RuntimeError("候选命令缺少 session、授权或车辆能力")
        authorization, _ = authorization_item
        capabilities, _ = capabilities_item
        if not self._execution_is_current(key[0], epoch) or not self._permit_is_current(epoch):
            raise RuntimeError("候选命令发布前授权或安全许可已失效")
        backend_session_id = uuid_from_msg(capabilities.metadata.backend_session_id)
        execution_authorization_id = uuid_from_msg(authorization.lease.lease_id)
        if backend_session_id == ZERO_UUID or execution_authorization_id == ZERO_UUID:
            raise RuntimeError("候选命令身份不能为零 UUID")
        with self._lock:
            self._sequence += 1
            sequence = self._sequence
        message = VehicleCommandCandidate()
        set_context(
            message.metadata.context,
            run_id=epoch.run_id,
            producer_boot_id=self.producer_boot_id,
            channel_session_id=epoch.channel_session_id,
            sequence=sequence,
            source="trajectory_controller",
        )
        message.metadata.command_id = uuid_to_msg(uuid.uuid4())
        message.metadata.has_mission_id = True
        message.metadata.mission_id = uuid_to_msg(key[0])
        message.metadata.has_task_id = True
        message.metadata.task_id = uuid_to_msg(key[2])
        message.metadata.priority_class = CommandMetadata.PRIORITY_AUTONOMOUS
        if source_stamp_ns is None:
            with self._lock:
                source_stamp_ns = self._latest_control_ros_ns
            if source_stamp_ns <= 0:
                source_stamp_ns = self.ros_now_ns
        if source_stamp_ns <= 0:
            raise RuntimeError("candidate source timestamp 必须为正")
        set_freshness(
            message.freshness,
            stamp_ns=source_stamp_ns,
            max_age_ms=COMMAND_VALID_FOR_MS,
            valid_for_ms=COMMAND_VALID_FOR_MS,
            sim_time=True,
        )
        message.target_backend_session_id = uuid_to_msg(backend_session_id)
        message.execution_authorization_id = uuid_to_msg(execution_authorization_id)
        from .safety_ros import fill_vehicle_command

        fill_vehicle_command(message.command, command)
        set_result(
            message.controller_status,
            success=True,
            domain="COMMON",
            code=0,
            detail="阿克曼轨迹控制器候选命令",
        )
        self._publisher.publish(message)
        return source_stamp_ns

    def _publish_feedback(self, goal_handle, feedback: NavigationFeedback) -> None:
        message = FollowTrajectory.Feedback()
        message.phase = int(feedback.phase)
        message.progress = max(0.0, min(1.0, float(feedback.progress)))
        message.distance_remaining_m = max(0.0, float(feedback.distance_remaining_m))
        message.replan_count = max(0, int(feedback.replan_count))
        message.degraded = bool(feedback.degraded)
        status = ResultStatus()
        set_result(status, success=True, domain="COMMON", code=0, detail=feedback.detail or "轨迹控制中")
        message.latest_event = status.code
        goal_handle.publish_feedback(message)

    @staticmethod
    def _result(
        outcome: int,
        domain: str,
        code: int,
        detail: str,
        *,
        final_pose=None,
        position_error_m=None,
        yaw_error_rad=None,
        path_length_m=None,
        replan_count: int = 0,
    ):
        message = FollowTrajectory.Result()
        message.outcome = int(outcome)
        set_result(
            message.status,
            success=outcome == NavigationOutcome.COMPLETED and code == 0,
            domain=domain,
            code=code,
            detail=detail,
        )
        if final_pose is not None:
            message.has_final_pose = True
            message.final_pose.header.frame_id = final_pose.frame_id
            message.final_pose.pose.position.x = final_pose.x_m
            message.final_pose.pose.position.y = final_pose.y_m
            message.final_pose.pose.position.z = final_pose.z_m
            message.final_pose.pose.orientation.x = final_pose.qx
            message.final_pose.pose.orientation.y = final_pose.qy
            message.final_pose.pose.orientation.z = final_pose.qz
            message.final_pose.pose.orientation.w = final_pose.qw
        if position_error_m is not None:
            message.has_error_metrics = True
            message.position_error_m = float(position_error_m)
            message.yaw_error_rad = float(yaw_error_rad or 0.0)
            message.path_length_m = float(path_length_m or 0.0)
        message.replan_count = max(0, int(replan_count))
        message.attempt_count = 1
        return message

    @staticmethod
    def _finish(goal_handle, result):
        if result.outcome == FollowTrajectory.Result.CANCELED:
            goal_handle.canceled()
        elif result.outcome == FollowTrajectory.Result.COMPLETED:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    def _received_recently(self, received_ns: int, max_age_ns: int) -> bool:
        now = self.steady_now_ns
        return now >= received_ns and now - received_ns <= max_age_ns

    def _vehicle_fresh(self, vehicle: VehicleState) -> bool:
        freshness = vehicle.freshness
        generated_ns = time_from_msg(freshness.generated_stamp)
        max_age_ns = duration_to_ns(freshness.max_transport_age)
        now_ros = self.ros_now_ns
        return bool(
            generated_ns > 0
            and max_age_ns > 0
            and now_ros >= generated_ns
            and now_ros - generated_ns <= min(max_age_ns, STATE_MAX_AGE_NS)
            and freshness_time_quality_valid(freshness)
        )

    @staticmethod
    def _map_matches(message, expected: TaskMapIdentity) -> bool:
        return bool(
            uuid_from_msg(message.map_id) == expected.map_id
            and int(message.revision) == expected.revision
            and str(message.frame_id) == expected.frame_id
            and str(message.artifact_hash) == expected.artifact_hash
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TrajectoryControllerNode()
    executor = MultiThreadedExecutor(num_threads=4)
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
