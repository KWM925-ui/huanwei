"""Minimal P1 vehicle and cleaning-device backend Lifecycle nodes.

The two nodes deliberately implement only the contract boundary:

* accept one fresh ``Authorized*Command`` stream;
* bind every command to the current run/channel/backend session;
* expose capabilities, actual state, and ACK as three separate outputs; and
* expire the local command with a steady-clock timer.

There is no navigation, Gazebo dynamics, CAN protocol, or cleaning-success
logic here.  Those are later adapters behind the same messages.  Keeping this
file small and contract-focused prevents a simulation shortcut from becoming
an accidental real-vehicle assumption.
"""

from __future__ import annotations

import copy
import math
import os
import threading
import uuid
from collections import deque
from dataclasses import dataclass
from pathlib import Path

import rclpy
from builtin_interfaces.msg import Duration
from dg202604_interfaces.msg import (
    AuthorizedCleaningCommand,
    AuthorizedVehicleCommand,
    CapabilityMetadata,
    CapabilityRef,
    CommandMetadata,
    FaultState,
    FreshnessMetadata,
    MotionLimits,
    ResultStatus,
    TimeQuality,
    TransportSessionState,
    VehicleCapabilities,
    VehicleCommandAck,
    VehicleMotionCommand,
    VehicleState,
    WorkCommandAck,
    WorkDeviceCapabilities,
    WorkDeviceState,
    WorkSafetyLimits,
)
from geometry_msgs.msg import Quaternion, Twist
from lifecycle_msgs.msg import State
from nav_msgs.msg import Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rclpy.duration import Duration as RclpyDuration
from sensor_msgs.msg import JointState
from rosgraph_msgs.msg import Clock as ClockMessage

from ..core.backend import (
    BackendCommandGate,
    CommandDecision,
    CommandEnvelope,
    DecisionKind,
    MotionLimitValues,
    SessionEpoch,
    ValidationResult,
    VehicleCommandValues,
    VehicleLeaseExpiryAction,
    VehicleValidationConfig,
    WorkCommandValues,
    WorkLimitValues,
    WorkValidationConfig,
    validate_vehicle_command,
    validate_work_command,
    vehicle_lease_expiry_action,
)
from ..core.identity_clock import ZERO_UUID
from ..core.profile import ProfileConfig, ProfileError
from ..core.vehicle_adapter import (
    CLASSIC_GAZEBO_JOINT_STATE_LAYOUT,
    GAZEBO_SIM_JOINT_STATE_LAYOUT,
    GazeboJointStateLayout,
    WheelOdometryEstimate,
    WheelOdometryIntegrator,
    to_gazebo_ackermann_intent,
    to_gazebo_sim_intent,
)
from .common import (
    clock_qos,
    package_profile_paths,
    set_context,
    set_freshness,
    set_result,
    time_to_msg,
    uuid_from_msg,
    uuid_to_msg,
    zero_duration,
)


GAZEBO_WHEEL_STATE_MAX_AGE_NS = 250_000_000
STOPPED_SPEED_EPSILON_MPS = 0.05
# 轮速积分仍处理每一帧原始关节状态，但业务里程计只需以 50 Hz 送入
# ROS 图即可满足现有 50 ms source-age 契约。将序列化移出高频传感器回调，
# 避免在 Python executor 中挤压授权命令和安全时序。
WHEEL_ODOMETRY_PUBLISH_PERIOD_NS = 20_000_000
# 能力是带 session/backend 身份的权威状态快照。它使用 transient-local
# QoS，但启动期跨进程发现与 session 轮换仍可能让下游在首帧到达前完成本地
# 缓存清理；低频重公告只重传同一权威快照，不延长命令、许可或状态的新鲜度。
CAPABILITY_REANNOUNCE_INTERVAL_NS = 500_000_000
# 显式 /clock 观察只服务时间身份和命令乱序处理。vehicle/state 的 50 Hz
# 心跳由 steady 定时器独立驱动，避免在 /clock 用户回调早于 rclpy time
# source 更新时制造 future/stale 抖动；50 ms 来源年龄契约保持不变。
CLOCK_OBSERVATION_INTERVAL_NS = 5_000_000
# vehicle/state 的来源年龄上限仍是消息内声明的 50 ms。10 ms 心跳给 DDS
# 调度和下游 keep-last-1 留出一个周期余量；它不是放宽 freshness，而是
# 避免 20 ms 心跳在 joint-state/命令回调竞争时跨过两个仿真步。
# Vehicle state remains comfortably inside its 50 ms source-age contract while
# avoiding a redundant 100 Hz Python message-construction stream in SIL.
STATE_PUBLISH_INTERVAL_NS = 20_000_000


@dataclass(frozen=True)
class _DeferredAuthorizedVehicleCommand:
    """保存已验明身份、但本地仿真时钟尚未追上的一条车辆命令。

    这个槽只处理 DDS 跨 topic 到达顺序，不是命令缓冲区：命令仍以自身
    origin-age 与 valid_for 为界，到达时还会重新经过 BackendCommandGate。
    """

    message: AuthorizedVehicleCommand
    expires_at_steady_ns: int


@dataclass(frozen=True)
class _VehicleFaultSnapshot:
    """车辆状态中软件锁存故障的最小不可变表示。"""

    fault_id: str
    first_stamp_ns: int
    last_stamp_ns: int


@dataclass(frozen=True)
class _VehicleStateSnapshot:
    """在 backend 状态锁内捕获、在锁外转换为 ROS 消息的状态快照。"""

    stamp_ns: int
    context_sequence: int
    run_id: uuid.UUID
    channel_session_id: uuid.UUID
    producer_boot_id: uuid.UUID
    backend_instance_id: uuid.UUID
    backend_session_id: uuid.UUID
    speed_mps: float
    acceleration_mps2: float
    front_wheel_angle_rad: float
    gear: int
    motion_mode: int
    stopped: bool
    drive_available: bool
    last_accepted_id: uuid.UUID
    last_applied_id: uuid.UUID
    odometry_source: str
    data_age_ns: int
    faults: tuple[_VehicleFaultSnapshot, ...]
    status_success: bool
    status_domain: str
    status_code: int
    status_detail: str


def _topic_qos(
    *,
    depth: int,
    deadline_ms: int = 0,
    lifespan_ms: int = 0,
    durability: QoSDurabilityPolicy = QoSDurabilityPolicy.VOLATILE,
) -> QoSProfile:
    """Build the finite, volatile QoS required by P1 command/state streams."""
    return QoSProfile(
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=durability,
        deadline=RclpyDuration(nanoseconds=deadline_ms * 1_000_000),
        lifespan=RclpyDuration(nanoseconds=lifespan_ms * 1_000_000),
    )


def _duration_ns(value: Duration) -> int:
    return int(value.sec) * 1_000_000_000 + int(value.nanosec)


def _now_ns(clock: Clock) -> int:
    return clock.now().nanoseconds


def _future_command_can_wait_for_clock(
    *,
    decision: CommandDecision,
    envelope: CommandEnvelope,
    gate: BackendCommandGate,
    now_ros_ns: int,
) -> bool:
    """只接受一个受原始 lease 严格约束的仿真时钟乱序窗口。"""

    if (
        decision.kind is not DecisionKind.EXPIRED
        or decision.detail != "command origin age is outside its permitted bound"
        or envelope.generated_ros_ns <= now_ros_ns
        or envelope.max_transport_age_ns <= 0
        or envelope.valid_for_ns <= 0
    ):
        return False
    future_ns = envelope.generated_ros_ns - now_ros_ns
    return future_ns <= min(
        envelope.max_transport_age_ns,
        gate.max_origin_age_ns,
    )


def _vehicle_command_is_stop(message: AuthorizedVehicleCommand) -> bool:
    """判断授权车辆命令是否为显式 STOP。"""

    return bool(
        message.command.longitudinal_mode
        == VehicleMotionCommand.LONGITUDINAL_STOP
    )


def _vehicle_command_is_protective_stop(
    message: AuthorizedVehicleCommand,
) -> bool:
    """只把 safety_gate 显式生成的保护 STOP 视为重授权边界。"""

    return bool(
        _vehicle_command_is_stop(message)
        and message.authorization_status.code.domain == "SAFETY"
    )


def _nonzero(value: uuid.UUID) -> bool:
    return isinstance(value, uuid.UUID) and value != ZERO_UUID


def _epoch_from_session(message: TransportSessionState) -> SessionEpoch | None:
    if message.state != TransportSessionState.READY:
        return None
    run_id = uuid_from_msg(message.context.run_id)
    channel_session_id = uuid_from_msg(message.context.channel_session_id)
    if not _nonzero(run_id) or not _nonzero(channel_session_id):
        return None
    return SessionEpoch(run_id, channel_session_id)


def _time_quality_is_valid(freshness: FreshnessMetadata) -> bool:
    return bool(
        freshness.generated_stamp.sec > 0 or freshness.generated_stamp.nanosec > 0
    ) and bool(
        freshness.time_quality.source_stamp_valid
        and freshness.time_quality.sync_state == TimeQuality.SYNC_SYNCED
    )


def _command_envelope(
    *,
    metadata: CommandMetadata,
    freshness: FreshnessMetadata,
    target_backend_session_id: uuid.UUID,
    extra_ids: tuple[uuid.UUID, ...],
) -> CommandEnvelope:
    context = metadata.context
    return CommandEnvelope(
        schema_version=(
            int(context.schema_version.major),
            int(context.schema_version.minor),
            int(context.schema_version.patch),
        ),
        run_id=uuid_from_msg(context.run_id),
        producer_boot_id=uuid_from_msg(context.producer_boot_id),
        channel_session_id=uuid_from_msg(context.channel_session_id),
        sequence=int(context.sequence),
        source=context.source,
        command_id=uuid_from_msg(metadata.command_id),
        target_backend_session_id=target_backend_session_id,
        critical_authorization_ids=extra_ids,
        generated_ros_ns=_duration_or_time_ns(freshness.generated_stamp),
        max_transport_age_ns=_duration_ns(freshness.max_transport_age),
        valid_for_ns=_duration_ns(freshness.valid_for),
        time_quality_valid=_time_quality_is_valid(freshness),
        authorization_succeeded=False,
    )


def _duration_or_time_ns(value) -> int:
    return int(value.sec) * 1_000_000_000 + int(value.nanosec)


def _with_authorization(envelope: CommandEnvelope, status: ResultStatus) -> CommandEnvelope:
    return CommandEnvelope(
        schema_version=envelope.schema_version,
        run_id=envelope.run_id,
        producer_boot_id=envelope.producer_boot_id,
        channel_session_id=envelope.channel_session_id,
        sequence=envelope.sequence,
        source=envelope.source,
        command_id=envelope.command_id,
        target_backend_session_id=envelope.target_backend_session_id,
        critical_authorization_ids=envelope.critical_authorization_ids,
        generated_ros_ns=envelope.generated_ros_ns,
        max_transport_age_ns=envelope.max_transport_age_ns,
        valid_for_ns=envelope.valid_for_ns,
        time_quality_valid=envelope.time_quality_valid,
        authorization_succeeded=bool(status.success),
    )


def _decision_rejected(domain: str, code: int, detail: str) -> CommandDecision:
    return CommandDecision(DecisionKind.REJECTED, domain, code, detail)


def _yaw_to_quaternion(yaw_rad: float) -> Quaternion:
    """Convert planar wheel-integrator yaw into a ROS quaternion."""
    import math

    half = yaw_rad / 2.0
    return Quaternion(x=0.0, y=0.0, z=math.sin(half), w=math.cos(half))


class BackendLifecycleNode(LifecycleNode):
    """Shared lifecycle/session plumbing; device semantics stay in subclasses."""

    def __init__(self, node_name: str) -> None:
        super().__init__(node_name, enable_communication_interface=True)
        _, profile_path, lock_path = package_profile_paths()
        self.declare_parameter("profile_path", str(profile_path))
        self.declare_parameter("profile_lock_path", str(lock_path))
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)
        self._profile: ProfileConfig | None = None
        self._profile_error: str | None = None
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        # Gazebo 的 /clock 与 joint-state 都可能高频到达。每条带时间序列
        # 语义的输入流使用独立互斥组，防止新样本先于旧样本获得锁。10 ms
        # backend tick 自身也必须互斥：可重入 timer 会让多个过期检查同时
        # 排队争抢唯一状态锁，反而挤压 50 Hz 授权命令并制造假性 TTL 断流。
        # RLock 将跨流状态读写串行化，保持命令、ACK 与 session 因果边界。
        self._backend_lock = threading.RLock()
        self._io_callback_group = MutuallyExclusiveCallbackGroup()
        self._session_callback_group = MutuallyExclusiveCallbackGroup()
        self._clock_callback_group = MutuallyExclusiveCallbackGroup()
        self._command_callback_group = MutuallyExclusiveCallbackGroup()
        self._publish_callback_group = MutuallyExclusiveCallbackGroup()
        self._producer_boot_id = uuid.uuid4()
        self._backend_instance_id = uuid.uuid4()
        self._backend_session_id = ZERO_UUID
        self._system_session: SessionEpoch | None = None
        self._session_subscription = None
        # Gazebo 的仿真时钟跳变可能大于 steady 定时器周期。SIL 后端在
        # 每次 /clock 更新后补发一次状态，避免状态源时间戳落后整个时钟
        # 跳变窗口；真实底盘后端不启用该订阅，仍按自身硬件节拍发布。
        self._clock_subscription = None
        self._timer = None
        self._publish_timer = None
        self._clock_observation_lock = threading.Lock()
        self._last_clock_observation_steady_ns = 0
        # 仿真 backend 的事件回调可能早于 rclpy time source 更新。保留最近
        # 明确收到的 /clock，状态/ACK 事件统一用它生成源时间戳；没有仿真时钟
        # 时才回退到节点时钟，真实底盘不会因此伪造时间。
        self._latest_observed_sim_clock_ns: int | None = None
        self._previous_observed_sim_clock_ns: int | None = None
        self._active = False
        self._state_sequence = 0
        self._ack_sequence = 0
        self._last_capability_publish_steady_ns: int | None = None
        # 状态/能力消息先在 backend 锁内构造不可变快照，再由回调返回后
        # 在独立发布锁内送入 DDS。发布可能因 Python 序列化或下游调度
        # 暂停数十毫秒，不能让它占住命令 TTL 的状态锁。
        self._publish_lock = threading.Lock()
        # 生命周期清理不能与一次正在进行的 DDS publish 并发销毁
        # publisher。该锁只覆盖实际 I/O，不覆盖 backend 状态锁或快照构造。
        self._publisher_io_lock = threading.Lock()
        self._pending_state_messages = deque()
        # 车辆状态先以不可变快照排队；ROS 消息构造放在锁外完成。作业
        # backend 仍可直接使用 _pending_state_messages 的现有路径。
        self._pending_vehicle_state_snapshots = deque()
        self._pending_capability_messages = deque()
        # actuator 输出只需要最新值；旧速度在新的 STOP 或下一条授权命令
        # 到来时没有独立发送价值。ACK 则必须逐条保留，供上游完成命令闭环。
        self._pending_gazebo_command = None
        self._pending_ack_messages = deque()

    @property
    def profile(self) -> ProfileConfig | None:
        return self._profile

    @property
    def system_session(self) -> SessionEpoch | None:
        return self._system_session

    @property
    def backend_session_id(self) -> uuid.UUID:
        return self._backend_session_id

    @property
    def backend_instance_id(self) -> uuid.UUID:
        return self._backend_instance_id

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        callback_start_ns = _now_ns(self._steady_clock)
        with self._backend_lock:
            lock_acquired_ns = _now_ns(self._steady_clock)
            result = self._on_configure_locked(state)
        if getattr(self, "_trace_command_timing", False):
            duration_ns = _now_ns(self._steady_clock) - callback_start_ns
            if duration_ns > 5_000_000 or lock_acquired_ns - callback_start_ns > 5_000_000:
                self.get_logger().info(
                    "command_timing lifecycle_configure "
                    f"lock_wait_ns={lock_acquired_ns - callback_start_ns} "
                    f"duration_ns={duration_ns}"
                )
        return result

    def _on_configure_locked(self, state: State) -> TransitionCallbackReturn:
        """Load the hash-locked profile before any executable output exists."""
        try:
            if self.get_parameter("use_sim_time").value is not True:
                raise ProfileError("P1 backend requires use_sim_time=true")
            self._profile = ProfileConfig.load(
                package_profile_paths()[0],
                Path(self.get_parameter("profile_path").value),
                Path(self.get_parameter("profile_lock_path").value),
            )
            self._session_subscription = self.create_subscription(
                TransportSessionState,
                "transport/session_state",
                self._on_session,
                _topic_qos(depth=1, deadline_ms=200, lifespan_ms=100),
                callback_group=self._session_callback_group,
            )
            # 两个 P1 backend 都以仿真时间声明状态。车辆 backend 还用该
            # 回调驱动周期状态；作业 backend 只记录最新权威时间，避免 steady
            # 定时器或命令事件读取到滞后的 rclpy time-source 缓存。
            self._clock_subscription = self.create_subscription(
                ClockMessage,
                "/clock",
                self._on_sim_clock,
                clock_qos(),
                callback_group=self._clock_callback_group,
            )
            self._timer = self.create_timer(
                0.01,
                self._tick,
                callback_group=self._io_callback_group,
                clock=self._steady_clock,
            )
            # DDS 序列化可能瞬时占用数十毫秒。独立发布回调组让命令、时钟
            # 和轮速回调只更新内存快照，不把发布延迟带入 TTL 临界路径。
            self._publish_timer = self.create_timer(
                0.005,
                self._flush_pending_publications,
                callback_group=self._publish_callback_group,
                clock=self._steady_clock,
            )
            self._configure_backend()
            return super().on_configure(state)
        except (ProfileError, ValueError, RuntimeError) as exc:
            self.get_logger().error(f"{self.get_name()} configuration rejected: {exc}")
            self._profile_error = str(exc)
            return TransitionCallbackReturn.FAILURE

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        callback_start_ns = _now_ns(self._steady_clock)
        with self._backend_lock:
            lock_acquired_ns = _now_ns(self._steady_clock)
            result = self._on_activate_locked(state)
        self._flush_pending_publications()
        if getattr(self, "_trace_command_timing", False):
            duration_ns = _now_ns(self._steady_clock) - callback_start_ns
            if duration_ns > 5_000_000 or lock_acquired_ns - callback_start_ns > 5_000_000:
                self.get_logger().info(
                    "command_timing lifecycle_activate "
                    f"lock_wait_ns={lock_acquired_ns - callback_start_ns} "
                    f"duration_ns={duration_ns}"
                )
        return result

    def _on_activate_locked(self, state: State) -> TransitionCallbackReturn:
        """Allocate a new backend session on every activation."""
        if self._profile is None:
            return TransitionCallbackReturn.FAILURE
        self._backend_session_id = uuid.uuid4()
        self._state_sequence = 0
        self._ack_sequence = 0
        self._active = False
        self._activate_backend()
        result = super().on_activate(state)
        if result == TransitionCallbackReturn.SUCCESS:
            self._active = True
            self._publish_capabilities_now(_now_ns(self._steady_clock))
            self._publish_state()
        return result

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        with self._backend_lock:
            return self._on_deactivate_locked(state)

    def _on_deactivate_locked(self, state: State) -> TransitionCallbackReturn:
        """Make the local executor safe before lifecycle publishers stop."""
        if self._active:
            self._force_safe("backend lifecycle deactivated")
            self._publish_state()
            # 停用前同步发出最后的安全快照；这是生命周期边界，允许一次
            # 有界的 DDS 发布，但普通命令/tick 路径不会走到这里。
            self._flush_pending_publications()
        result = super().on_deactivate(state)
        self._active = False
        self._deactivate_backend()
        return result

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        with self._backend_lock:
            return self._on_cleanup_locked(state)

    def _on_cleanup_locked(self, state: State) -> TransitionCallbackReturn:
        self._active = False
        self._system_session = None
        if self._timer is not None:
            self.destroy_timer(self._timer)
            self._timer = None
        if self._publish_timer is not None:
            self.destroy_timer(self._publish_timer)
            self._publish_timer = None
        if self._session_subscription is not None:
            self.destroy_subscription(self._session_subscription)
            self._session_subscription = None
        if self._clock_subscription is not None:
            self.destroy_subscription(self._clock_subscription)
            self._clock_subscription = None
        self._cleanup_backend()
        with self._publish_lock:
            self._pending_state_messages.clear()
            self._pending_vehicle_state_snapshots.clear()
            self._pending_capability_messages.clear()
            self._pending_gazebo_command = None
            self._pending_ack_messages.clear()
        self._profile = None
        self._backend_session_id = ZERO_UUID
        self._latest_observed_sim_clock_ns = None
        self._previous_observed_sim_clock_ns = None
        return super().on_cleanup(state)

    def _on_session(self, message: TransportSessionState) -> None:
        callback_start_ns = _now_ns(self._steady_clock)
        with self._backend_lock:
            lock_acquired_ns = _now_ns(self._steady_clock)
            self._handle_session(message)
        if getattr(self, "_trace_command_timing", False):
            duration_ns = _now_ns(self._steady_clock) - callback_start_ns
            if duration_ns > 5_000_000 or lock_acquired_ns - callback_start_ns > 5_000_000:
                self.get_logger().info(
                    "command_timing session_callback "
                    f"lock_wait_ns={lock_acquired_ns - callback_start_ns} "
                    f"duration_ns={duration_ns}"
                )

    def _handle_session(self, message: TransportSessionState) -> None:
        """在 backend 状态锁内处理 session 轮换，阻止旧动作跨通道存活。"""

        new_epoch = _epoch_from_session(message)
        if new_epoch == self._system_session:
            return
        self._system_session = new_epoch
        if self._gate_is_ready():
            if new_epoch is None:
                self._unbind_command_gate()
                self._force_safe("system session closed")
            else:
                self._bind_command_gate(new_epoch)
                # A new channel is a new command correlation epoch.  Existing
                # motion/work must not survive it, even if its TTL remains.
                self._force_safe("system channel session rotated")
            if self._active:
                self._publish_capabilities_now(_now_ns(self._steady_clock))
                self._publish_state()

    def _tick(self) -> None:
        callback_start_ns = _now_ns(self._steady_clock)
        with self._backend_lock:
            lock_acquired_ns = _now_ns(self._steady_clock)
            self._handle_tick()
        if getattr(self, "_trace_command_timing", False):
            duration_ns = _now_ns(self._steady_clock) - callback_start_ns
            if duration_ns > 5_000_000 or lock_acquired_ns - callback_start_ns > 5_000_000:
                self.get_logger().info(
                    "command_timing backend_tick "
                    f"lock_wait_ns={lock_acquired_ns - callback_start_ns} "
                    f"duration_ns={duration_ns}"
                )

    def _handle_tick(self) -> None:
        """在 backend 状态锁内执行短周期心跳与本地 TTL 看门狗。"""

        if self._active:
            now_steady_ns = _now_ns(self._steady_clock)
            # 不依赖“首帧一定被每个 late-joiner 收到”的偶然时序。该消息
            # 没有执行授权语义；控制器仍会逐次比对其中的 run/channel 与
            # backend session，旧快照也不会因此恢复任何车辆动作。
            if (
                self._last_capability_publish_steady_ns is None
                or now_steady_ns - self._last_capability_publish_steady_ns
                >= CAPABILITY_REANNOUNCE_INTERVAL_NS
            ):
                self._publish_capabilities_now(now_steady_ns)
            self._tick_backend(now_steady_ns)

    def _on_sim_clock(self, message: ClockMessage) -> None:
        """记录当前仿真时钟，并按需刷新车辆状态。"""
        # Gazebo lockstep 可以按物理步级发布 /clock。每一帧都抢占 Python
        # executor 只会阻塞状态心跳；保留最新观察即可，因为状态本身仍由
        # 10 ms 共享限频发布，暂停或断流仍会由 steady 侧 fail-closed。
        now_steady_ns = _now_ns(self._steady_clock)
        stamp_ns = int(message.clock.sec) * 1_000_000_000 + int(
            message.clock.nanosec
        )
        with self._clock_observation_lock:
            # 即使本帧被下方限频合并，也必须更新事件发布使用的权威时间。
            # 这只是记录已经收到的 /clock，不预测或延长任何 lease。
            latest = self._latest_observed_sim_clock_ns
            if latest is None or stamp_ns < latest:
                self._previous_observed_sim_clock_ns = None
            elif stamp_ns > latest:
                self._previous_observed_sim_clock_ns = latest
            self._latest_observed_sim_clock_ns = stamp_ns
            if (
                self._last_clock_observation_steady_ns > 0
                and now_steady_ns - self._last_clock_observation_steady_ns
                < CLOCK_OBSERVATION_INTERVAL_NS
            ):
                return
            self._last_clock_observation_steady_ns = now_steady_ns
        if not getattr(self, "_gazebo_io_enabled", False):
            return
        callback_start_ns = _now_ns(self._steady_clock)
        with self._backend_lock:
            lock_acquired_ns = _now_ns(self._steady_clock)
            self._handle_sim_clock(message)
        if getattr(self, "_trace_command_timing", False):
            duration_ns = _now_ns(self._steady_clock) - callback_start_ns
            if duration_ns > 5_000_000 or lock_acquired_ns - callback_start_ns > 5_000_000:
                self.get_logger().info(
                    "command_timing sim_clock_callback "
                    f"lock_wait_ns={lock_acquired_ns - callback_start_ns} "
                    f"duration_ns={duration_ns}"
                )

    def _handle_sim_clock(self, message: ClockMessage) -> None:
        """在 backend 状态锁内处理 Gazebo 时钟，限制状态刷新为最多 100 Hz。"""

        if not self._active or not getattr(self, "_gazebo_io_enabled", False):
            return
        # Gazebo 的 /clock 频率可能达到物理步进频率，不能把每一帧都
        # 放大成 vehicle/state。限制为最多 100 Hz，既能覆盖仿真时钟
        # 跳变，又不会挤压导航、许可和控制回调。
        now_steady_ns = _now_ns(self._steady_clock)
        stamp_ns = int(message.clock.sec) * 1_000_000_000 + int(
            message.clock.nanosec
        )
        if (
            self._last_sim_clock_ns is not None
            and stamp_ns > self._last_sim_clock_ns
            and self._gazebo_simulation_started_steady_ns is None
        ):
            # paused-SIL 的第一段推进标志着物理插件开始获得调度机会。
            # 这只移动启动宽限的起点；之后所有轮速源健康判断仍用 steady
            # clock，仿真停止不能把真实断流伪装成“时间没有过去”。
            self._gazebo_simulation_started_steady_ns = now_steady_ns
        self._last_sim_clock_ns = stamp_ns
        self._drain_deferred_future_command(
            now_ros_ns=stamp_ns,
            now_steady_ns=now_steady_ns,
        )

    def _gate_is_ready(self) -> bool:
        return hasattr(self, "_gate")

    def _source_ros_now_ns(self) -> int:
        """返回 backend 状态、ACK 和命令校验使用的当前 ROS 源时间。"""

        observed = getattr(self, "_latest_observed_sim_clock_ns", None)
        if isinstance(observed, int) and observed > 0:
            return observed
        return self.get_clock().now().nanoseconds

    def _state_source_stamp_ns(self) -> int:
        """在最近两个明确时钟帧之间生成保守的状态/ACK 源时间戳。

        不同节点对同一 /clock 帧的 DDS 到达顺序并不保证一致。事件回调若
        直接使用最新帧，安全消费者可能暂时看到未来时间；只用 rclpy time
        source 又可能落后三个 20 ms 步长。将时间限制在“上一明确帧到最新帧”
        区间内，最多保守一个已知仿真步，不制造未来样本，也不延长有效期。
        """

        observed = getattr(self, "_latest_observed_sim_clock_ns", None)
        previous = getattr(self, "_previous_observed_sim_clock_ns", None)
        local_now = self.get_clock().now().nanoseconds
        if isinstance(observed, int) and observed > 0:
            lower_bound = (
                previous
                if isinstance(previous, int) and 0 < previous <= observed
                else observed
            )
            if local_now <= 0:
                return lower_bound
            return min(observed, max(lower_bound, local_now))
        return local_now

    # Subclasses implement the following narrow hooks.
    def _configure_backend(self) -> None:
        raise NotImplementedError

    def _activate_backend(self) -> None:
        raise NotImplementedError

    def _deactivate_backend(self) -> None:
        raise NotImplementedError

    def _cleanup_backend(self) -> None:
        raise NotImplementedError

    def _bind_command_gate(self, epoch: SessionEpoch) -> None:
        raise NotImplementedError

    def _unbind_command_gate(self) -> None:
        raise NotImplementedError

    def _tick_backend(self, now_steady_ns: int) -> None:
        raise NotImplementedError

    def _force_safe(self, reason: str) -> None:
        raise NotImplementedError

    def _publish_capabilities(self) -> None:
        raise NotImplementedError

    def _publish_capabilities_now(self, now_steady_ns: int) -> None:
        """公告当前能力快照，并记录低频重公告的稳态时间。"""

        self._publish_capabilities()
        self._last_capability_publish_steady_ns = now_steady_ns

    def _queue_state_message(self, message) -> None:
        """暂存已完成构造的状态快照，供回调退出锁后发布。"""
        with self._publish_lock:
            # 状态 topic 使用 keep-last-1；丢弃尚未送出的旧快照，避免
            # 发布器短暂变慢时形成无限队列并反过来饿死命令回调。
            self._pending_state_messages.clear()
            self._pending_state_messages.append(message)

    def _queue_capability_message(self, message) -> None:
        """暂存已完成构造的能力快照，避免能力重公告占用状态锁。"""
        with self._publish_lock:
            self._pending_capability_messages.clear()
            self._pending_capability_messages.append(message)

    def _flush_pending_publications(self) -> None:
        """按生成顺序把快照送入 DDS；锁内只交换队列，不等待 DDS。"""
        # publisher 的生命周期由 cleanup 与本锁协调。统一先拿 I/O 锁再拿
        # 队列锁，避免 flush 与 cleanup 以相反顺序取锁而形成死锁。
        with self._publisher_io_lock:
            # 先把待发布内容搬到本地列表。这样状态/命令回调最多只等待一次
            # 极短的内存锁，不会在 backend 状态锁内等待慢速 DDS 序列化。
            with self._publish_lock:
                capability_publisher = getattr(self, "_capability_publisher", None)
                capability_messages = list(self._pending_capability_messages)
                self._pending_capability_messages.clear()
                state_publisher = getattr(self, "_state_publisher", None)
                state_messages = list(self._pending_state_messages)
                self._pending_state_messages.clear()
                vehicle_state_snapshots = list(
                    self._pending_vehicle_state_snapshots
                )
                self._pending_vehicle_state_snapshots.clear()
                gazebo_command_publishers = (
                    getattr(self, "_gazebo_command_publisher", None),
                    getattr(self, "_gazebo_sim_command_publisher", None),
                )
                gazebo_command = self._pending_gazebo_command
                self._pending_gazebo_command = None
                ack_publisher = getattr(self, "_ack_publisher", None)
                ack_messages = list(self._pending_ack_messages)
                self._pending_ack_messages.clear()

            # 实际 DDS 调用始终在 backend 状态锁之外执行，不能把序列化
            # 抖动传回命令 TTL 路径。
            project_command_publisher, sim_command_publisher = gazebo_command_publishers
            if (
                gazebo_command is not None
                and project_command_publisher is not None
                and project_command_publisher.is_activated
            ):
                project_message, sim_message = gazebo_command
                project_command_publisher.publish(project_message)
                if (
                    sim_message is not None
                    and sim_command_publisher is not None
                    and sim_command_publisher.is_activated
                ):
                    sim_command_publisher.publish(sim_message)
            if capability_publisher is not None and capability_publisher.is_activated:
                for message in capability_messages:
                    capability_publisher.publish(message)
            if state_publisher is not None and state_publisher.is_activated:
                for message in state_messages:
                    state_publisher.publish(message)
                for snapshot in vehicle_state_snapshots:
                    state_publisher.publish(
                        self._vehicle_state_message_from_snapshot(snapshot)
                    )
            if ack_publisher is not None and ack_publisher.is_activated:
                for message in ack_messages:
                    ack_publisher.publish(message)

    def _publish_state(self) -> None:
        raise NotImplementedError

    def _next_context(self, target) -> None:
        self._state_sequence += 1
        epoch = self._system_session or SessionEpoch(ZERO_UUID, ZERO_UUID)
        set_context(
            target,
            run_id=epoch.run_id,
            producer_boot_id=self._producer_boot_id,
            channel_session_id=epoch.channel_session_id,
            sequence=self._state_sequence,
            source=self.get_name(),
        )

    def _next_ack_context(self, target) -> None:
        self._ack_sequence += 1
        epoch = self._system_session or SessionEpoch(ZERO_UUID, ZERO_UUID)
        set_context(
            target,
            run_id=epoch.run_id,
            producer_boot_id=self._producer_boot_id,
            channel_session_id=epoch.channel_session_id,
            sequence=self._ack_sequence,
            source=self.get_name(),
        )


class SimVehicleBackend(BackendLifecycleNode):
    """P1 vehicle backend with a replaceable Gazebo command adapter.

    The node remains the sole ROS vehicle-backend authority: it validates only
    ``vehicle/command_authorized``, publishes the unified state/ACK/capability
    streams, and republishes Gazebo's wheel-derived odometry.  Gazebo itself
    is only an external actuator and sensor source; it does not publish the
    business TF tree.  The real CAN implementation will replace the two
    Gazebo I/O endpoints without changing this command contract.
    """

    def __init__(self) -> None:
        super().__init__("sim_vehicle_backend")
        self._command_subscription = None
        self._state_publisher = None
        self._ack_publisher = None
        self._capability_publisher = None
        self._gazebo_command_publisher = None
        self._gazebo_sim_command_publisher = None
        self._wheel_odometry_publisher = None
        self._gazebo_joint_state_subscription = None
        self._wheel_odometry_flush_timer = None
        self._wheel_odometry_lock = threading.Lock()
        # 原始 joint-state 解析和轮速积分不应占用 command/session 状态锁。
        # 该锁只保证积分器按传感器顺序消费样本；结果提交到 backend 状态时
        # 仍经过 _backend_lock 的短临界区。
        self._joint_state_lock = threading.Lock()
        self._pending_wheel_odometry = None
        self._last_wheel_odometry_publish_steady_ns: int | None = None
        self._joint_state_callback_group = MutuallyExclusiveCallbackGroup()
        self._gate: BackendCommandGate | None = None
        self._config = VehicleValidationConfig(
            max_forward_speed_mps=1.0,
            max_reverse_speed_mps=0.5,
            max_acceleration_mps2=0.8,
            max_deceleration_mps2=1.5,
            max_front_wheel_angle_rad=0.65,
            max_front_wheel_angle_rate_radps=1.0,
            supported_gears=(VehicleMotionCommand.GEAR_NEUTRAL, VehicleMotionCommand.GEAR_DRIVE, VehicleMotionCommand.GEAR_REVERSE),
            supported_stop_modes=(
                VehicleMotionCommand.STOP_COAST,
                VehicleMotionCommand.STOP_HOLD,
                VehicleMotionCommand.STOP_CONTROLLED_BRAKE,
                VehicleMotionCommand.STOP_MAX_AVAILABLE_BRAKE,
            ),
        )
        self._limits = MotionLimitValues(
            valid_fields=(
                MotionLimits.VALID_MAX_FORWARD_SPEED
                | MotionLimits.VALID_MAX_REVERSE_SPEED
                | MotionLimits.VALID_MAX_ACCELERATION
                | MotionLimits.VALID_MAX_DECELERATION
                | MotionLimits.VALID_MAX_FRONT_WHEEL_ANGLE
                | MotionLimits.VALID_MAX_FRONT_WHEEL_ANGLE_RATE
            ),
            max_forward_speed_mps=1.0,
            max_reverse_speed_mps=0.5,
            max_acceleration_mps2=0.8,
            max_deceleration_mps2=1.5,
            max_front_wheel_angle_rad=0.65,
            max_front_wheel_angle_rate_radps=1.0,
        )
        self._speed_mps = 0.0
        self._acceleration_mps2 = 0.0
        self._front_wheel_angle_rad = 0.0
        self._gear = VehicleMotionCommand.GEAR_NEUTRAL
        self._motion_mode = VehicleState.MODE_DISABLED
        self._stopped = True
        self._last_accepted_id = ZERO_UUID
        self._last_applied_id = ZERO_UUID
        self._active_message: AuthorizedVehicleCommand | None = None
        self._command_deadline_ns: int | None = None
        self._deferred_future_command: _DeferredAuthorizedVehicleCommand | None = None
        # STOP 之后锁定导致停车的 execution lease。只有新授权才能重新
        # 进入运动路径；这一层与 safety_gate 的 rearm 门互相独立，用于拦截
        # DDS 乱序到达的旧运动授权消息。
        self._blocked_motion_execution_id = ZERO_UUID
        self._status = (True, "COMMON", 0, "backend disabled")
        self._last_state_publish_ns = 0
        self.declare_parameter("gazebo_io_enabled", False)
        # ``classic`` keeps the existing stock plugin semantics. ``sim`` uses
        # Gazebo Sim/Fortress, whose Twist angular.z is yaw rate and whose
        # front steering joints are separate from wheel rolling joints.
        self.declare_parameter("gazebo_engine", "classic")
        self.declare_parameter(
            "gazebo_joint_state_topic", ""
        )
        self.declare_parameter(
            "gazebo_sim_command_topic", "/model/dg202604_ackermann/cmd_vel"
        )
        # 这个参数不是通用放宽项。仅当 launch 明确编排 Gazebo paused 时，
        # joint-state 启动预算才从仿真真正推进开始计时；正常启动保持原语义。
        self.declare_parameter("gazebo_start_paused", False)
        # Gazebo may need several seconds to load the world and advertise its
        # joint-state plugin after the lifecycle coordinator activates this
        # node.  This is only a startup grace period; once it expires, the
        # normal steady-clock freshness watchdog still latches a missing or
        # stale sensor as a backend fault.
        self.declare_parameter("gazebo_joint_state_startup_grace_s", 10.0)
        self._gazebo_io_enabled = False
        self._gazebo_engine = "classic"
        self._gazebo_joint_state_topic = "vehicle/gazebo/joint_states"
        self._gazebo_sim_command_topic = "/model/dg202604_ackermann/cmd_vel"
        self._gazebo_joint_state_layout: GazeboJointStateLayout = (
            CLASSIC_GAZEBO_JOINT_STATE_LAYOUT
        )
        self._gazebo_start_paused = False
        self._gazebo_joint_state_startup_grace_ns = 10_000_000_000
        self._last_sim_clock_ns: int | None = None
        self._gazebo_simulation_started_steady_ns: int | None = None
        self._wheel_odometry_integrator = WheelOdometryIntegrator(
            wheel_radius_m=0.15,
            wheelbase_m=0.60,
        )
        self._latest_wheel_estimate = None
        self._backend_state = "DISABLED"
        self._measured_speed_mps = 0.0
        self._measured_acceleration_mps2 = 0.0
        self._measured_front_wheel_angle_rad = 0.0
        self._last_odometry_source_stamp_ns = 0
        self._last_odometry_receive_steady_ns: int | None = None
        self._last_safe_command_ns: int | None = None
        # 仅供本轮故障定位的低噪声时序追踪。默认关闭，不改变任何安全判定。
        self._trace_command_timing = os.environ.get(
            "DG202604_BACKEND_TRACE", ""
        ) == "1"
        # Faults are latched at the backend boundary. A new command or a
        # deactivate/activate cycle must never re-arm a faulted actuator.
        self._fault_latched = False
        self._fault_id = ""
        self._fault_first_stamp_ns = 0
        self._fault_last_stamp_ns = 0
        self._activated_steady_ns: int | None = None

    def _configure_backend(self) -> None:
        self._gazebo_io_enabled = bool(self.get_parameter("gazebo_io_enabled").value)
        engine = str(self.get_parameter("gazebo_engine").value).strip().lower()
        if engine not in {"classic", "sim"}:
            raise ValueError("gazebo_engine must be 'classic' or 'sim'")
        self._gazebo_engine = engine
        configured_joint_state_topic = str(
            self.get_parameter("gazebo_joint_state_topic").value
        ).strip()
        self._gazebo_joint_state_topic = configured_joint_state_topic or (
            "/vehicle/gazebo/fortress/joint_states"
            if engine == "sim"
            else "vehicle/gazebo/joint_states"
        )
        self._gazebo_sim_command_topic = str(
            self.get_parameter("gazebo_sim_command_topic").value
        ).strip()
        if self._gazebo_io_enabled and not self._gazebo_joint_state_topic:
            raise ValueError("gazebo_joint_state_topic must not be empty")
        if self._gazebo_io_enabled and engine == "sim" and not self._gazebo_sim_command_topic:
            raise ValueError("gazebo_sim_command_topic must not be empty")
        self._gazebo_joint_state_layout = (
            GAZEBO_SIM_JOINT_STATE_LAYOUT
            if engine == "sim"
            else CLASSIC_GAZEBO_JOINT_STATE_LAYOUT
        )
        self._gazebo_start_paused = bool(
            self.get_parameter("gazebo_start_paused").value
        )
        grace_s = float(self.get_parameter("gazebo_joint_state_startup_grace_s").value)
        if grace_s < 0.0:
            raise ValueError("gazebo_joint_state_startup_grace_s must be non-negative")
        self._gazebo_joint_state_startup_grace_ns = int(grace_s * 1_000_000_000)
        self._state_publisher = self.create_lifecycle_publisher(
            VehicleState,
            "vehicle/state",
            _topic_qos(depth=5, deadline_ms=60, lifespan_ms=50),
        )
        self._ack_publisher = self.create_lifecycle_publisher(
            VehicleCommandAck,
            "vehicle/command_ack",
            _topic_qos(depth=20),
        )
        self._capability_publisher = self.create_lifecycle_publisher(
            VehicleCapabilities,
            "vehicle/capabilities",
            _topic_qos(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL),
        )
        self._command_subscription = self.create_subscription(
            AuthorizedVehicleCommand,
            "vehicle/command_authorized",
            self._on_command,
            _topic_qos(depth=1, deadline_ms=40, lifespan_ms=50),
            callback_group=self._command_callback_group,
        )
        if self._gazebo_io_enabled:
            # ``vehicle/gazebo/cmd_vel`` always keeps the project contract:
            # angular.z is the front-wheel angle.  Sim mode additionally
            # publishes a converted actuator stream below; both streams are
            # emitted by this lifecycle backend so a safety STOP reaches the
            # simulator without depending on a separate adapter process.
            self._gazebo_command_publisher = self.create_lifecycle_publisher(
                Twist,
                "vehicle/gazebo/cmd_vel",
                _topic_qos(depth=1, deadline_ms=40, lifespan_ms=50),
            )
            if self._gazebo_engine == "sim":
                self._gazebo_sim_command_publisher = self.create_lifecycle_publisher(
                    Twist,
                    self._gazebo_sim_command_topic,
                    _topic_qos(depth=1, deadline_ms=40, lifespan_ms=50),
                )
            # Only joint states enter the wheel odometry adapter. The
            # Ackermann plugin's own odometry is world-pose truth and is
            # intentionally not subscribed to.
            self._wheel_odometry_publisher = self.create_lifecycle_publisher(
                Odometry,
                "sensors/wheel/odometry",
                _topic_qos(depth=5, deadline_ms=60, lifespan_ms=50),
            )
            self._gazebo_joint_state_subscription = self.create_subscription(
                JointState,
                self._gazebo_joint_state_topic,
                self._on_gazebo_joint_states,
                # The stock Gazebo joint-state plugin publishes with the
                # default (infinite) DDS deadline.  Requesting a tighter
                # deadline would make the pair incompatible, so freshness is
                # enforced by the backend's steady-clock check instead.
                _topic_qos(depth=1),
                callback_group=self._joint_state_callback_group,
            )
            # 关节回调只做数值校验和积分；ROS 序列化放到低频独立 timer，
            # 这样高频 raw sensor 不会长时间占住 callback/GIL。
            self._wheel_odometry_flush_timer = self.create_timer(
                WHEEL_ODOMETRY_PUBLISH_PERIOD_NS / 1_000_000_000.0,
                self._flush_wheel_odometry,
                callback_group=self._publish_callback_group,
                clock=self._steady_clock,
            )
        self._gate = BackendCommandGate(
            backend_session_id=uuid.uuid4(),
            expected_source="safety_gate",
            max_origin_age_ns=120_000_000,
            valid_for_cap_ns=100_000_000,
        )

    def _activate_backend(self) -> None:
        self._gate = BackendCommandGate(
            backend_session_id=self._backend_session_id,
            expected_source="safety_gate",
            max_origin_age_ns=120_000_000,
            valid_for_cap_ns=100_000_000,
        )
        if self._system_session is not None:
            self._gate.bind_session(self._system_session)
        self._speed_mps = 0.0
        self._acceleration_mps2 = 0.0
        self._front_wheel_angle_rad = 0.0
        self._gear = VehicleMotionCommand.GEAR_NEUTRAL
        self._motion_mode = VehicleState.MODE_DISABLED
        self._stopped = True
        self._active_message = None
        self._command_deadline_ns = None
        self._deferred_future_command = None
        self._blocked_motion_execution_id = ZERO_UUID
        self._status = (True, "COMMON", 0, "backend active; waiting for authorized command")
        self._backend_state = "READY"
        self._measured_speed_mps = 0.0
        self._measured_acceleration_mps2 = 0.0
        self._measured_front_wheel_angle_rad = 0.0
        self._last_odometry_source_stamp_ns = 0
        self._last_odometry_receive_steady_ns = None
        self._last_safe_command_ns = None
        self._last_sim_clock_ns = None
        self._last_clock_observation_steady_ns = 0
        self._gazebo_simulation_started_steady_ns = None
        with self._joint_state_lock:
            self._wheel_odometry_integrator.reset()
        self._latest_wheel_estimate = None
        with self._wheel_odometry_lock:
            self._pending_wheel_odometry = None
            self._last_wheel_odometry_publish_steady_ns = None
        self._activated_steady_ns = _now_ns(self._steady_clock)
        # Cleanup is the explicit maintenance reset. Reactivation preserves
        # the latch and remains stopped until cleanup/configure is completed.
        if self._fault_latched:
            self._backend_state = "FAULT"
            self._motion_mode = VehicleState.MODE_FAULT
            self._stopped = True

    def _deactivate_backend(self) -> None:
        self._unbind_command_gate()
        self._active_message = None
        self._command_deadline_ns = None
        self._deferred_future_command = None
        self._blocked_motion_execution_id = ZERO_UUID
        self._backend_state = "DISABLED"

    def _cleanup_backend(self) -> None:
        if self._wheel_odometry_flush_timer is not None:
            self.destroy_timer(self._wheel_odometry_flush_timer)
            self._wheel_odometry_flush_timer = None
        # 与发布 I/O 串行化，避免 flush 线程仍在 DDS 调用时销毁 publisher。
        with self._publisher_io_lock:
            with self._publish_lock:
                for item in (
                    self._command_subscription,
                    self._state_publisher,
                    self._ack_publisher,
                    self._capability_publisher,
                    self._gazebo_command_publisher,
                    self._gazebo_sim_command_publisher,
                    self._wheel_odometry_publisher,
                    self._gazebo_joint_state_subscription,
                ):
                    if item is not None:
                        try:
                            if hasattr(item, "destroy"):
                                item.destroy()
                        except Exception:  # noqa: BLE001 - cleanup must remain best effort
                            pass
                self._command_subscription = None
                self._state_publisher = None
                self._ack_publisher = None
                self._capability_publisher = None
                self._gazebo_command_publisher = None
                self._gazebo_sim_command_publisher = None
                self._wheel_odometry_publisher = None
                self._gazebo_joint_state_subscription = None
        with self._wheel_odometry_lock:
            self._pending_wheel_odometry = None
            self._last_wheel_odometry_publish_steady_ns = None
        self._gate = None
        self._deferred_future_command = None
        # on_cleanup is the deliberate maintenance reset. Deactivate alone
        # is intentionally insufficient to clear a safety latch.
        self._fault_latched = False
        self._fault_id = ""
        self._fault_first_stamp_ns = 0
        self._fault_last_stamp_ns = 0
        self._activated_steady_ns = None

    def _bind_command_gate(self, epoch: SessionEpoch) -> None:
        if self._gate is not None:
            self._gate.bind_session(epoch)

    def _unbind_command_gate(self) -> None:
        if self._gate is not None:
            self._gate.unbind_session()

    def _on_command(self, message: AuthorizedVehicleCommand) -> None:
        callback_start_ns = _now_ns(self._steady_clock)
        if self._trace_command_timing:
            self.get_logger().info(
                "command_timing callback_start "
                f"sequence={int(message.metadata.context.sequence)} "
                f"steady_ns={callback_start_ns}"
            )
        with self._backend_lock:
            lock_acquired_ns = _now_ns(self._steady_clock)
            if self._trace_command_timing and lock_acquired_ns - callback_start_ns > 5_000_000:
                self.get_logger().info(
                    "command_timing lock_wait "
                    f"sequence={int(message.metadata.context.sequence)} "
                    f"wait_ns={lock_acquired_ns - callback_start_ns}"
                )
            self._handle_command(message)

    def _handle_command(
        self,
        message: AuthorizedVehicleCommand,
        *,
        now_ros_ns: int | None = None,
        now_steady_ns: int | None = None,
        allow_future_clock_wait: bool = True,
    ) -> None:
        """在 backend 状态锁内校验并应用一条正式授权车辆命令。

        从等待槽取出的消息显式携带触发它的 ``/clock``，并禁止再次入槽，
        防止跨 topic 乱序演变成隐式重试或 TTL 延长。
        """

        if not self._active or self._gate is None:
            return
        # 传入显式时间时（例如延迟槽重新检查或纯逻辑测试）不能强制访问
        # ROS 节点的 steady clock；生产回调没有传入值时才读取本地时钟。
        # 这样既保留原始 TTL 的时间基准，也让命令校验逻辑可在无 ROS 夹具
        # 中被确定性复用。
        if now_steady_ns is None:
            now_steady_ns = _now_ns(self._steady_clock)
        trace_enabled = bool(getattr(self, "_trace_command_timing", False))
        trace_sequence = int(message.metadata.context.sequence)
        trace_source_ns = _duration_or_time_ns(message.freshness.generated_stamp)
        trace_receive_steady_ns = now_steady_ns
        if trace_enabled:
            self.get_logger().info(
                "command_timing receive "
                f"sequence={trace_sequence} source_ns={trace_source_ns} "
                f"steady_ns={trace_receive_steady_ns} "
                f"backend_state={self._backend_state}"
            )
        if self._fault_latched:
            self._publish_ack(
                message,
                VehicleCommandAck.REJECTED,
                _decision_rejected(
                    "BACKEND", 5,
                    "backend fault is latched; lifecycle reset required",
                ),
            )
            return
        command_id = uuid_from_msg(message.metadata.command_id)
        origin_id = uuid_from_msg(message.origin_command_id)
        target_backend = uuid_from_msg(message.target_backend_session_id)
        envelope = _command_envelope(
            metadata=message.metadata,
            freshness=message.freshness,
            target_backend_session_id=target_backend,
            extra_ids=(
                command_id,
                origin_id,
                uuid_from_msg(message.execution_authorization_id),
                uuid_from_msg(message.safety_permit_id),
                uuid_from_msg(message.readiness_lease_id),
            ),
        )
        envelope = _with_authorization(envelope, message.authorization_status)
        if now_ros_ns is None:
            now_ros_ns = self._source_ros_now_ns()
        if self._pending_command_blocks_incoming(message):
            return
        if self._motion_command_blocked(message):
            return
        decision = self._gate.evaluate(
            envelope,
            now_ros_ns=now_ros_ns,
            now_steady_ns=now_steady_ns,
        )
        if trace_enabled:
            remaining_ns = (
                None
                if decision.expires_at_steady_ns is None
                else decision.expires_at_steady_ns - now_steady_ns
            )
            self.get_logger().info(
                "command_timing decision "
                f"sequence={trace_sequence} kind={decision.kind.value} "
                f"detail={decision.detail!r} now_ros_ns={now_ros_ns} "
                f"now_steady_ns={now_steady_ns} "
                f"origin_age_ns={now_ros_ns - trace_source_ns} "
                f"remaining_ns={remaining_ns}"
            )
        if (
            allow_future_clock_wait
            and _future_command_can_wait_for_clock(
                decision=decision,
                envelope=envelope,
                gate=self._gate,
                now_ros_ns=now_ros_ns,
            )
        ):
            if self._defer_future_command(
                message=message,
                envelope=envelope,
                now_steady_ns=now_steady_ns,
            ):
                return
        validation: ValidationResult | None = None
        if decision.accepted:
            validation = validate_vehicle_command(
                VehicleCommandValues(
                    valid_fields=message.command.valid_fields,
                    longitudinal_mode=message.command.longitudinal_mode,
                    target_speed_mps=message.command.target_speed_mps,
                    target_acceleration_mps2=message.command.target_acceleration_mps2,
                    acceleration_limit_mps2=message.command.acceleration_limit_mps2,
                    deceleration_limit_mps2=message.command.deceleration_limit_mps2,
                    front_wheel_angle_rad=message.command.front_wheel_angle_rad,
                    front_wheel_angle_rate_limit_radps=message.command.front_wheel_angle_rate_limit_radps,
                    gear=message.command.gear,
                    stop_mode=message.command.stop_mode,
                ),
                self._limits,
                self._config,
            )
            if not validation.valid:
                decision = _decision_rejected(validation.domain, validation.code, validation.detail)
        if decision.accepted:
            if self._motion_command_blocked(message):
                return
            self._apply_command(message, decision)
            if trace_enabled:
                self.get_logger().info(
                    "command_timing applied "
                    f"sequence={trace_sequence} deadline_ns={self._command_deadline_ns}"
                )
            self._publish_ack(message, VehicleCommandAck.APPLIED, decision)
        else:
            ack_status = {
                DecisionKind.EXPIRED: VehicleCommandAck.EXPIRED,
                DecisionKind.SUPERSEDED: VehicleCommandAck.SUPERSEDED,
            }.get(decision.kind, VehicleCommandAck.REJECTED)
            self._publish_ack(message, ack_status, decision)

    def _motion_command_blocked(self, message: AuthorizedVehicleCommand) -> bool:
        """在应用命令前阻断 STOP 边界后的普通运动。

        STOPPING 是 fail-closed 停车状态，任何运动都必须等待新的
        session；READY 状态下则只拒绝与最近 STOP 相同的 execution lease。
        """

        if _vehicle_command_is_stop(message):
            return False
        execution_id = uuid_from_msg(message.execution_authorization_id)
        if self._backend_state == "STOPPING":
            self._publish_ack(
                message,
                VehicleCommandAck.SUPERSEDED,
                CommandDecision(
                    DecisionKind.SUPERSEDED,
                    "BACKEND",
                    3,
                    "motion command blocked while backend is in fail-closed STOPPING",
                ),
            )
            return True
        if (
            self._blocked_motion_execution_id != ZERO_UUID
            and execution_id == self._blocked_motion_execution_id
        ):
            self._publish_ack(
                message,
                VehicleCommandAck.SUPERSEDED,
                CommandDecision(
                    DecisionKind.SUPERSEDED,
                    "BACKEND",
                    3,
                    "motion command blocked after STOP until a new execution lease",
                ),
            )
            return True
        return False

    def _pending_command_blocks_incoming(
        self, message: AuthorizedVehicleCommand
    ) -> bool:
        """在未决命令存在时先守住 producer、sequence 和 STOP 优先级。

        等待槽中的命令尚未被 core gate 接受，因此不能仅依赖
        gate 的 replay 游标拦截跨 topic 乱序。已经执行零输出的待决
        STOP 必须压过后到的运动命令；对等待槽本身的取代则
        仍要求同一 producer boot 且 sequence 严格增长。
        """

        pending = self._deferred_future_command
        if pending is None:
            return False
        previous_context = pending.message.metadata.context
        incoming_context = message.metadata.context
        if uuid_from_msg(incoming_context.producer_boot_id) != uuid_from_msg(
            previous_context.producer_boot_id
        ):
            self._publish_ack(
                message,
                VehicleCommandAck.REJECTED,
                _decision_rejected(
                    "BACKEND",
                    1,
                    "producer changed while a future command is pending",
                ),
            )
            return True
        if int(incoming_context.sequence) <= int(previous_context.sequence):
            self._publish_ack(
                message,
                VehicleCommandAck.SUPERSEDED,
                CommandDecision(
                    DecisionKind.SUPERSEDED,
                    "TRANSPORT",
                    4,
                    "command sequence duplicated or regressed behind a future command",
                ),
            )
            return True
        if _vehicle_command_is_stop(pending.message) and not _vehicle_command_is_stop(
            message
        ):
            self._publish_ack(
                message,
                VehicleCommandAck.SUPERSEDED,
                CommandDecision(
                    DecisionKind.SUPERSEDED,
                    "BACKEND",
                    3,
                    "motion command blocked while a future STOP is pending",
                ),
            )
            return True
        return False

    def _defer_future_command(
        self,
        *,
        message: AuthorizedVehicleCommand,
        envelope: CommandEnvelope,
        now_steady_ns: int,
    ) -> bool:
        """登记一条因 /clock 乱序暂不能终态接受的命令。

        每个 backend 只允许一条待命令。相同 producer 的旧 sequence 不能
        覆盖新 sequence；producer boot 变化直接拒绝，避免在同一 session
        内借等待槽绕过重启身份约束。STOP 入槽时先立即输出零速，
        但不伪造 APPLIED ACK；本地仿真时钟追上后仍必须重新通过完整 gate。
        """

        if self._gate is None:
            return False
        if self._pending_command_blocks_incoming(message):
            return True
        previous = self._deferred_future_command
        if previous is not None:
            # 一条更高 sequence 的 future 命令取代等待槽时，旧命令也必须
            # 获得自己的终态 ACK。否则上游只能看到它从等待槽消失，无法将
            # command_id/origin_command_id 的命令闭环为已被新意图取代。
            self._publish_ack(
                previous.message,
                VehicleCommandAck.SUPERSEDED,
                CommandDecision(
                    DecisionKind.SUPERSEDED,
                    "TRANSPORT",
                    4,
                    "future command superseded by a newer pending sequence",
                ),
            )
        self._deferred_future_command = _DeferredAuthorizedVehicleCommand(
            message=copy.deepcopy(message),
            # paused 仿真恢复后不能执行一条长期滞留的预到达命令；这里不
            # 给予超过原始 valid_for 的等待时间。
            expires_at_steady_ns=now_steady_ns + min(
                envelope.valid_for_ns,
                self._gate.valid_for_cap_ns,
            ),
        )
        if _vehicle_command_is_stop(message):
            self._hold_deferred_stop(message, now_steady_ns)
        return True

    def _hold_deferred_stop(
        self, message: AuthorizedVehicleCommand, now_steady_ns: int
    ) -> None:
        """STOP 等待 source clock 时立即保持零输出，但不提前报告应用成功。"""

        self._publish_gazebo_command(0.0, 0.0)
        if _vehicle_command_is_protective_stop(message):
            execution_id = uuid_from_msg(message.execution_authorization_id)
            if execution_id != ZERO_UUID:
                self._blocked_motion_execution_id = execution_id
        self._speed_mps = 0.0
        self._acceleration_mps2 = 0.0
        self._front_wheel_angle_rad = 0.0
        self._gear = VehicleMotionCommand.GEAR_NEUTRAL
        self._motion_mode = VehicleState.MODE_AUTONOMOUS
        # 不在这里伪造“已停稳”；Gazebo 注册轮速源仍是停车确认依据。
        self._active_message = None
        self._command_deadline_ns = None
        self._status = (
            True,
            "COMMON",
            0,
            "zero output active while future STOP awaits local simulation clock",
        )
        self._backend_state = "STOPPING"
        self._last_safe_command_ns = now_steady_ns
        self._publish_state()

    def _expire_deferred_future_command(self, now_steady_ns: int) -> bool:
        """以原始 valid_for 的 steady 上限淘汰未等到 /clock 的命令。"""

        deferred = self._deferred_future_command
        if deferred is None or now_steady_ns < deferred.expires_at_steady_ns:
            return False
        self._deferred_future_command = None
        if _vehicle_command_is_stop(deferred.message):
            execution_id = uuid_from_msg(deferred.message.execution_authorization_id)
            if execution_id != ZERO_UUID:
                self._blocked_motion_execution_id = execution_id
            self._enter_stopping(
                "future STOP did not reach a current simulation clock before lease expiry"
            )
        self._publish_ack(
            deferred.message,
            VehicleCommandAck.EXPIRED,
            CommandDecision(
                DecisionKind.EXPIRED,
                "BACKEND",
                3,
                "future command did not reach a current simulation clock before lease expiry",
            ),
        )
        return True

    def _drain_deferred_future_command(
        self,
        *,
        now_ros_ns: int,
        now_steady_ns: int,
    ) -> None:
        """时钟追上后重新走完整 command gate，绝不直接应用缓存。"""

        if self._expire_deferred_future_command(now_steady_ns):
            return
        deferred = self._deferred_future_command
        if deferred is None:
            return
        generated_ros_ns = _duration_or_time_ns(
            deferred.message.freshness.generated_stamp
        )
        if now_ros_ns < generated_ros_ns:
            return
        self._deferred_future_command = None
        self._handle_command(
            deferred.message,
            now_ros_ns=now_ros_ns,
            now_steady_ns=now_steady_ns,
            allow_future_clock_wait=False,
        )

    def _apply_command(self, message: AuthorizedVehicleCommand, decision: CommandDecision) -> None:
        trace_start_steady_ns = _now_ns(self._steady_clock)
        deferred = self._deferred_future_command
        if deferred is not None:
            self._deferred_future_command = None
            self._publish_ack(
                deferred.message,
                VehicleCommandAck.SUPERSEDED,
                CommandDecision(
                    DecisionKind.SUPERSEDED,
                    "TRANSPORT",
                    4,
                    "future command superseded by a command admitted before its source clock",
                ),
            )
        command = message.command
        if _vehicle_command_is_protective_stop(message):
            execution_id = uuid_from_msg(message.execution_authorization_id)
            if execution_id != ZERO_UUID:
                self._blocked_motion_execution_id = execution_id
        elif self._motion_command_blocked(message):
            return
        intent = to_gazebo_ackermann_intent(
            longitudinal_mode=command.longitudinal_mode,
            target_speed_mps=command.target_speed_mps,
            front_wheel_angle_rad=command.front_wheel_angle_rad,
            valid_fields=command.valid_fields,
            gear=command.gear,
        )
        self._publish_gazebo_command(intent.linear_speed_mps, intent.front_wheel_angle_rad)
        if self._trace_command_timing:
            self.get_logger().info(
                "command_timing gazebo_publish_ns="
                f"{_now_ns(self._steady_clock) - trace_start_steady_ns}"
            )
        self._active_message = message
        self._command_deadline_ns = decision.expires_at_steady_ns
        self._last_accepted_id = uuid_from_msg(message.metadata.command_id)
        self._last_applied_id = self._last_accepted_id
        self._front_wheel_angle_rad = (
            command.front_wheel_angle_rad
            if command.valid_fields & VehicleMotionCommand.VALID_FRONT_WHEEL_ANGLE
            else 0.0
        )
        if command.longitudinal_mode == VehicleMotionCommand.LONGITUDINAL_STOP:
            self._speed_mps = 0.0
            self._acceleration_mps2 = 0.0
            self._stopped = True
            self._motion_mode = VehicleState.MODE_AUTONOMOUS
            self._backend_state = "READY"
        else:
            self._speed_mps = command.target_speed_mps
            self._acceleration_mps2 = 0.0
            self._stopped = command.target_speed_mps == 0.0
            self._motion_mode = VehicleState.MODE_AUTONOMOUS
            self._backend_state = "EXECUTING"
        if command.valid_fields & VehicleMotionCommand.VALID_GEAR:
            self._gear = command.gear
        self._status = (True, "COMMON", 0, "authorized command applied to minimal simulator")
        self._publish_state()
        if self._trace_command_timing:
            self.get_logger().info(
                "command_timing state_publish_total_ns="
                f"{_now_ns(self._steady_clock) - trace_start_steady_ns}"
            )

    def _tick_backend(self, now_steady_ns: int) -> None:
        # In Gazebo mode the wheel-joint stream is the registered raw sensor
        # source. Missing or stale samples are faults, never a fallback to
        # commanded speed or simulator world truth.
        if self._fault_latched:
            if self._last_safe_command_ns is None or now_steady_ns - self._last_safe_command_ns >= 20_000_000:
                self._publish_gazebo_command(0.0, 0.0)
                self._last_safe_command_ns = now_steady_ns
                self._publish_state()
            return
        self._expire_deferred_future_command(now_steady_ns)
        if self._gazebo_io_enabled and self._activated_steady_ns is not None:
            # 启动宽限覆盖从激活到宽限结束的整个窗口。Gazebo 插件可能先
            # 发出一帧再经历短暂调度抖动；这段时间不能误判为运行中传感器
            # 失效。宽限结束后才启用严格的 250 ms 轮速流看门狗。
            startup_reference_ns = self._activated_steady_ns
            if self._gazebo_start_paused:
                # paused 阶段物理插件不应产生 joint state。若编排器从未
                # 解暂停，clock_monitor 会独立保持 fail-closed；避免 backend
                # 在已声明的非运行期把这一状态错误锁存为传感器断流。
                if self._gazebo_simulation_started_steady_ns is None:
                    return
                startup_reference_ns = self._gazebo_simulation_started_steady_ns
            startup_age_ns = now_steady_ns - startup_reference_ns
            if startup_age_ns > self._gazebo_joint_state_startup_grace_ns:
                if self._last_odometry_receive_steady_ns is None:
                    self._latch_fault(
                        "gazebo_joint_states_timeout",
                        "Gazebo joint state source did not appear",
                    )
                    return
                if (
                    now_steady_ns - self._last_odometry_receive_steady_ns
                    > GAZEBO_WHEEL_STATE_MAX_AGE_NS
                ):
                    self._latch_fault(
                        "gazebo_joint_states_stale",
                        "Gazebo joint state source became stale",
                    )
                    return
        if self._command_deadline_ns is not None and now_steady_ns >= self._command_deadline_ns:
            message = self._active_message
            if self._trace_command_timing:
                active_sequence = (
                    None
                    if message is None
                    else int(message.metadata.context.sequence)
                )
                self.get_logger().info(
                    "command_timing expiry "
                    f"sequence={active_sequence} now_steady_ns={now_steady_ns} "
                    f"deadline_ns={self._command_deadline_ns} "
                    f"delta_ns={now_steady_ns - self._command_deadline_ns}"
                )
            expiry_action = vehicle_lease_expiry_action(
                longitudinal_mode=(
                    message.command.longitudinal_mode if message is not None else 0
                ),
                stopped_confirmed=self._stopped_confirmed_for_expiry(now_steady_ns),
            )
            if expiry_action is VehicleLeaseExpiryAction.RETIRE_CONFIRMED_STOP:
                self._retire_expired_stop()
            else:
                self._enter_stopping("authorized vehicle command expired")
            if message is not None:
                self._publish_ack(
                    message,
                    VehicleCommandAck.EXPIRED,
                    CommandDecision(DecisionKind.EXPIRED, "BACKEND", 3, "authorized command expired"),
                )
            self._publish_state()
        elif self._backend_state == "STOPPING":
            # Keep sending a deterministic zero command while the independent
            # external watchdog confirms that the actuator is safe.
            if self._last_safe_command_ns is None or now_steady_ns - self._last_safe_command_ns >= 20_000_000:
                self._publish_gazebo_command(0.0, 0.0)
                self._last_safe_command_ns = now_steady_ns
                self._publish_state()
        elif now_steady_ns - self._last_state_publish_ns >= STATE_PUBLISH_INTERVAL_NS:
            # 周期状态与 /clock 用户回调解耦。消费者使用 keep-last-1 最新
            # 快照 QoS，重复源时间不会形成旧帧队列；若 /clock 停止，源时间
            # 不再推进，50 ms freshness 仍会自然 fail-closed。
            self._publish_state()

    def _stopped_confirmed_for_expiry(self, now_steady_ns: int) -> bool:
        """只使用 backend 注册的状态源确认 STOP 已经实际收口。"""

        if not self._gazebo_io_enabled:
            return self._stopped
        if (
            self._latest_wheel_estimate is None
            or self._last_odometry_receive_steady_ns is None
        ):
            return False
        sample_age_ns = now_steady_ns - self._last_odometry_receive_steady_ns
        return bool(
            0 <= sample_age_ns <= GAZEBO_WHEEL_STATE_MAX_AGE_NS
            and math.isfinite(self._latest_wheel_estimate.speed_mps)
            and abs(self._latest_wheel_estimate.speed_mps)
            <= STOPPED_SPEED_EPSILON_MPS
        )

    def _retire_expired_stop(self) -> None:
        """退休已完成的 STOP 租约，同时维持零输出和健康 READY。"""

        self._publish_gazebo_command(0.0, 0.0)
        self._speed_mps = 0.0
        self._acceleration_mps2 = 0.0
        self._front_wheel_angle_rad = 0.0
        self._gear = VehicleMotionCommand.GEAR_NEUTRAL
        self._motion_mode = VehicleState.MODE_AUTONOMOUS
        self._stopped = True
        self._active_message = None
        self._command_deadline_ns = None
        self._status = (
            True,
            "COMMON",
            0,
            "expired stop lease retired after stopped confirmation",
        )
        self._backend_state = "READY"
        self._last_safe_command_ns = _now_ns(self._steady_clock)

    def _force_safe(self, reason: str) -> None:
        self._publish_gazebo_command(0.0, 0.0)
        self._speed_mps = 0.0
        self._acceleration_mps2 = 0.0
        self._front_wheel_angle_rad = 0.0
        self._gear = VehicleMotionCommand.GEAR_NEUTRAL
        self._motion_mode = VehicleState.MODE_FAULT if self._fault_latched else VehicleState.MODE_DISABLED
        self._stopped = True
        self._active_message = None
        self._command_deadline_ns = None
        self._deferred_future_command = None
        self._status = (False, "BACKEND", 5 if self._fault_latched else 3, reason)
        self._backend_state = "FAULT" if self._fault_latched else "DISABLED"
        self._last_safe_command_ns = _now_ns(self._steady_clock)
        if reason == "system channel session rotated" and not self._fault_latched:
            # channel 轮换是正常的安全停车边界，不是 backend 故障。恢复新
            # session 后保持零速 READY，等待新的授权命令即可重新执行。
            self._status = (
                True,
                "COMMON",
                0,
                "backend safe after system channel session rotation",
            )
            self._backend_state = "READY"
            self._blocked_motion_execution_id = ZERO_UUID

    def _latch_fault(self, fault_id: str, detail: str) -> None:
        """Latch a fault and continuously command the safe zero output."""
        if not self._fault_latched:
            self._fault_first_stamp_ns = self._source_ros_now_ns()
        self._fault_latched = True
        self._fault_id = fault_id
        self._fault_last_stamp_ns = self._source_ros_now_ns()
        self._publish_gazebo_command(0.0, 0.0)
        self._speed_mps = 0.0
        self._acceleration_mps2 = 0.0
        self._front_wheel_angle_rad = 0.0
        self._gear = VehicleMotionCommand.GEAR_NEUTRAL
        self._motion_mode = VehicleState.MODE_FAULT
        self._stopped = True
        self._active_message = None
        self._command_deadline_ns = None
        self._deferred_future_command = None
        self._status = (False, "BACKEND", 5, detail)
        self._backend_state = "FAULT"
        self._last_safe_command_ns = _now_ns(self._steady_clock)
        self._publish_state()

    def _enter_stopping(self, reason: str) -> None:
        """Move to the local stopping state without silently rearming motion."""
        self._publish_gazebo_command(0.0, 0.0)
        self._speed_mps = 0.0
        self._acceleration_mps2 = 0.0
        self._front_wheel_angle_rad = 0.0
        self._gear = VehicleMotionCommand.GEAR_NEUTRAL
        self._motion_mode = VehicleState.MODE_DISABLED
        self._stopped = True
        self._active_message = None
        self._command_deadline_ns = None
        self._deferred_future_command = None
        self._status = (False, "BACKEND", 3, reason)
        self._backend_state = "STOPPING"
        self._last_safe_command_ns = _now_ns(self._steady_clock)

    def _publish_gazebo_command(self, speed_mps: float, front_wheel_angle_rad: float) -> None:
        """Send the project command and, in Sim mode, its actuator conversion.

        The first message is intentionally retained for probes and the
        kinematic oracle.  Fortress receives only the second message, whose
        ``angular.z`` is yaw rate.  Both outputs are produced in this backend
        callback, so every normal expiry, STOP and fault path sends zero to
        both endpoints.
        """
        if (
            self._gazebo_command_publisher is None
            or not self._gazebo_command_publisher.is_activated
        ):
            return
        message = Twist()
        message.linear.x = float(speed_mps)
        message.angular.z = float(front_wheel_angle_rad)
        sim_message = None
        if (
            self._gazebo_engine == "sim"
            and self._gazebo_sim_command_publisher is not None
            and self._gazebo_sim_command_publisher.is_activated
        ):
            try:
                sim_intent = to_gazebo_sim_intent(
                    linear_speed_mps=float(speed_mps),
                    front_wheel_angle_rad=float(front_wheel_angle_rad),
                    wheelbase_m=self._wheel_odometry_integrator.wheelbase_m,
                )
                sim_message = Twist()
                sim_message.linear.x = sim_intent.linear_speed_mps
                sim_message.angular.z = sim_intent.yaw_rate_radps
            except ValueError as exc:
                # This is an internal adapter failure, not a reason to
                # manufacture a permissive command.  Keep the simulator at
                # a deterministic zero output and retain the diagnostic.
                self.get_logger().error(
                    f"Gazebo Sim command conversion rejected; sending STOP: {exc}"
                )
                message.linear.x = 0.0
                message.angular.z = 0.0
                sim_message = Twist()
        # 只登记最新 actuator 输出；实际 DDS 调用由独立 flush timer 在
        # backend 状态锁之外完成。新 STOP 会覆盖旧速度，避免慢速发布阻塞
        # 下一条授权命令，同时保持零输出的 fail-closed 顺序。
        with self._publish_lock:
            self._pending_gazebo_command = (message, sim_message)

    def _on_gazebo_joint_states(self, message: JointState) -> None:
        callback_start_ns = _now_ns(self._steady_clock)
        # 先做一次极短的活动快照读取。后续 joint-state 解析、字典构造、
        # 轮速积分和 Odometry 消息构造全部在 backend 状态锁之外执行，避免
        # 高频传感器回调挤压命令/TTL 临界路径。
        with self._backend_lock:
            active = self._active
            lock_acquired_ns = _now_ns(self._steady_clock)
        estimate = self._handle_gazebo_joint_states(message, active=active)
        if estimate is not None:
            # 只保留最新一帧；原始关节输入仍每帧参与积分和 freshness/
            # watchdog 判断。轮速样本同时是 vehicle/state 和
            # sensors/wheel/odometry 的注册来源，因此在同一回调里主动
            # 触发一次有界发布：独立 timer 在 Python/DDS 调度抖动时可能
            # 落后多个仿真步，导致安全监视器看到超过冻结 50 ms 的源年龄。
            # 这里使用样本自身的仿真时间戳，不预测未来时间，也不延长
            # TTL。实际 DDS I/O 由独立发布定时器完成，轮速回调不能因
            # 序列化或下游反压占住 executor，授权命令仍按原契约 fail-closed。
            with self._wheel_odometry_lock:
                self._pending_wheel_odometry = estimate
            with self._backend_lock:
                if self._active:
                    self._publish_state(now_ros_ns=estimate.stamp_ns)
            # 状态和轮速输出都已进入各自的有界队列；发布定时器会在
            # backend 状态锁之外送入 DDS，队列仍只保留最新状态。
        if self._trace_command_timing:
            duration_ns = _now_ns(self._steady_clock) - callback_start_ns
            if duration_ns > 5_000_000 or lock_acquired_ns - callback_start_ns > 5_000_000:
                self.get_logger().info(
                    "command_timing joint_callback "
                    f"lock_wait_ns={lock_acquired_ns - callback_start_ns} "
                    f"duration_ns={duration_ns}"
                )

    def _flush_wheel_odometry(self) -> None:
        """以有界频率发布最新轮速里程计，避免传感器回调承担 DDS 序列化。"""

        now_steady_ns = _now_ns(self._steady_clock)
        with self._wheel_odometry_lock:
            pending = self._pending_wheel_odometry
            last_publish_ns = self._last_wheel_odometry_publish_steady_ns
            if pending is None:
                return
            if (
                last_publish_ns is not None
                and now_steady_ns - last_publish_ns < WHEEL_ODOMETRY_PUBLISH_PERIOD_NS
            ):
                return
            self._pending_wheel_odometry = None
            self._last_wheel_odometry_publish_steady_ns = now_steady_ns
        publisher = self._wheel_odometry_publisher
        if publisher is None or not publisher.is_activated:
            return
        odometry = Odometry()
        odometry.header.stamp = time_to_msg(pending.stamp_ns)
        odometry.header.frame_id = "odom"
        odometry.child_frame_id = "base_link"
        odometry.pose.pose.position.x = pending.x_m
        odometry.pose.pose.position.y = pending.y_m
        odometry.pose.pose.orientation = _yaw_to_quaternion(pending.yaw_rad)
        odometry.twist.twist.linear.x = pending.speed_mps
        odometry.twist.twist.angular.z = pending.yaw_rate_radps
        odometry.pose.covariance[0] = 0.05
        odometry.pose.covariance[7] = 0.05
        odometry.pose.covariance[35] = 0.10
        odometry.twist.covariance[0] = 0.02
        odometry.twist.covariance[35] = 0.05
        with self._publisher_io_lock:
            if publisher.is_activated:
                publisher.publish(odometry)

    def _handle_gazebo_joint_states(
        self, message: JointState, *, active: bool | None = None
    ) -> WheelOdometryEstimate | None:
        """Derive local odometry from wheel joints, never from world pose."""
        if active is None:
            with self._backend_lock:
                active = self._active
        if not active:
            return None
        stamp_ns = int(message.header.stamp.sec) * 1_000_000_000 + int(message.header.stamp.nanosec)
        # Classic exposes each front wheel's steering and rolling axes as one
        # universal joint. Gazebo Sim exposes separate steering joints. The
        # selected layout is the only simulator-specific part of this input
        # boundary; the integrator below always consumes the same four values.
        layout = self._gazebo_joint_state_layout
        required = layout.required_names
        positions = dict(zip(message.name, message.position))
        velocities = dict(zip(message.name, message.velocity))
        if stamp_ns <= 0 or not required.issubset(positions) or not required.issubset(velocities):
            self.get_logger().warning("ignored Gazebo joint state with missing stamp or wheel joints")
            return None
        try:
            # 同一传感器流必须按消息顺序推进积分器，但该锁不与
            # _backend_lock 嵌套，避免回调之间形成跨锁等待。
            with self._joint_state_lock:
                estimate = self._wheel_odometry_integrator.update(
                    stamp_ns=stamp_ns,
                    rear_left_velocity_radps=float(
                        velocities[layout.rear_left_wheel_joint]
                    ),
                    rear_right_velocity_radps=float(
                        velocities[layout.rear_right_wheel_joint]
                    ),
                    front_left_angle_rad=float(
                        positions[layout.front_left_steering_joint]
                    ),
                    front_right_angle_rad=float(
                        positions[layout.front_right_steering_joint]
                    ),
                )
        except ValueError as exc:
            observed = {
                "rear_left_velocity": velocities.get(layout.rear_left_wheel_joint),
                "rear_right_velocity": velocities.get(layout.rear_right_wheel_joint),
                "front_left_angle": positions.get(layout.front_left_steering_joint),
                "front_right_angle": positions.get(layout.front_right_steering_joint),
            }
            invalid_fields = [
                name for name, value in observed.items()
                if value is None or not math.isfinite(float(value))
            ]
            self.get_logger().warning(
                "ignored invalid Gazebo joint state: "
                f"{exc}; invalid_fields={','.join(invalid_fields) or 'unknown'}",
            )
            return None
        if estimate.reset_detected:
            with self._backend_lock:
                if self._active:
                    self._latch_fault(
                        "wheel_odometry_clock_regression",
                        "Gazebo joint-state clock regressed",
                    )
            return None
        # 只把已完成的最新传感器估计提交到共享 backend 状态。这里不做
        # ROS 消息构造或 DDS 发布，临界区保持在微秒级。
        with self._backend_lock:
            if not self._active:
                return None
            self._latest_wheel_estimate = estimate
            self._measured_speed_mps = estimate.speed_mps
            self._measured_acceleration_mps2 = 0.0
            self._measured_front_wheel_angle_rad = estimate.steering_angle_rad
            self._last_odometry_source_stamp_ns = stamp_ns
            self._last_odometry_receive_steady_ns = _now_ns(self._steady_clock)
        return estimate

    def _publish_capabilities(self) -> None:
        if self._capability_publisher is None or not self._capability_publisher.is_activated:
            return
        message = VehicleCapabilities()
        self._fill_capability_metadata(message.metadata)
        message.wheelbase_m = 0.6
        message.control_frame = "base_link"
        message.footprint_version = "p1_sim_design_v1"
        from geometry_msgs.msg import Point32

        message.footprint_points = [
            Point32(x=0.75, y=0.45, z=0.0),
            Point32(x=0.75, y=-0.45, z=0.0),
            Point32(x=-0.75, y=-0.45, z=0.0),
            Point32(x=-0.75, y=0.45, z=0.0),
        ]
        message.min_forward_speed_mps = 0.0
        message.max_forward_speed_mps = self._config.max_forward_speed_mps
        message.min_reverse_speed_mps = -self._config.max_reverse_speed_mps
        message.max_reverse_speed_mps = 0.0
        message.min_acceleration_mps2 = -self._config.max_deceleration_mps2
        message.max_acceleration_mps2 = self._config.max_acceleration_mps2
        message.max_deceleration_mps2 = self._config.max_deceleration_mps2
        message.min_front_wheel_angle_rad = -self._config.max_front_wheel_angle_rad
        message.max_front_wheel_angle_rad = self._config.max_front_wheel_angle_rad
        message.max_front_wheel_angle_rate_radps = self._config.max_front_wheel_angle_rate_radps
        message.supported_gears = list(self._config.supported_gears)
        message.supported_stop_modes = list(self._config.supported_stop_modes)
        message.capabilities = [
            CapabilityRef(
                capability_name="ackermann_command_contract",
                evidence_level=CapabilityRef.DESIGN_ONLY,
                available=True,
            ),
            CapabilityRef(
                capability_name="p1_minimal_executor",
                evidence_level=CapabilityRef.VERIFIED,
                available=True,
            ),
        ]
        for capability in message.capabilities:
            set_result(capability.status, success=True, domain="COMMON", code=0, detail="capability declared")
        set_result(message.status, success=True, domain="COMMON", code=0, detail="P1 simulated vehicle capabilities")
        self._queue_capability_message(message)

    def _fill_capability_metadata(self, target: CapabilityMetadata) -> None:
        # Capabilities are a separate state stream. Give their context a real
        # sequence instead of publishing the zero value used before the first
        # state sample.
        self._state_sequence += 1
        epoch = self._system_session or SessionEpoch(ZERO_UUID, ZERO_UUID)
        set_context(
            target.context,
            run_id=epoch.run_id,
            producer_boot_id=self._producer_boot_id,
            channel_session_id=epoch.channel_session_id,
            sequence=self._state_sequence,
            source=self.get_name(),
        )
        target.backend_instance_id = uuid_to_msg(self._backend_instance_id)
        target.backend_session_id = uuid_to_msg(self._backend_session_id)
        target.interface_version.major = 1
        target.interface_version.minor = 0
        target.interface_version.patch = 0
        target.config_hash = self.profile.config_hash if self.profile else ""
        target.revision = 1

    def _publish_state(self, *, now_ros_ns: int | None = None) -> None:
        """只在状态锁内捕获快照，消息构造和 DDS I/O 放到发布线程。

        调用方通常持有 ``_backend_lock``。这里不能创建 ROS 消息或执行
        UUID/状态字段的大量转换，否则线程被调度挂起时会把命令租约一起
        锁住。快照本身是不可变的，发布线程拿到后不会观察到半更新状态。
        """

        if self._state_publisher is None or not self._state_publisher.is_activated:
            return
        if now_ros_ns is None:
            # vehicle/state 的源时间仍来自 backend 明确收到的 /clock；不
            # 回退或预测时间，因此原有 50 ms source-age 契约保持不变。
            now_ros_ns = self._source_ros_now_ns()
        now_steady_ns = _now_ns(self._steady_clock)
        epoch = self._system_session or SessionEpoch(ZERO_UUID, ZERO_UUID)
        self._state_sequence += 1
        sensor_ready = (
            not self._gazebo_io_enabled or self._latest_wheel_estimate is not None
        )
        faults: tuple[_VehicleFaultSnapshot, ...] = ()
        if self._fault_latched:
            faults = (
                _VehicleFaultSnapshot(
                    fault_id=str(self._fault_id),
                    first_stamp_ns=int(self._fault_first_stamp_ns),
                    last_stamp_ns=int(self._fault_last_stamp_ns),
                ),
            )
        success, domain, code, detail = self._status
        snapshot = _VehicleStateSnapshot(
            stamp_ns=int(now_ros_ns),
            context_sequence=int(self._state_sequence),
            run_id=epoch.run_id,
            channel_session_id=epoch.channel_session_id,
            producer_boot_id=self._producer_boot_id,
            backend_instance_id=self._backend_instance_id,
            backend_session_id=self._backend_session_id,
            speed_mps=float(self._measured_speed_mps),
            acceleration_mps2=float(self._measured_acceleration_mps2),
            front_wheel_angle_rad=float(self._measured_front_wheel_angle_rad),
            gear=int(self._gear),
            motion_mode=int(self._motion_mode),
            stopped=bool(self._stopped),
            drive_available=bool(
                self._active
                and self._system_session is not None
                and sensor_ready
                and not self._fault_latched
            ),
            last_accepted_id=self._last_accepted_id,
            last_applied_id=self._last_applied_id,
            odometry_source=(
                "gazebo_wheel_odometry"
                if self._last_odometry_source_stamp_ns > 0
                else "no_wheel_odometry_observed"
            ),
            data_age_ns=(
                max(0, int(now_ros_ns) - int(self._last_odometry_source_stamp_ns))
                if self._last_odometry_source_stamp_ns > 0
                else 0
            ),
            faults=faults,
            status_success=bool(success),
            status_domain=str(domain),
            status_code=int(code),
            status_detail=str(detail),
        )
        self._last_state_publish_ns = now_steady_ns
        with self._publish_lock:
            self._pending_vehicle_state_snapshots.clear()
            self._pending_vehicle_state_snapshots.append(snapshot)

    @staticmethod
    def _vehicle_state_message_from_snapshot(
        snapshot: _VehicleStateSnapshot,
    ) -> VehicleState:
        """将不可变 backend 快照转换为 ROS 消息；此函数不访问共享状态。"""

        message = VehicleState()
        message.header.stamp = time_to_msg(snapshot.stamp_ns)
        message.header.frame_id = "base_link"
        set_context(
            message.context,
            run_id=snapshot.run_id,
            producer_boot_id=snapshot.producer_boot_id,
            channel_session_id=snapshot.channel_session_id,
            sequence=snapshot.context_sequence,
            source="sim_vehicle_backend",
        )
        set_freshness(
            message.freshness,
            stamp_ns=snapshot.stamp_ns,
            max_age_ms=50,
            valid_for_ms=100,
            sim_time=True,
        )
        message.backend_instance_id = uuid_to_msg(snapshot.backend_instance_id)
        message.backend_session_id = uuid_to_msg(snapshot.backend_session_id)
        message.speed_mps = snapshot.speed_mps
        message.acceleration_mps2 = snapshot.acceleration_mps2
        message.front_wheel_angle_rad = snapshot.front_wheel_angle_rad
        message.gear = snapshot.gear
        message.motion_mode = snapshot.motion_mode
        message.stopped = snapshot.stopped
        message.drive_available = snapshot.drive_available
        message.steering_available = snapshot.drive_available
        message.brake_available = snapshot.drive_available
        message.has_last_accepted_command_id = _nonzero(snapshot.last_accepted_id)
        message.last_accepted_command_id = uuid_to_msg(snapshot.last_accepted_id)
        message.has_last_applied_command_id = _nonzero(snapshot.last_applied_id)
        message.last_applied_command_id = uuid_to_msg(snapshot.last_applied_id)
        message.odometry_source = snapshot.odometry_source
        message.data_age = Duration(
            sec=snapshot.data_age_ns // 1_000_000_000,
            nanosec=snapshot.data_age_ns % 1_000_000_000,
        )
        message.faults = []
        for fault_snapshot in snapshot.faults:
            fault = FaultState()
            fault.fault_id = fault_snapshot.fault_id
            fault.code.domain = "BACKEND"
            fault.code.code = 5
            fault.code.severity = 3
            fault.code.retryable = False
            fault.code.recovery_policy = 4
            fault.first_observed_stamp = time_to_msg(fault_snapshot.first_stamp_ns)
            fault.last_observed_stamp = time_to_msg(fault_snapshot.last_stamp_ns)
            fault.active = True
            fault.latched = True
            fault.reset_required = True
            message.faults.append(fault)
        set_result(
            message.status,
            success=snapshot.status_success,
            domain=snapshot.status_domain,
            code=snapshot.status_code,
            detail=snapshot.status_detail,
        )
        return message

    def _publish_ack(
        self,
        command: AuthorizedVehicleCommand,
        ack_status: int,
        decision: CommandDecision,
    ) -> None:
        if self._ack_publisher is None or not self._ack_publisher.is_activated:
            return
        message = VehicleCommandAck()
        self._next_ack_context(message.context)
        message.stamp = time_to_msg(self._state_source_stamp_ns())
        message.command_id = uuid_to_msg(uuid_from_msg(command.metadata.command_id))
        message.origin_command_id = uuid_to_msg(uuid_from_msg(command.origin_command_id))
        message.backend_session_id = uuid_to_msg(self._backend_session_id)
        message.ack_status = ack_status
        message.vehicle_state_sequence = self._state_sequence
        set_result(
            message.status,
            success=decision.kind is DecisionKind.ACCEPTED,
            domain=decision.domain,
            code=decision.code,
            detail=decision.detail,
        )
        # ACK 不能像状态/actuator 一样合并；每条 command_id 都必须有自己
        # 的终态回执。队列只保存已经完成构造的消息，DDS 发布移出状态锁。
        with self._publish_lock:
            self._pending_ack_messages.append(message)


class SimWorkBackend(BackendLifecycleNode):
    """Minimal cleaning-device contract executor with no cleaning verifier."""

    def __init__(self) -> None:
        super().__init__("sim_work_backend")
        self._command_subscription = None
        self._state_publisher = None
        self._ack_publisher = None
        self._capability_publisher = None
        self._gate: BackendCommandGate | None = None
        self._config = WorkValidationConfig(
            device_id="sim_cleaner",
            supported_modes=(0,),
            supported_command_fields=0,
            max_brush_intensity=1.0,
            max_suction_intensity=0.0,
            max_spray_intensity=0.0,
        )
        self._enabled = False
        self._mode = 0
        self._brush_intensity = 0.0
        self._suction_intensity = 0.0
        self._spray_intensity = 0.0
        self._last_accepted_id = ZERO_UUID
        self._last_applied_id = ZERO_UUID
        self._active_message: AuthorizedCleaningCommand | None = None
        self._command_deadline_ns: int | None = None
        self._status = (True, "COMMON", 0, "backend disabled")
        self._last_state_publish_ns = 0

    def _configure_backend(self) -> None:
        # Importing the generated command constants here keeps the declaration
        # next to the actual device capability manifest.
        from dg202604_interfaces.msg import CleaningCommand

        self._config = WorkValidationConfig(
            device_id="sim_cleaner",
            supported_modes=(CleaningCommand.MODE_OFF, CleaningCommand.MODE_SWEEP),
            supported_command_fields=(
                CleaningCommand.VALID_ENABLE
                | CleaningCommand.VALID_MODE
                | CleaningCommand.VALID_BRUSH_INTENSITY
                | CleaningCommand.VALID_STOP_ON_CAPACITY_FULL
            ),
            max_brush_intensity=1.0,
            max_suction_intensity=0.0,
            max_spray_intensity=0.0,
        )
        self._state_publisher = self.create_lifecycle_publisher(
            WorkDeviceState,
            "work/state",
            _topic_qos(depth=5),
        )
        self._ack_publisher = self.create_lifecycle_publisher(
            WorkCommandAck,
            "work/command_ack",
            _topic_qos(depth=20),
        )
        self._capability_publisher = self.create_lifecycle_publisher(
            WorkDeviceCapabilities,
            "work/capabilities",
            _topic_qos(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL),
        )
        self._command_subscription = self.create_subscription(
            AuthorizedCleaningCommand,
            "work/cleaning_command_authorized",
            self._on_command,
            _topic_qos(depth=1, deadline_ms=150, lifespan_ms=100),
            callback_group=self._command_callback_group,
        )
        self._gate = BackendCommandGate(
            backend_session_id=uuid.uuid4(),
            expected_source="work_safety_interlock",
            max_origin_age_ns=200_000_000,
            valid_for_cap_ns=200_000_000,
        )

    def _activate_backend(self) -> None:
        self._gate = BackendCommandGate(
            backend_session_id=self._backend_session_id,
            expected_source="work_safety_interlock",
            max_origin_age_ns=200_000_000,
            valid_for_cap_ns=200_000_000,
        )
        if self._system_session is not None:
            self._gate.bind_session(self._system_session)
        self._enabled = False
        self._mode = 0
        self._brush_intensity = 0.0
        self._suction_intensity = 0.0
        self._spray_intensity = 0.0
        self._active_message = None
        self._command_deadline_ns = None
        self._status = (True, "COMMON", 0, "backend active; waiting for authorized command")

    def _deactivate_backend(self) -> None:
        self._unbind_command_gate()
        self._active_message = None
        self._command_deadline_ns = None

    def _cleanup_backend(self) -> None:
        with self._publish_lock:
            for item in (self._command_subscription, self._state_publisher, self._ack_publisher, self._capability_publisher):
                if item is not None:
                    try:
                        if hasattr(item, "destroy"):
                            item.destroy()
                    except Exception:  # noqa: BLE001
                        pass
            self._command_subscription = None
            self._state_publisher = None
            self._ack_publisher = None
            self._capability_publisher = None
        self._gate = None

    def _bind_command_gate(self, epoch: SessionEpoch) -> None:
        if self._gate is not None:
            self._gate.bind_session(epoch)

    def _unbind_command_gate(self) -> None:
        if self._gate is not None:
            self._gate.unbind_session()

    def _on_command(self, message: AuthorizedCleaningCommand) -> None:
        with self._backend_lock:
            self._handle_command(message)

    def _handle_command(self, message: AuthorizedCleaningCommand) -> None:
        """在 backend 状态锁内校验并应用一条正式授权作业命令。"""

        if not self._active or self._gate is None:
            return
        command_id = uuid_from_msg(message.metadata.command_id)
        origin_id = uuid_from_msg(message.origin_command_id)
        envelope = _command_envelope(
            metadata=message.metadata,
            freshness=message.freshness,
            target_backend_session_id=uuid_from_msg(message.target_backend_session_id),
            extra_ids=(
                command_id,
                origin_id,
                uuid_from_msg(message.execution_authorization_id),
                uuid_from_msg(message.safety_permit_id),
                uuid_from_msg(message.readiness_lease_id),
            ),
        )
        envelope = _with_authorization(envelope, message.authorization_status)
        decision = self._gate.evaluate(
            envelope,
            now_ros_ns=self._source_ros_now_ns(),
            now_steady_ns=_now_ns(self._steady_clock),
        )
        if decision.accepted:
            from dg202604_interfaces.msg import CleaningCommand

            validation = validate_work_command(
                WorkCommandValues(
                    valid_fields=message.command.valid_fields,
                    device_id=message.command.device_id,
                    enable=message.command.enable,
                    mode=message.command.mode,
                    brush_intensity=message.command.brush_intensity,
                    suction_intensity=message.command.suction_intensity,
                    spray_intensity=message.command.spray_intensity,
                    stop_on_capacity_full=message.command.stop_on_capacity_full,
                    required_interlock_revision=message.command.required_interlock_revision,
                ),
                WorkLimitValues(
                    decision=message.applied_limits.decision,
                    work_enable=message.applied_limits.work_enable,
                    allowed_modes_mask=message.applied_limits.allowed_modes_mask,
                    max_brush_intensity=message.applied_limits.max_brush_intensity,
                    max_suction_intensity=message.applied_limits.max_suction_intensity,
                    max_spray_intensity=message.applied_limits.max_spray_intensity,
                    stop_on_capacity_full=message.applied_limits.stop_on_capacity_full,
                    limit_revision=message.applied_limits.limit_revision,
                ),
                self._config,
            )
            if not validation.valid:
                decision = _decision_rejected(validation.domain, validation.code, validation.detail)
        if decision.accepted:
            self._apply_command(message, decision)
            self._publish_ack(message, WorkCommandAck.APPLIED, decision)
        else:
            ack_status = {
                DecisionKind.EXPIRED: WorkCommandAck.EXPIRED,
                DecisionKind.SUPERSEDED: WorkCommandAck.SUPERSEDED,
            }.get(decision.kind, WorkCommandAck.REJECTED)
            self._publish_ack(message, ack_status, decision)

    def _apply_command(self, message: AuthorizedCleaningCommand, decision: CommandDecision) -> None:
        command = message.command
        self._active_message = message
        self._command_deadline_ns = decision.expires_at_steady_ns
        self._last_accepted_id = uuid_from_msg(message.metadata.command_id)
        self._last_applied_id = self._last_accepted_id
        self._enabled = bool(command.enable)
        self._mode = command.mode
        self._brush_intensity = command.brush_intensity if command.valid_fields & 4 else 0.0
        self._suction_intensity = command.suction_intensity if command.valid_fields & 8 else 0.0
        self._spray_intensity = command.spray_intensity if command.valid_fields & 16 else 0.0
        self._status = (True, "COMMON", 0, "authorized command applied to minimal work simulator")
        self._publish_state()

    def _tick_backend(self, now_steady_ns: int) -> None:
        if self._command_deadline_ns is not None and now_steady_ns >= self._command_deadline_ns:
            message = self._active_message
            self._force_safe("authorized cleaning command expired")
            if message is not None:
                self._publish_ack(
                    message,
                    WorkCommandAck.EXPIRED,
                    CommandDecision(DecisionKind.EXPIRED, "BACKEND", 3, "authorized command expired"),
                )
            self._publish_state()
        elif now_steady_ns - self._last_state_publish_ns >= 50_000_000:
            # work/state 自身声明的 max_transport_age 仍是 100 ms；以 50 ms
            # 发布为该源年龄契约留出调度余量，避免恰好在 100 ms 边界被安全
            # 监视器判为 stale。这里提高证据采样频率，不延长任何有效期。
            self._publish_state()

    def _force_safe(self, reason: str) -> None:
        self._enabled = False
        self._mode = 0
        self._brush_intensity = 0.0
        self._suction_intensity = 0.0
        self._spray_intensity = 0.0
        self._active_message = None
        self._command_deadline_ns = None
        self._status = (False, "BACKEND", 3, reason)
        if reason == "system channel session rotated":
            # 与车辆 backend 保持一致：正常 channel 轮换只表示停车，
            # 不应把清扫装置永久标记为健康故障。
            self._status = (
                True,
                "COMMON",
                0,
                "work backend safe after system channel session rotation",
            )

    def _publish_capabilities(self) -> None:
        if self._capability_publisher is None or not self._capability_publisher.is_activated:
            return
        from dg202604_interfaces.msg import CleaningCommand

        message = WorkDeviceCapabilities()
        self._fill_capability_metadata(message.metadata)
        message.device_id = self._config.device_id
        message.device_type = "sim_cleaning_device_contract"
        message.supported_modes = list(self._config.supported_modes)
        message.supported_command_fields = self._config.supported_command_fields
        message.min_brush_intensity = 0.0
        message.max_brush_intensity = self._config.max_brush_intensity
        message.min_suction_intensity = 0.0
        message.max_suction_intensity = self._config.max_suction_intensity
        message.min_spray_intensity = 0.0
        message.max_spray_intensity = self._config.max_spray_intensity
        message.nominal_swath_width_m = 0.6
        message.cleaning_footprint_points = []
        message.capacity_feedback_supported = False
        message.nominal_capacity_m3 = 0.04
        message.config_version = "p1_sim_cleaner_v1"
        message.calibration_version = "design_only"
        message.min_watchdog_timeout = Duration(sec=0, nanosec=300_000_000)
        message.max_watchdog_timeout = Duration(sec=2, nanosec=0)
        message.capabilities = [
            CapabilityRef(
                capability_name="cleaning_contract",
                evidence_level=CapabilityRef.DESIGN_ONLY,
                available=True,
            ),
            CapabilityRef(
                capability_name="p1_minimal_sweep_executor",
                evidence_level=CapabilityRef.VERIFIED,
                available=True,
            ),
        ]
        for capability in message.capabilities:
            set_result(capability.status, success=True, domain="COMMON", code=0, detail="capability declared")
        set_result(message.status, success=True, domain="COMMON", code=0, detail="P1 simulated work capabilities")
        self._queue_capability_message(message)

    def _fill_capability_metadata(self, target: CapabilityMetadata) -> None:
        self._state_sequence += 1
        epoch = self._system_session or SessionEpoch(ZERO_UUID, ZERO_UUID)
        set_context(
            target.context,
            run_id=epoch.run_id,
            producer_boot_id=self._producer_boot_id,
            channel_session_id=epoch.channel_session_id,
            sequence=self._state_sequence,
            source=self.get_name(),
        )
        target.backend_instance_id = uuid_to_msg(self._backend_instance_id)
        target.backend_session_id = uuid_to_msg(self._backend_session_id)
        target.interface_version.major = 1
        target.interface_version.minor = 0
        target.interface_version.patch = 0
        target.config_hash = self.profile.config_hash if self.profile else ""
        target.revision = 1

    def _publish_state(self) -> None:
        if self._state_publisher is None or not self._state_publisher.is_activated:
            return
        now_ros_ns = self._state_source_stamp_ns()
        now_steady_ns = _now_ns(self._steady_clock)
        message = WorkDeviceState()
        message.header.stamp = time_to_msg(now_ros_ns)
        message.header.frame_id = "base_link"
        self._next_context(message.context)
        set_freshness(message.freshness, stamp_ns=now_ros_ns, max_age_ms=100, valid_for_ms=300, sim_time=True)
        message.backend_instance_id = uuid_to_msg(self._backend_instance_id)
        message.backend_session_id = uuid_to_msg(self._backend_session_id)
        message.device_id = self._config.device_id
        message.enabled = self._enabled
        message.mode = self._mode
        # State validity follows the device capability manifest; unsupported
        # suction/spray fields are not advertised merely because the wire type
        # has room for them.
        message.valid_fields = self._config.supported_command_fields
        message.actual_brush_intensity = self._brush_intensity
        message.actual_suction_intensity = self._suction_intensity
        message.actual_spray_intensity = self._spray_intensity
        message.has_last_accepted_command_id = _nonzero(self._last_accepted_id)
        message.last_accepted_command_id = uuid_to_msg(self._last_accepted_id)
        message.has_last_applied_command_id = _nonzero(self._last_applied_id)
        message.last_applied_command_id = uuid_to_msg(self._last_applied_id)
        message.capacity_valid = False
        message.capacity_m3 = 0.04
        message.fill_m3 = 0.0
        message.fill_fraction = 0.0
        message.capacity_full = False
        message.capacity_threshold_source = "not_modeled_p1"
        message.health = WorkDeviceState.HEALTH_OK if self._status[0] else WorkDeviceState.HEALTH_FAULT
        message.faults = []
        success, domain, code, detail = self._status
        set_result(message.status, success=success, domain=domain, code=code, detail=detail)
        self._last_state_publish_ns = now_steady_ns
        self._queue_state_message(message)

    def _publish_ack(
        self,
        command: AuthorizedCleaningCommand,
        ack_status: int,
        decision: CommandDecision,
    ) -> None:
        if self._ack_publisher is None or not self._ack_publisher.is_activated:
            return
        message = WorkCommandAck()
        self._next_ack_context(message.context)
        message.stamp = time_to_msg(self._state_source_stamp_ns())
        message.command_id = uuid_to_msg(uuid_from_msg(command.metadata.command_id))
        message.origin_command_id = uuid_to_msg(uuid_from_msg(command.origin_command_id))
        message.backend_session_id = uuid_to_msg(self._backend_session_id)
        message.ack_status = ack_status
        message.work_state_sequence = self._state_sequence
        set_result(
            message.status,
            success=decision.kind is DecisionKind.ACCEPTED,
            domain=decision.domain,
            code=decision.code,
            detail=decision.detail,
        )
        self._ack_publisher.publish(message)


def _spin_backend(node: BackendLifecycleNode) -> None:
    """使用多线程执行器承载独立的 lifecycle、时钟、传感器和发布回调组。

    backend 状态由 ``_backend_lock`` 串行化，DDS 发布在独立队列中进行；
    多线程只负责让初始化和高频输入彼此不阻塞，不能绕过任何安全校验。
    """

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


def main_vehicle(args=None) -> None:
    rclpy.init(args=args)
    _spin_backend(SimVehicleBackend())


def main_work(args=None) -> None:
    rclpy.init(args=args)
    _spin_backend(SimWorkBackend())
