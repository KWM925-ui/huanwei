"""Independent P1 safety evidence monitor.

The monitor has one narrow job: turn independently received state streams into
an expiring ``SafetyPermit`` and a display-only ``SafetyState``.  It does not
select commands, own mission state, or write a vehicle/work backend.  Missing
or stale evidence is deliberately treated as a denial.
"""

from __future__ import annotations

import threading
import uuid

import rclpy
from dg202604_interfaces.msg import (
    ClockStatus,
    FaultState,
    HazardArray,
    LocalizationState,
    ObstacleTrackArray,
    ResultStatus,
    SafetyPermit,
    SafetyState,
    TransportSessionState,
    VehicleState,
    WorkDeviceState,
)
from dg202604_interfaces.srv import ResetSafety
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn
from rosgraph_msgs.msg import Clock as ClockMessage
from std_msgs.msg import Bool, UInt64

from ..core.backend import MotionLimitValues, SessionEpoch, WorkLimitValues
from ..core.identity_clock import ZERO_UUID
from ..core.safety import (
    PERMIT_ALLOW,
    PERMIT_DENY,
    LatchedFaultValues,
    ResetConditions,
    ResetRequestValues,
    SafetyInputs,
    SafetyLatchRegistry,
    SafetyPermitValues,
    SafetyDecision,
    evaluate_safety,
)
from .common import (
    duration_to_ns,
    clock_qos,
    freshness_time_quality_valid,
    set_context,
    set_freshness,
    set_result,
    stream_qos,
    time_from_msg,
    time_to_msg,
    uuid_from_msg,
    uuid_to_msg,
    lease_qos,
)
from .p1_03_base import P103LifecycleNode
from .safety_ros import (
    CLOCK_STATUS_QOS,
    HAZARD_STATE_LATEST_QOS,
    LOCALIZATION_STATE_LATEST_QOS,
    OBSTACLE_STATE_LATEST_QOS,
    SAFETY_PERMIT_QOS,
    TRANSPORT_SESSION_QOS,
    VEHICLE_STATE_LATEST_QOS,
    WORK_STATE_LATEST_QOS,
    ReceivedMessage,
    capture,
    healthy_vehicle_state_can_wait_for_clock,
)


class SafetyMonitorNode(P103LifecycleNode):
    """Publish a short safety lease from independent state evidence."""

    def __init__(self) -> None:
        super().__init__("safety_monitor")
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        # 多路状态流、看门狗心跳和 20 ms 评估定时器必须可以被 executor
        # 公平调度。RLock 保证一次评估看到原子证据集合，session 清理、锁存
        # 和 reset 不能与输入回调交错；它不缓存或延长任何消息的新鲜度。
        self._state_lock = threading.RLock()
        # 所有证据输入共享一个互斥组。每个回调都要取得同一把
        # ``_state_lock``；若使用可重入组，多个高频 DDS 回调可能同时占满
        # executor 工作线程并在锁上排队，反而让 lifecycle 服务和评估 timer
        # 长时间得不到调度。输入串行化不改变新鲜度或 fail-closed 语义，
        # timer/service 仍由各自独立组公平执行。
        self._input_callback_group = MutuallyExclusiveCallbackGroup()
        self._tick_callback_group = MutuallyExclusiveCallbackGroup()
        self._publish_callback_group = MutuallyExclusiveCallbackGroup()
        # 原始 /clock 只用于记录已经收到的权威仿真时间。安全评估仍由
        # steady timer 驱动，避免把每个物理步都放大成 permit 发布。
        self._clock_callback_group = MutuallyExclusiveCallbackGroup()
        self._service_callback_group = MutuallyExclusiveCallbackGroup()
        self._publisher = None
        self._state_publisher = None
        self._service = None
        self._timer = None
        self._publish_timer = None
        # 安全评估只在 state_lock 内构造不可变消息；DDS 发布在锁外完成。
        # 生命周期清理使用同一把 I/O 锁，避免发布器销毁与发布并发。
        self._publisher_io_lock = threading.Lock()
        self._publish_lock = threading.Lock()
        self._pending_outputs = None
        # 领域订阅不能复用 rclpy.Node 的内部 ``_subscriptions`` 列表。
        # Node 依靠该列表把 DDS 实体交给 executor 调度。
        self._domain_subscriptions = []
        self._evidence: dict[str, ReceivedMessage] = {}
        # vehicle/state 与 /clock 分属不同 DDS topic。只允许一条健康、
        # 当前 session/backend 身份匹配的未来帧等待本地时钟追上；等待期间
        # 正式证据仍是上一帧或缺失，steady receipt age 与源 TTL 均不延长。
        self._future_healthy_vehicle_state: ReceivedMessage | None = None
        self._watchdog_trips = {"vehicle": 0, "work": 0}
        # 这两个布尔值表示“执行器当前是否动作”，不是“看门狗是否健康”。
        # 车辆停止或清扫机构关闭时它们自然为 False，不能因此拒绝安全许可。
        self._vehicle_executor_active: bool | None = None
        self._work_executor_enabled: bool | None = None
        # P1 看门狗话题使用 std_msgs，没有生产者时间戳；用本地接收时间
        # 限制心跳有效期，再结合 trip 计数判断看门狗是否已经跳闸。
        self._watchdog_received_steady_ns: dict[str, int | None] = {
            "vehicle": None,
            "work": None,
            "vehicle_trips": None,
            "work_trips": None,
        }
        self._sequence = 0
        self._lease_id = uuid.uuid4()
        self._registry = SafetyLatchRegistry(
            ("authorized_operator_gateway", "maintenance_gateway")
        )
        self._physical_estop_known = False
        self._physical_estop_active = False
        self.declare_parameter("physical_estop_known", False)
        self.declare_parameter("physical_estop_active", False)
        # P1 uses the same conservative limits as the minimal simulator.  A
        # real backend later supplies measured capabilities, but it cannot
        # widen this monitor's safety decision implicitly.
        self._motion_limits = MotionLimitValues(63, 1.0, 0.5, 0.8, 1.5, 0.65, 1.0)
        self._work_limits = WorkLimitValues(
            2,
            True,
            (1 << 0) | (1 << 1),
            1.0,
            0.0,
            0.0,
            True,
            1,
        )
        self._last_state: SafetyState | None = None
        self._last_decision = SafetyDecision(False, "SAFETY", 6, "safety monitor not active")
        self._last_permit = SafetyPermitValues(
            PERMIT_DENY, self._motion_limits, self._work_limits, ()
        )
        # 仅在运行期首次从 ALLOW 转为 DENY 时记录一帧证据。
        # 启动阶段缺少证据的正常 DENY 不记录，避免掩盖真正的运行期抖动。
        self._has_published_allow = False
        self._runtime_denial_diagnostic_keys: set[tuple[str, int, str]] = set()
        self._runtime_denial_diagnostic_failed = False
        self._latest_sim_clock_ns = 0
        # /clock 与 steady timer 属于不同 callback group。记录最近一次由
        # clock 触发的评估，避免 timer 调度空洞让 permit 源时间跨过 75 ms。
        # 评估仍走同一个 _tick_locked，频率上限只是调度补偿，不延长租约。
        self._last_clock_evaluation_steady_ns = 0

    def _configure_component(self) -> None:
        self._publisher = self.create_lifecycle_publisher(
            SafetyPermit, "safety/permit", SAFETY_PERMIT_QOS
        )
        self._state_publisher = self.create_lifecycle_publisher(
            SafetyState, "safety/state", stream_qos(depth=1)
        )
        self._service = self.create_service(
            ResetSafety,
            "safety/reset",
            self._on_reset,
            callback_group=self._service_callback_group,
        )
        self._domain_subscriptions = [
            self.create_subscription(
                ClockMessage,
                "/clock",
                self._on_sim_clock,
                clock_qos(),
                callback_group=self._clock_callback_group,
            ),
            self.create_subscription(
                TransportSessionState, "transport/session_state", self._on_session_input,
                TRANSPORT_SESSION_QOS,
                callback_group=self._input_callback_group,
            ),
            self.create_subscription(
                ClockStatus,
                "system/clock_status",
                self._on_clock,
                CLOCK_STATUS_QOS,
                callback_group=self._input_callback_group,
            ),
            self.create_subscription(
                VehicleState,
                "vehicle/state",
                self._on_vehicle,
                VEHICLE_STATE_LATEST_QOS,
                callback_group=self._input_callback_group,
            ),
            self.create_subscription(
                WorkDeviceState,
                "work/state",
                self._on_work,
                WORK_STATE_LATEST_QOS,
                callback_group=self._input_callback_group,
            ),
            self.create_subscription(
                LocalizationState, "localization/state", self._on_localization,
                LOCALIZATION_STATE_LATEST_QOS,
                callback_group=self._input_callback_group,
            ),
            self.create_subscription(
                ObstacleTrackArray, "environment/obstacles", self._on_obstacles,
                OBSTACLE_STATE_LATEST_QOS,
                callback_group=self._input_callback_group,
            ),
            self.create_subscription(
                HazardArray,
                "environment/hazards",
                self._on_hazards,
                HAZARD_STATE_LATEST_QOS,
                callback_group=self._input_callback_group,
            ),
            self.create_subscription(
                Bool, "sim/executor/vehicle_active", self._on_vehicle_watchdog,
                stream_qos(depth=1),
                callback_group=self._input_callback_group,
            ),
            self.create_subscription(
                Bool, "sim/executor/work_enabled", self._on_work_watchdog,
                stream_qos(depth=1),
                callback_group=self._input_callback_group,
            ),
            self.create_subscription(
                UInt64, "sim/executor/vehicle_watchdog_trips", self._on_vehicle_trips,
                stream_qos(depth=1),
                callback_group=self._input_callback_group,
            ),
            self.create_subscription(
                UInt64, "sim/executor/work_watchdog_trips", self._on_work_trips,
                stream_qos(depth=1),
                callback_group=self._input_callback_group,
            ),
        ]
        self._timer = self.create_timer(
            0.02,
            self._tick,
            clock=self._steady_clock,
            callback_group=self._tick_callback_group,
        )
        # DDS 序列化可能短暂阻塞几十毫秒，不能让它占住安全评估 timer。
        # 这里只保留最新快照；旧 permit 不能排队“续命”，下一次刷新会替换它。
        self._publish_timer = self.create_timer(
            0.005,
            self._flush_pending_outputs,
            clock=self._steady_clock,
            callback_group=self._publish_callback_group,
        )

    def _cleanup_component(self) -> None:
        self._active = False
        if self._timer is not None:
            self.destroy_timer(self._timer)
            self._timer = None
        if self._publish_timer is not None:
            self.destroy_timer(self._publish_timer)
            self._publish_timer = None
        for subscription in self._domain_subscriptions:
            self.destroy_subscription(subscription)
        self._domain_subscriptions = []
        with self._publisher_io_lock:
            for entity in (self._publisher, self._state_publisher, self._service):
                if entity is None:
                    continue
                try:
                    if entity is self._service:
                        self.destroy_service(entity)
                    elif entity is self._publisher or entity is self._state_publisher:
                        self.destroy_publisher(entity)
                except Exception:  # noqa: BLE001 - cleanup must be best effort
                    pass
        with self._publish_lock:
            self._pending_outputs = None
        self._publisher = None
        self._state_publisher = None
        self._service = None
        self._clear_evidence()

    def _before_activate(self) -> None:
        with self._state_lock:
            self._clear_evidence()
            self._sequence = 0
            self._registry = SafetyLatchRegistry(
                ("authorized_operator_gateway", "maintenance_gateway")
            )
            self._refresh_estop_parameters()

    def _session_changed(self, epoch: SessionEpoch | None) -> None:
        with self._state_lock:
            self._clear_evidence(keep_session=True)
            self._lease_id = uuid.uuid4()
            self._registry = SafetyLatchRegistry(
                ("authorized_operator_gateway", "maintenance_gateway")
            )

    def _clear_evidence(self, *, keep_session: bool = False) -> None:
        with self._state_lock:
            self._evidence.clear()
            self._latest_sim_clock_ns = 0
            self._last_clock_evaluation_steady_ns = 0
            self._future_healthy_vehicle_state = None
            self._watchdog_trips = {"vehicle": 0, "work": 0}
            self._vehicle_executor_active = None
            self._work_executor_enabled = None
            for key in self._watchdog_received_steady_ns:
                self._watchdog_received_steady_ns[key] = None
            self._has_published_allow = False
            self._runtime_denial_diagnostic_keys.clear()
            self._runtime_denial_diagnostic_failed = False
            if not keep_session:
                self._last_state = None

    def _capture_input(self, message: object) -> ReceivedMessage:
        # 真实节点优先使用独立 /clock 观察值；无 ROS executor 的纯逻辑
        # 测试夹具可能只提供 ros_now_ns，因此保留同一语义的安全回退。
        current_clock = getattr(self, "_current_sim_clock_ns", None)
        received_ros_ns = (
            current_clock() if callable(current_clock) else self.ros_now_ns
        )
        return capture(
            message,
            received_ros_ns=received_ros_ns,
            received_steady_ns=self.steady_now_ns,
        )

    def _on_session_input(self, message: TransportSessionState) -> None:
        with self._state_lock:
            self._evidence["session"] = self._capture_input(message)

    def _on_clock(self, message: ClockStatus) -> None:
        with self._state_lock:
            self._evidence["clock"] = self._capture_input(message)

    def _on_sim_clock(self, message: ClockMessage) -> None:
        """保存仿真时间，并在受限频率内补做一次安全评估。"""

        stamp_ns = int(message.clock.sec) * 1_000_000_000 + int(message.clock.nanosec)
        if stamp_ns < 0:
            return
        now_steady_ns = self.steady_now_ns
        evaluate_now = False
        with self._state_lock:
            self._latest_sim_clock_ns = stamp_ns
            if (
                now_steady_ns - self._last_clock_evaluation_steady_ns
                >= 15_000_000
            ):
                self._last_clock_evaluation_steady_ns = now_steady_ns
                evaluate_now = True
        if evaluate_now:
            # 复用正式评估/发布队列，不在 /clock 回调内执行 DDS I/O；
            # 缺失、过期或身份错误仍由 _evaluate() 产生 DENY。
            self._tick()

    def _on_vehicle(self, message: VehicleState) -> None:
        with self._state_lock:
            received = self._capture_input(message)
            if self._vehicle_state_can_wait_for_clock(received):
                pending = self._future_healthy_vehicle_state
                if pending is None or time_from_msg(
                    received.message.freshness.generated_stamp
                ) < time_from_msg(pending.message.freshness.generated_stamp):
                    # 保留最早可晋升帧，连续 future 帧不能不断把等待点推后。
                    self._future_healthy_vehicle_state = received
                return
            # 故障、身份变化、时间质量异常和普通当前帧都必须立即生效。
            # 特别是非健康 future 帧不能等待一个 /clock 步长后才停车。
            self._future_healthy_vehicle_state = None
            self._evidence["vehicle"] = received

    def _on_work(self, message: WorkDeviceState) -> None:
        with self._state_lock:
            self._evidence["work"] = self._capture_input(message)

    def _on_localization(self, message: LocalizationState) -> None:
        with self._state_lock:
            self._evidence["localization"] = self._capture_input(message)

    def _on_obstacles(self, message: ObstacleTrackArray) -> None:
        with self._state_lock:
            self._evidence["obstacles"] = self._capture_input(message)

    def _on_hazards(self, message: HazardArray) -> None:
        with self._state_lock:
            self._evidence["hazards"] = self._capture_input(message)

    def _on_vehicle_watchdog(self, message: Bool) -> None:
        with self._state_lock:
            self._vehicle_executor_active = bool(message.data)
            self._watchdog_received_steady_ns["vehicle"] = self.steady_now_ns

    def _on_work_watchdog(self, message: Bool) -> None:
        with self._state_lock:
            self._work_executor_enabled = bool(message.data)
            self._watchdog_received_steady_ns["work"] = self.steady_now_ns

    def _on_vehicle_trips(self, message: UInt64) -> None:
        with self._state_lock:
            self._watchdog_trips["vehicle"] = int(message.data)
            self._watchdog_received_steady_ns["vehicle_trips"] = self.steady_now_ns

    def _on_work_trips(self, message: UInt64) -> None:
        with self._state_lock:
            self._watchdog_trips["work"] = int(message.data)
            self._watchdog_received_steady_ns["work_trips"] = self.steady_now_ns

    def _tick(self) -> None:
        with self._state_lock:
            outputs = self._tick_locked()
        # 不把 DDS 序列化/下游阻塞带入证据锁；下一次输入回调仍可及时
        # 更新当前 session、车辆和定位快照，过期时按原规则拒绝许可。
        if outputs is not None:
            with self._publish_lock:
                self._pending_outputs = outputs

    def _tick_locked(self):
        if not self._active:
            return None
        self._promote_future_vehicle_state()
        self._refresh_estop_parameters()
        decision, permit = self._evaluate()
        # Missing startup evidence is a normal transient DENY, not a software
        # latch: once the required streams arrive the monitor must be able to
        # evaluate them without an operator reset.  Only independent critical
        # stop sources are latched here; their reset still requires the
        # explicit service and separately confirmed safe conditions.
        for fault in permit.faults:
            if fault.source == "physical_estop" and not self._physical_estop_active:
                continue
            if fault.source == "external_watchdogs" and not any(self._watchdog_trips.values()):
                continue
            if fault.source not in {"physical_estop", "external_watchdogs"}:
                continue
            if fault.source not in {item.fault_id for item in self._registry.faults}:
                self.get_logger().error(
                    f"safety latch asserted: source={fault.source} "
                    f"domain={fault.domain} code={fault.code} detail={fault.detail} "
                    f"watchdog_trips={self._watchdog_trips}",
                )
            self._registry.latch(
                LatchedFaultValues(
                    fault_id=fault.source,
                    domain=fault.domain,
                    code=fault.code,
                    detail=fault.detail,
                )
            )
        if self._registry.faults:
            decision = SafetyDecision(False, "SAFETY", 2, "software safety latch is active")
            permit = SafetyPermitValues(
                PERMIT_DENY, permit.motion_limits, permit.work_limits, permit.faults
            )
        try:
            self._maybe_log_runtime_denial(decision, permit)
        except Exception as exc:  # noqa: BLE001 - 诊断失败不得中断安全发布
            if not self._runtime_denial_diagnostic_failed:
                self._runtime_denial_diagnostic_failed = True
                self.get_logger().error(
                    f"runtime safety denial diagnostic failed: {exc}"
                )
        self._last_decision = decision
        self._last_permit = permit
        return self._build_outputs(decision, permit)

    def _evaluate(self) -> tuple[SafetyDecision, SafetyPermitValues]:
        now = self.steady_now_ns
        session = self._evidence.get("session")
        epoch = self.epoch
        session_ok = bool(
            epoch is not None
            and session is not None
            and self._fresh(session, 100_000_000)
            and isinstance(session.message, TransportSessionState)
            and session.message.state == TransportSessionState.READY
        )
        clock = self._evidence.get("clock")
        clock_ok = bool(
            clock is not None
            and self._fresh(clock, 100_000_000)
            and isinstance(clock.message, ClockStatus)
            and clock.message.state == ClockStatus.HEALTHY
            and clock.message.status.success
        )
        vehicle = self._evidence.get("vehicle")
        vehicle_fresh = self._fresh(vehicle, 100_000_000)
        vehicle_safe = bool(
            vehicle_fresh
            and isinstance(vehicle.message, VehicleState)
            and vehicle.message.status.success
            and vehicle.message.drive_available
            and vehicle.message.brake_available
            and vehicle.message.motion_mode != VehicleState.MODE_FAULT
        ) if vehicle is not None else False
        work = self._evidence.get("work")
        work_fresh = self._fresh(work, 200_000_000)
        work_safe = bool(
            work_fresh
            and isinstance(work.message, WorkDeviceState)
            and work.message.status.success
            and work.message.health != WorkDeviceState.HEALTH_FAULT
        ) if work is not None else False
        localization = self._evidence.get("localization")
        localization_safe = bool(
            self._fresh(localization, 100_000_000)
            and isinstance(localization.message, LocalizationState)
            and localization.message.pose_valid
            and localization.message.quality in (
                LocalizationState.QUALITY_GOOD,
                LocalizationState.QUALITY_DEGRADED,
            )
            and localization.message.status.success
        ) if localization is not None else False
        obstacles = self._evidence.get("obstacles")
        obstacles_safe = bool(
            self._fresh(obstacles, 100_000_000)
            and isinstance(obstacles.message, ObstacleTrackArray)
            and obstacles.message.validity == ObstacleTrackArray.VALID
            and obstacles.message.status.success
        ) if obstacles is not None else False
        hazards = self._evidence.get("hazards")
        hazards_safe = self._hazards_safe(hazards)
        watchdogs_healthy = bool(
            self._watchdog_trips["vehicle"] == 0
            and self._watchdog_trips["work"] == 0
            and self._watchdog_evidence_fresh("vehicle")
            and self._watchdog_evidence_fresh("work")
            and self._watchdog_evidence_fresh("vehicle_trips")
            and self._watchdog_evidence_fresh("work_trips")
        )
        inputs = SafetyInputs(
            epoch=epoch if session_ok else None,
            clock_healthy=clock_ok,
            vehicle_state_fresh=vehicle_fresh,
            vehicle_state_safe=vehicle_safe,
            work_state_fresh=work_fresh,
            work_state_safe=work_safe,
            localization_safe=localization_safe,
            obstacles_safe=obstacles_safe,
            hazards_safe=hazards_safe,
            external_watchdogs_healthy=watchdogs_healthy,
            physical_estop_known=self._physical_estop_known,
            physical_estop_active=self._physical_estop_active,
        )
        return evaluate_safety(
            inputs, motion_limits=self._motion_limits, work_limits=self._work_limits
        )

    def _vehicle_state_can_wait_for_clock(
        self,
        received: ReceivedMessage,
    ) -> bool:
        """只暂存当前 session 和既有 backend 身份下的健康未来帧。"""

        message = received.message
        epoch = self.epoch
        if (
            epoch is None
            or not isinstance(message, VehicleState)
            or not healthy_vehicle_state_can_wait_for_clock(
                message,
                self.ros_now_ns,
            )
        ):
            return False
        try:
            if (
                uuid_from_msg(message.context.run_id) != epoch.run_id
                or uuid_from_msg(message.context.channel_session_id)
                != epoch.channel_session_id
            ):
                return False
            candidate_backend = (
                uuid_from_msg(message.backend_instance_id),
                uuid_from_msg(message.backend_session_id),
            )
        except (TypeError, ValueError):
            return False
        if ZERO_UUID in candidate_backend:
            return False

        current = self._evidence.get("vehicle")
        if current is None or not isinstance(current.message, VehicleState):
            return True
        try:
            current_backend = (
                uuid_from_msg(current.message.backend_instance_id),
                uuid_from_msg(current.message.backend_session_id),
            )
        except (TypeError, ValueError):
            return False
        return candidate_backend == current_backend

    def _promote_future_vehicle_state(self) -> None:
        """本地 ROS time 追上后晋升暂存帧，保留其真实 steady 收包时刻。"""

        pending = self._future_healthy_vehicle_state
        if pending is None or not isinstance(pending.message, VehicleState):
            return
        generated_ns = time_from_msg(pending.message.freshness.generated_stamp)
        if generated_ns <= self.ros_now_ns:
            self._evidence["vehicle"] = pending
            self._future_healthy_vehicle_state = None

    def _maybe_log_runtime_denial(
        self,
        decision: SafetyDecision,
        permit: SafetyPermitValues,
    ) -> None:
        """记录首次运行期 DENY 的输入快照，不参与安全决策。"""

        if decision.accepted and permit.decision == PERMIT_ALLOW:
            self._has_published_allow = True
            return
        diagnostic_key = (decision.domain, decision.code, decision.detail)
        if (
            not self._has_published_allow
            or diagnostic_key in self._runtime_denial_diagnostic_keys
        ):
            return
        self._runtime_denial_diagnostic_keys.add(diagnostic_key)

        now_steady_ns = self.steady_now_ns
        now_ros_ns = self.ros_now_ns
        input_ages = []
        for name in (
            "session",
            "clock",
            "vehicle",
            "work",
            "localization",
            "obstacles",
            "hazards",
        ):
            received = self._evidence.get(name)
            if received is None:
                input_ages.append(f"{name}=missing")
                continue
            input_ages.append(
                f"{name}={(now_steady_ns - received.received_steady_ns) / 1_000_000:.3f}ms"
            )

        work = self._evidence.get("work")
        if work is None or not isinstance(work.message, WorkDeviceState):
            work_detail = "present=false"
        else:
            message = work.message
            freshness = message.freshness
            generated_ns = time_from_msg(freshness.generated_stamp)
            source_age_ns = now_ros_ns - generated_ns
            declared_age_ns = duration_to_ns(freshness.max_transport_age)
            expected_epoch = self.epoch
            try:
                run_id = uuid_from_msg(message.context.run_id)
                channel_session_id = uuid_from_msg(message.context.channel_session_id)
                context_match = bool(
                    expected_epoch is not None
                    and run_id == expected_epoch.run_id
                    and channel_session_id == expected_epoch.channel_session_id
                )
            except (TypeError, ValueError):
                run_id = "invalid"
                channel_session_id = "invalid"
                context_match = False
            work_detail = (
                "present=true "
                f"local_age_ms={(now_steady_ns - work.received_steady_ns) / 1_000_000:.3f} "
                f"source_age_ms={source_age_ns / 1_000_000:.3f} "
                f"max_transport_age_ms={declared_age_ns / 1_000_000:.3f} "
                f"time_quality_valid={freshness_time_quality_valid(freshness)} "
                f"source_stamp_valid={freshness.time_quality.source_stamp_valid} "
                f"clock_domain={freshness.time_quality.clock_domain} "
                f"sync_state={freshness.time_quality.sync_state} "
                f"context_match={context_match} run_id={run_id} "
                f"channel_session_id={channel_session_id} "
                f"producer_boot_id={uuid_from_msg(message.context.producer_boot_id)} "
                f"sequence={message.context.sequence} source={message.context.source!r} "
                f"health={message.health} status={message.status.success}/"
                f"{message.status.code.domain}/{message.status.code.code}/"
                f"{message.status.detail!r}"
            )

        # 运行期车辆拒绝不能只报一个概括性的 SAFETY/3。这里保留收到的
        # 原始状态字段，便于区分 backend 故障、DDS/仿真时间先后关系与身份
        # 不匹配；该摘要只在首次同类 DENY 时输出，不参与 permit 判定。
        vehicle = self._evidence.get("vehicle")
        if vehicle is None or not isinstance(vehicle.message, VehicleState):
            vehicle_detail = "present=false"
        else:
            message = vehicle.message
            freshness = message.freshness
            generated_ns = time_from_msg(freshness.generated_stamp)
            source_age_ns = now_ros_ns - generated_ns
            declared_age_ns = duration_to_ns(freshness.max_transport_age)
            expected_epoch = self.epoch
            try:
                run_id = uuid_from_msg(message.context.run_id)
                channel_session_id = uuid_from_msg(message.context.channel_session_id)
                context_match = bool(
                    expected_epoch is not None
                    and run_id == expected_epoch.run_id
                    and channel_session_id == expected_epoch.channel_session_id
                )
            except (TypeError, ValueError):
                run_id = "invalid"
                channel_session_id = "invalid"
                context_match = False
            faults = ",".join(
                f"{fault.fault_id}:{fault.code.domain}/{fault.code.code}:"
                f"active={fault.active}:latched={fault.latched}"
                for fault in message.faults
            ) or "none"
            vehicle_detail = (
                "present=true "
                f"local_age_ms={(now_steady_ns - vehicle.received_steady_ns) / 1_000_000:.3f} "
                f"source_age_ms={source_age_ns / 1_000_000:.3f} "
                f"max_transport_age_ms={declared_age_ns / 1_000_000:.3f} "
                f"monitor_fresh={self._fresh(vehicle, 100_000_000)} "
                f"time_quality_valid={freshness_time_quality_valid(freshness)} "
                f"source_stamp_valid={freshness.time_quality.source_stamp_valid} "
                f"clock_domain={freshness.time_quality.clock_domain} "
                f"sync_state={freshness.time_quality.sync_state} "
                f"context_match={context_match} run_id={run_id} "
                f"channel_session_id={channel_session_id} "
                f"producer_boot_id={uuid_from_msg(message.context.producer_boot_id)} "
                f"sequence={message.context.sequence} source={message.context.source!r} "
                f"backend_instance_id={uuid_from_msg(message.backend_instance_id)} "
                f"backend_session_id={uuid_from_msg(message.backend_session_id)} "
                f"drive={message.drive_available} steering={message.steering_available} "
                f"brake={message.brake_available} motion_mode={message.motion_mode} "
                f"stopped={message.stopped} faults={faults!r} status="
                f"{message.status.success}/{message.status.code.domain}/"
                f"{message.status.code.code}/{message.status.detail!r}"
            )

        self.get_logger().warning(
            "runtime safety denial snapshot: "
            f"decision={permit.decision} domain={decision.domain} code={decision.code} "
            f"detail={decision.detail!r}; vehicle=[{vehicle_detail}]; "
            f"work=[{work_detail}]; "
            f"input_local_ages=[{', '.join(input_ages)}]"
        )

    def _watchdog_evidence_fresh(self, key: str) -> bool:
        received = self._watchdog_received_steady_ns.get(key)
        if received is None:
            return False
        age = self.steady_now_ns - received
        return 0 <= age <= 100_000_000

    def _hazards_safe(self, received: ReceivedMessage | None) -> bool:
        if not self._fresh(received, 100_000_000):
            return False
        message = received.message
        if not isinstance(message, HazardArray):
            return False
        if message.validity != HazardArray.VALID or not message.status.success:
            return False
        return all(
            hazard.severity < hazard.SEVERITY_DANGER
            and hazard.recommended_action
            not in (hazard.ACTION_STOP, hazard.ACTION_NO_CLEANING)
            for hazard in message.hazards
        )

    def _fresh(self, received: ReceivedMessage | None, max_age_ns: int) -> bool:
        if received is None:
            return False
        age = self.steady_now_ns - received.received_steady_ns
        if age < 0 or age > max_age_ns:
            return False
        message = received.message
        # Receipt freshness alone is insufficient: a delayed producer can
        # publish an old sample immediately.  Validate the producer's source
        # timestamp/time-quality when the wire type carries it.
        freshness = getattr(message, "freshness", None)
        if freshness is not None:
            if not freshness_time_quality_valid(freshness):
                return False
            generated = time_from_msg(freshness.generated_stamp)
            now_ros = self._current_sim_clock_ns()
            if now_ros < generated:
                return False
            producer_age = now_ros - generated
            declared_age = duration_to_ns(freshness.max_transport_age)
            if declared_age <= 0 or producer_age > min(max_age_ns, declared_age):
                return False
        quality = getattr(message, "time_quality", None)
        if quality is not None and (
            not quality.source_stamp_valid
            or quality.sync_state != quality.SYNC_SYNCED
        ):
            return False
        if self.epoch is not None and hasattr(message, "context"):
            try:
                context = message.context
                if (
                    uuid_from_msg(context.run_id) != self.epoch.run_id
                    or uuid_from_msg(context.channel_session_id)
                    != self.epoch.channel_session_id
                ):
                    return False
            except (TypeError, ValueError):
                return False
        return True

    def _current_sim_clock_ns(self) -> int:
        """返回已收到的原始 /clock；没有样本时回退到节点时钟。"""

        observed = self._latest_sim_clock_ns
        return observed if observed > 0 else self.ros_now_ns

    def _build_outputs(self, decision: SafetyDecision, permit: SafetyPermitValues):
        """在证据锁内构造 permit/state，绝不执行 DDS I/O。"""

        self._sequence += 1
        epoch = self.epoch or SessionEpoch(ZERO_UUID, ZERO_UUID)
        now_ros = self._current_sim_clock_ns()
        message = SafetyPermit()
        set_context(
            message.lease.context,
            run_id=epoch.run_id,
            producer_boot_id=self.producer_boot_id,
            channel_session_id=epoch.channel_session_id,
            sequence=self._sequence,
            source=self.get_name(),
        )
        message.lease.lease_id = uuid_to_msg(self._lease_id)
        set_freshness(message.lease.freshness, stamp_ns=now_ros, max_age_ms=75,
                      valid_for_ms=200, sim_time=True)
        message.lease.revoked = False
        set_result(
            message.lease.revoke_status,
            success=decision.accepted,
            domain=decision.domain,
            code=decision.code,
            detail=decision.detail,
        )
        message.decision = permit.decision
        message.motion_limits.valid_fields = permit.motion_limits.valid_fields
        message.motion_limits.max_forward_speed_mps = permit.motion_limits.max_forward_speed_mps
        message.motion_limits.max_reverse_speed_mps = permit.motion_limits.max_reverse_speed_mps
        message.motion_limits.max_acceleration_mps2 = permit.motion_limits.max_acceleration_mps2
        message.motion_limits.max_deceleration_mps2 = permit.motion_limits.max_deceleration_mps2
        message.motion_limits.max_front_wheel_angle_rad = permit.motion_limits.max_front_wheel_angle_rad
        message.motion_limits.max_front_wheel_angle_rate_radps = permit.motion_limits.max_front_wheel_angle_rate_radps
        message.work_limits.decision = permit.work_limits.decision
        message.work_limits.work_enable = permit.work_limits.work_enable and permit.decision == PERMIT_ALLOW
        message.work_limits.allowed_modes_mask = permit.work_limits.allowed_modes_mask
        message.work_limits.max_vehicle_speed_mps = permit.work_limits.max_vehicle_speed_mps
        message.work_limits.max_brush_intensity = permit.work_limits.max_brush_intensity
        message.work_limits.max_suction_intensity = permit.work_limits.max_suction_intensity
        message.work_limits.max_spray_intensity = permit.work_limits.max_spray_intensity
        message.work_limits.stop_on_capacity_full = permit.work_limits.stop_on_capacity_full
        message.work_limits.limit_revision = permit.work_limits.limit_revision
        message.latched_faults = [self._fault_message(item) for item in self._registry.faults[:16]]

        state = self._build_state(decision, permit, epoch, now_ros)
        self._last_state = state
        return message, state

    def _flush_pending_outputs(self) -> None:
        """在独立发布回调组中发送最新安全快照，避免阻塞评估 timer。"""

        with self._publisher_io_lock:
            with self._publish_lock:
                outputs = self._pending_outputs
                self._pending_outputs = None
            if not self._active or outputs is None:
                return
            message, state = outputs
            publisher = self._publisher
            state_publisher = self._state_publisher
            if publisher is not None and publisher.is_activated:
                publisher.publish(message)
            if state_publisher is not None and state_publisher.is_activated:
                state_publisher.publish(state)

    def _build_state(self, decision, permit, epoch, now_ros) -> SafetyState:
        state = SafetyState()
        state.header.stamp = time_to_msg(now_ros)
        state.header.frame_id = "base_link"
        set_context(
            state.context,
            run_id=epoch.run_id,
            producer_boot_id=self.producer_boot_id,
            channel_session_id=epoch.channel_session_id,
            sequence=self._sequence,
            source=self.get_name(),
        )
        state.safety_revision = self._registry.revision
        state.state = (
            SafetyState.ESTOP_LATCHED
            if self._physical_estop_active
            else SafetyState.STOP_REQUIRED
            if permit.decision == PERMIT_DENY
            else SafetyState.LIMITED
            if permit.decision != PERMIT_ALLOW
            else SafetyState.OK
        )
        vehicle = self._evidence.get("vehicle")
        work = self._evidence.get("work")
        state.vehicle_stopped = bool(
            vehicle is not None and isinstance(vehicle.message, VehicleState)
            and vehicle.message.stopped
        )
        state.work_device_safe = bool(
            work is None
            or not isinstance(work.message, WorkDeviceState)
            or not work.message.enabled
        )
        state.physical_estop_active = self._physical_estop_active
        state.faults = [self._fault_message(item) for item in self._registry.faults[:32]]
        set_result(
            state.status,
            success=decision.accepted,
            domain=decision.domain,
            code=decision.code,
            detail=decision.detail,
        )
        return state

    def _fault_message(self, fault: LatchedFaultValues) -> FaultState:
        message = FaultState()
        message.fault_id = fault.fault_id
        status = ResultStatus()
        set_result(status, success=False, domain=fault.domain, code=fault.code, detail=fault.detail)
        message.code = status.code
        now = time_to_msg(max(0, self.ros_now_ns))
        message.first_observed_stamp = now
        message.last_observed_stamp = now
        message.active = True
        message.latched = True
        message.reset_required = True
        return message

    def _refresh_estop_parameters(self) -> None:
        self._physical_estop_known = bool(self.get_parameter("physical_estop_known").value)
        self._physical_estop_active = bool(self.get_parameter("physical_estop_active").value)

    def _on_reset(self, request: ResetSafety.Request, response: ResetSafety.Response):
        with self._state_lock:
            return self._handle_reset(request, response)

    def _handle_reset(self, request: ResetSafety.Request, response: ResetSafety.Response):
        self._promote_future_vehicle_state()
        self._refresh_estop_parameters()
        epoch = self.epoch or SessionEpoch(ZERO_UUID, ZERO_UUID)
        vehicle = self._evidence.get("vehicle")
        work = self._evidence.get("work")
        active_fault_ids = tuple(fault.source for fault in self._last_permit.faults)
        reset_request = ResetRequestValues(
            request_id=uuid_from_msg(request.request.request_id),
            epoch=epoch,
            producer_boot_id=uuid_from_msg(request.request.context.producer_boot_id),
            sequence=int(request.request.context.sequence),
            source=request.request.context.source,
            subject_id=request.request.subject_id,
            authz_context_id=request.request.authz_context_id,
            fault_or_latch_id=request.fault_or_latch_id,
            expected_safety_revision=int(request.expected_safety_revision),
            reason=request.reason,
        )
        conditions = ResetConditions(
            expected_epoch=epoch,
            active_fault_ids=active_fault_ids,
            vehicle_stopped=bool(
                vehicle is not None and isinstance(vehicle.message, VehicleState)
                and vehicle.message.stopped
            ),
            work_device_safe=bool(
                work is not None and isinstance(work.message, WorkDeviceState)
                and not work.message.enabled
            ),
            physical_estop_known=self._physical_estop_known,
            physical_estop_active=self._physical_estop_active,
        )
        try:
            decision = self._registry.reset(reset_request, conditions)
        except (TypeError, ValueError, OverflowError) as exc:
            decision = SafetyDecision(False, "INTERFACE", 3, f"reset request malformed: {exc}")
        response.accepted = decision.accepted
        response.state = self._last_state or SafetyState()
        set_result(
            response.status,
            success=decision.accepted,
            domain=decision.domain,
            code=decision.code,
            detail=decision.detail,
        )
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SafetyMonitorNode()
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
