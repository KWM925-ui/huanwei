#!/usr/bin/env python3
"""P1 Gazebo 导航端到端 smoke。

本脚本只验证已经接入的 ROS 2 导航闭环，不提供任何车辆命令：

``NavigateToPose`` -> ``trajectory_controller`` ->
``vehicle/command_candidate`` -> ``command_arbiter`` ->
``vehicle/command_selected`` -> ``safety_gate`` ->
``vehicle/command_authorized`` -> ``sim_vehicle_backend`` -> Gazebo。

导航、定位、地图和许可由隔离的 ``navigation_test_fixture`` 提供。夹具
只是 SIL 集成测试输入，不能作为赛事感知、定位或实车验收证据。
"""

from __future__ import annotations

import math
import time
import uuid

import rclpy
from dg202604_interfaces.action import NavigateToPose
from dg202604_interfaces.msg import (
    AuthorizedVehicleCommand,
    ExecutionAuthorization,
    LocalizationState,
    MapState,
    MissionState,
    ObstacleTrackArray,
    SafetyPermit,
    SelectedVehicleCommand,
    SystemReadiness,
    TimeQuality,
    TransportSessionState,
    VehicleCapabilities,
    VehicleCommandAck,
    VehicleCommandCandidate,
    VehicleMotionCommand,
    VehicleState,
)
from dg202604_runtime.nodes.common import (
    clock_qos,
    duration_to_ns,
    freshness_time_quality_valid,
    lease_qos,
    state_snapshot_qos,
    time_from_msg,
    uuid_from_msg,
    uuid_to_msg,
)
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rosgraph_msgs.msg import Clock as RosClock


def _observe_qos(depth: int = 20) -> QoSProfile:
    """使用可靠、易失的观察 QoS，兼容本项目的短状态流。"""

    return QoSProfile(
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.VOLATILE,
    )


def _stamp_ns(message) -> int:
    return int(message.sec) * 1_000_000_000 + int(message.nanosec)


def _epoch_matches(context, run_id: uuid.UUID, channel_id: uuid.UUID) -> bool:
    """确认输入属于当前 run/channel，避免 smoke 误用残留 DDS 样本。"""

    return bool(
        uuid_from_msg(context.run_id) == run_id
        and uuid_from_msg(context.channel_session_id) == channel_id
    )


def _map_identity(map_ref) -> tuple[uuid.UUID, int, str, str]:
    """以 map_id、revision、frame 和 artifact hash 形成不可拆分的地图身份。"""

    return (
        uuid_from_msg(map_ref.map_id),
        int(map_ref.revision),
        str(map_ref.frame_id),
        str(map_ref.artifact_hash),
    )


def _sim_time_quality_valid(time_quality, stamp_ns: int) -> bool:
    """P1 Gazebo 输入必须明确来自同步的仿真时间，不能接受未标记时间。"""

    return bool(
        stamp_ns > 0
        and time_quality.source_stamp_valid
        and time_quality.clock_domain == TimeQuality.CLOCK_SIM_TIME
        and time_quality.sync_state == TimeQuality.SYNC_SYNCED
    )


def _freshness_is_current(freshness, now_ros_ns: int) -> bool:
    """复核 source stamp、有效期和时间质量，不以本机收包时间替代来源时间。"""

    generated_ns = time_from_msg(freshness.generated_stamp)
    max_age_ns = duration_to_ns(freshness.max_transport_age)
    valid_for_ns = duration_to_ns(freshness.valid_for)
    return bool(
        generated_ns > 0
        and max_age_ns > 0
        and valid_for_ns > 0
        and now_ros_ns >= generated_ns
        and now_ros_ns - generated_ns <= max_age_ns
        and freshness_time_quality_valid(freshness)
        and _sim_time_quality_valid(freshness.time_quality, generated_ns)
    )


class NavigationProbe(Node):
    """收集一次导航任务从 Action 到 Gazebo 的可验证证据。"""

    def __init__(self) -> None:
        super().__init__(
            "p1_gazebo_navigation_probe",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.action_client = ActionClient(self, NavigateToPose, "task/navigate_to_pose")

        self.session: TransportSessionState | None = None
        self.readiness: SystemReadiness | None = None
        self.permit: SafetyPermit | None = None
        self.authorization: ExecutionAuthorization | None = None
        self.mission: MissionState | None = None
        self.map_state: MapState | None = None
        self.localization: LocalizationState | None = None
        self.obstacles: ObstacleTrackArray | None = None
        self.capabilities: VehicleCapabilities | None = None
        self.vehicle_state: VehicleState | None = None
        # 失败时需要区分“控制器没收到反馈”和“backend 主动宣告安全停止”。
        # 该窗口只服务 smoke 取证，不参与任何命令、安全或授权判定。
        self.vehicle_state_history: list[VehicleState] = []
        self.odometry: list[Odometry] = []
        self.command_candidates: list[VehicleCommandCandidate] = []
        self.command_selected: list[SelectedVehicleCommand] = []
        self.command_authorized: list[AuthorizedVehicleCommand] = []
        self.command_acks: list[VehicleCommandAck] = []
        self.cmd_vel: list[Twist] = []
        self.feedback: list[NavigateToPose.Feedback] = []
        self.sim_time_ns = 0
        self._received_steady_ns: dict[str, int] = {}
        # 失败时关联 wire source stamp 与 probe 的 steady 收包时刻，区分
        # Gazebo 推进慢、DDS 传递慢和 backend 回调空洞；这些数据只用于
        # smoke 诊断，不参与任何安全或导航判定。
        self._command_rx_trace: list[tuple[str, int, int, int, uuid.UUID]] = []
        self._clock_rx_trace: list[tuple[int, int]] = []

        observe = _observe_qos()
        self.create_subscription(
            TransportSessionState,
            "transport/session_state",
            lambda message: self._remember("session", message),
            observe,
        )
        self.create_subscription(
            SystemReadiness,
            "system/readiness",
            lambda message: self._remember("readiness", message),
            lease_qos(deadline_ms=400, lifespan_ms=200),
        )
        self.create_subscription(
            SafetyPermit,
            "safety/permit",
            lambda message: self._remember("permit", message),
            observe,
        )
        self.create_subscription(
            ExecutionAuthorization,
            "mission/execution_authorization",
            lambda message: self._remember("authorization", message),
            lease_qos(deadline_ms=200, lifespan_ms=150),
        )
        self.create_subscription(
            MissionState,
            "mission/state",
            lambda message: self._remember("mission", message),
            state_snapshot_qos(),
        )
        self.create_subscription(
            MapState,
            "map/state",
            lambda message: self._remember("map_state", message),
            state_snapshot_qos(),
        )
        self.create_subscription(
            LocalizationState,
            "localization/state",
            lambda message: self._remember("localization", message),
            observe,
        )
        self.create_subscription(
            ObstacleTrackArray,
            "environment/obstacles",
            lambda message: self._remember("obstacles", message),
            observe,
        )
        self.create_subscription(
            VehicleCapabilities,
            "vehicle/capabilities",
            lambda message: self._remember("capabilities", message),
            state_snapshot_qos(),
        )
        self.create_subscription(
            VehicleState,
            "vehicle/state",
            lambda message: self._remember("vehicle_state", message),
            observe,
        )
        self.create_subscription(
            Odometry, "sensors/wheel/odometry", self._on_odometry, observe
        )
        self.create_subscription(
            VehicleCommandCandidate,
            "vehicle/command_candidate",
            self._on_candidate,
            observe,
        )
        self.create_subscription(
            SelectedVehicleCommand,
            "vehicle/command_selected",
            self._on_selected,
            observe,
        )
        self.create_subscription(
            AuthorizedVehicleCommand,
            "vehicle/command_authorized",
            self._on_authorized,
            observe,
        )
        self.create_subscription(
            VehicleCommandAck,
            "vehicle/command_ack",
            self._on_ack,
            observe,
        )
        self.create_subscription(
            Twist, "vehicle/gazebo/cmd_vel", self._on_cmd_vel, observe
        )
        self.create_subscription(RosClock, "/clock", self._on_clock, clock_qos())

    def _remember(self, name: str, message) -> None:
        """记录 probe 实际收到的快照和 steady 收包时刻，仅用于 smoke 取证。"""

        setattr(self, name, message)
        self._received_steady_ns[name] = self._steady_clock.now().nanoseconds
        if name == "vehicle_state":
            self.vehicle_state_history.append(message)
            self.vehicle_state_history = self.vehicle_state_history[-128:]

    def _on_odometry(self, message: Odometry) -> None:
        self.odometry.append(message)
        self.odometry = self.odometry[-128:]

    def _on_candidate(self, message: VehicleCommandCandidate) -> None:
        self.command_candidates.append(message)
        self.command_candidates = self.command_candidates[-128:]
        self._record_command_rx("candidate", message)

    def _on_selected(self, message: SelectedVehicleCommand) -> None:
        self.command_selected.append(message)
        self.command_selected = self.command_selected[-128:]
        self._record_command_rx("selected", message)

    def _on_authorized(self, message: AuthorizedVehicleCommand) -> None:
        self.command_authorized.append(message)
        self.command_authorized = self.command_authorized[-128:]
        self._record_command_rx("authorized", message)

    def _on_ack(self, message: VehicleCommandAck) -> None:
        self.command_acks.append(message)
        self.command_acks = self.command_acks[-128:]
        self._command_rx_trace.append(
            (
                "ack",
                0,
                time_from_msg(message.stamp),
                self._steady_clock.now().nanoseconds,
                uuid_from_msg(message.command_id),
            )
        )
        self._command_rx_trace = self._command_rx_trace[-512:]

    def _on_cmd_vel(self, message: Twist) -> None:
        self.cmd_vel.append(message)
        self.cmd_vel = self.cmd_vel[-128:]

    def _on_clock(self, message: RosClock) -> None:
        self.sim_time_ns = _stamp_ns(message.clock)
        self._clock_rx_trace.append(
            (self.sim_time_ns, self._steady_clock.now().nanoseconds)
        )
        self._clock_rx_trace = self._clock_rx_trace[-512:]

    def _record_command_rx(self, kind: str, message) -> None:
        """记录命令链收包间隔，供失败输出定位首个调度断档。"""

        self._command_rx_trace.append(
            (
                kind,
                int(message.metadata.context.sequence),
                time_from_msg(message.freshness.generated_stamp),
                self._steady_clock.now().nanoseconds,
                uuid_from_msg(message.metadata.command_id),
            )
        )
        self._command_rx_trace = self._command_rx_trace[-512:]

    def reset_navigation_evidence(self) -> None:
        """在 Goal 发送前清空观察窗口，排除启动阶段的历史命令和 ACK。"""

        self.odometry.clear()
        self.command_candidates.clear()
        self.command_selected.clear()
        self.command_authorized.clear()
        self.command_acks.clear()
        self.cmd_vel.clear()
        self.feedback.clear()
        self.vehicle_state_history.clear()

    def spin_until(self, predicate, timeout_s: float, label: str) -> None:
        """用稳态时钟等待条件，ROS 仿真时间暂停时也不会无限等待。"""

        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and not predicate():
            rclpy.spin_once(self, timeout_sec=0.05)
        if not predicate():
            raise TimeoutError(f"等待 {label} 超时: {self.diagnostic_summary()}")

    def spin_until_stable(
        self,
        predicate,
        timeout_s: float,
        stable_s: float,
        label: str,
    ) -> None:
        """确认启动快照连续稳定，再发出不可撤回的导航测试 Goal。

        这只约束测试编排：启动期首次 permit ALLOW 不能掩盖随后马上出现的
        stale/deny。进入 Goal 后仍由正式 controller、safety_gate 和 backend
        的原有 TTL、session、freshness 与 STOP 规则负责 fail-closed。
        """

        deadline = time.monotonic() + timeout_s
        stable_since: float | None = None
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.monotonic()
            if predicate():
                if stable_since is None:
                    stable_since = now
                elif now - stable_since >= stable_s:
                    return
            else:
                stable_since = None
        raise TimeoutError(
            f"等待 {label} 连续稳定 {stable_s:.1f}s 超时: "
            f"{self.diagnostic_summary()}"
        )

    def diagnostic_summary(self) -> str:
        """把等待条件拆成可读状态，失败时直接指出缺哪一层证据。"""

        readiness = self.readiness
        permit = self.permit
        mission = self.mission
        map_state = self.map_state
        localization = self.localization
        vehicle = self.vehicle_state
        authorization = self.authorization
        obstacles = self.obstacles
        vehicle_status = None if vehicle is None else (
            vehicle.status.success,
            vehicle.status.code.domain,
            vehicle.status.code.code,
            vehicle.status.detail,
            vehicle.drive_available,
            vehicle.steering_available,
            vehicle.brake_available,
            vehicle.stopped,
            len(vehicle.faults),
        )
        permit_status = None if permit is None else (
            permit.decision,
            permit.lease.revoke_status.success,
            permit.lease.revoke_status.code.domain,
            permit.lease.revoke_status.code.code,
            permit.lease.revoke_status.detail,
            len(permit.latched_faults),
        )
        return (
            f"session={getattr(self.session, 'state', None)}, "
            f"readiness={None if readiness is None else (readiness.can_accept_start, readiness.motion_ready, readiness.status.success)}, "
            f"permit={permit_status}, "
            f"authorization={None if authorization is None else (authorization.mode, authorization.lease.revoked, authorization.allowed_sources)}, "
            f"mission={None if mission is None else mission.state}, "
            f"map={None if map_state is None else (map_state.active, map_state.usable_for_navigation)}, "
            f"localization={None if localization is None else (localization.pose_valid, localization.state)}, "
            f"obstacles={None if obstacles is None else (obstacles.validity, obstacles.status.success, len(obstacles.tracks))}, "
            f"vehicle={vehicle_status}, "
            f"capabilities={None if self.capabilities is None else self.capabilities.status.success}, "
            f"action_server={self.action_client.server_is_ready()}, "
            f"odom={len(self.odometry)}, "
            f"sim_time_ns={self.sim_time_ns}, "
            f"runtime_contract={_runtime_contract_detail(self)}"
        )

    def command_window_summary(self) -> str:
        """汇总当前 Goal 窗口最后命令，失败时定位命令链在哪一跳停止。

        这是 smoke 取证，不参与任何 ROS 节点的命令、授权或安全判定。只保留
        已接收消息的公开身份和状态字段，避免一次失败只留下笼统的 Action 结果。
        """

        def command_detail(message) -> str:
            freshness = getattr(message, "freshness", None)
            stamp_ns = (
                time_from_msg(freshness.generated_stamp)
                if freshness is not None
                else 0
            )
            command = message.command
            context = message.metadata.context
            status = getattr(message, "authorization_status", None)
            status_detail = ""
            if status is not None:
                status_detail = (
                    f",gate={status.code.domain}/{status.code.code}/"
                    f"{status.detail!r}"
                )
            return (
                f"seq={context.sequence},stamp={stamp_ns},"
                f"mode={command.longitudinal_mode},speed={command.target_speed_mps:.3f},"
                f"id={uuid_from_msg(message.metadata.command_id)}{status_detail}"
            )

        candidates = [command_detail(item) for item in self.command_candidates[-6:]]
        selected = [command_detail(item) for item in self.command_selected[-6:]]
        authorized = [command_detail(item) for item in self.command_authorized[-6:]]
        acknowledgements = [
            (
                f"status={item.ack_status},ok={item.status.success},"
                f"result={item.status.code.domain}/{item.status.code.code},"
                f"detail={item.status.detail!r},stamp={time_from_msg(item.stamp)},"
                f"id={uuid_from_msg(item.command_id)},"
                f"origin={uuid_from_msg(item.origin_command_id)}"
            )
            for item in self.command_acks[-8:]
        ]
        rejected_or_expired_acks = [
            (
                f"status={item.ack_status},ok={item.status.success},"
                f"result={item.status.code.domain}/{item.status.code.code},"
                f"detail={item.status.detail!r},stamp={time_from_msg(item.stamp)},"
                f"id={uuid_from_msg(item.command_id)},"
                f"origin={uuid_from_msg(item.origin_command_id)}"
            )
            for item in self.command_acks
            if item.ack_status != VehicleCommandAck.APPLIED or not item.status.success
        ][-8:]
        unhealthy_vehicle_states = [
            (
                f"status={item.status.success},"
                f"result={item.status.code.domain}/{item.status.code.code},"
                f"detail={item.status.detail!r},"
                f"stamp={time_from_msg(item.freshness.generated_stamp)},"
                f"mode={item.motion_mode},stopped={item.stopped},"
                f"faults={len(item.faults)}"
            )
            for item in self.vehicle_state_history
            if not item.status.success or item.faults
        ][-8:]
        command_rx_tail = []
        previous_rx_ns = None
        for kind, sequence, source_ns, received_ns, command_id in self._command_rx_trace[-24:]:
            delta_ms = None if previous_rx_ns is None else (received_ns - previous_rx_ns) / 1e6
            command_rx_tail.append(
                f"{kind}:seq={sequence},src={source_ns},rx_delta_ms="
                f"{('n/a' if delta_ms is None else f'{delta_ms:.1f}')},id={command_id}"
            )
            previous_rx_ns = received_ns
        clock_tail = []
        for (previous_sim, previous_steady), (current_sim, current_steady) in zip(
            self._clock_rx_trace[-9:-1], self._clock_rx_trace[-8:]
        ):
            sim_delta = current_sim - previous_sim
            steady_delta = current_steady - previous_steady
            if steady_delta > 0:
                clock_tail.append(
                    f"sim_delta_ms={sim_delta / 1e6:.1f},"
                    f"steady_delta_ms={steady_delta / 1e6:.1f},"
                    f"rtf={sim_delta / steady_delta:.2f}"
                )
        return (
            f"candidate_tail={candidates}; selected_tail={selected}; "
            f"authorized_tail={authorized}; ack_tail={acknowledgements}; "
            f"non_applied_ack_tail={rejected_or_expired_acks}; "
            f"unhealthy_vehicle_tail={unhealthy_vehicle_states}; "
            f"command_rx_tail={command_rx_tail}; clock_rx_tail={clock_tail}"
        )

    def terminal_motion_summary(self, result) -> str:
        """汇总失败时的目标误差和实际反馈，不参与任何验收判定。"""

        localization_pose = None
        if self.localization is not None:
            pose = self.localization.pose.pose
            localization_pose = (
                float(pose.position.x),
                float(pose.position.y),
            )
        odometry_pose = None
        if self.odometry:
            pose = self.odometry[-1].pose.pose
            odometry_pose = (
                float(pose.position.x),
                float(pose.position.y),
            )
        feedback_tail = [
            (
                int(item.phase),
                float(item.progress),
                float(item.distance_remaining_m),
            )
            for item in self.feedback[-6:]
        ]
        return (
            f"result_metrics=(has={bool(result.has_error_metrics)},"
            f"position={float(result.position_error_m):.3f},"
            f"yaw={float(result.yaw_error_rad):.3f},"
            f"path={float(result.path_length_m):.3f}), "
            f"localization_xy={localization_pose}, odometry_xy={odometry_pose}, "
            f"feedback_tail={feedback_tail}, sim_time_ns={self.sim_time_ns}"
        )


def _received_recently(probe: NavigationProbe, name: str, max_age_ns: int) -> bool:
    received = probe._received_steady_ns.get(name)
    now_steady_ns = probe._steady_clock.now().nanoseconds
    return bool(
        received is not None
        and now_steady_ns >= received
        and now_steady_ns - received <= max_age_ns
    )


def _runtime_contract_issues(probe: NavigationProbe) -> list[str]:
    """逐字段复核控制器必须拥有的运行快照，失败时保留可定位的证据。"""

    session = probe.session
    if session is None:
        return ["transport/session_state 缺失"]
    try:
        run_id = uuid_from_msg(session.context.run_id)
        channel_id = uuid_from_msg(session.context.channel_session_id)
    except (TypeError, ValueError):
        return ["transport/session_state 身份字段无效"]
    now_ros_ns = probe.get_clock().now().nanoseconds
    issues: list[str] = []
    if session.state != TransportSessionState.READY:
        issues.append("transport/session_state 不是 READY")
    if run_id.int == 0 or channel_id.int == 0:
        issues.append("transport/session_state run_id 或 channel_session_id 为零")
    if not _received_recently(probe, "session", 100_000_000):
        issues.append("transport/session_state 本地接收过期")
    if not _freshness_is_current(session.freshness, now_ros_ns):
        issues.append("transport/session_state freshness/time quality 无效")
    if not _sim_time_quality_valid(
        session.time_quality, time_from_msg(session.freshness.generated_stamp)
    ):
        issues.append("transport/session_state 未明确标记同步 sim time")
    if probe.sim_time_ns <= 0:
        issues.append("/clock 尚未推进")

    readiness = probe.readiness
    if readiness is None:
        issues.append("system/readiness 缺失")
    else:
        if not _epoch_matches(readiness.lease.context, run_id, channel_id):
            issues.append("system/readiness run/channel 不匹配")
        if not _received_recently(probe, "readiness", 200_000_000):
            issues.append("system/readiness 本地接收过期")
        if not _freshness_is_current(readiness.lease.freshness, now_ros_ns):
            issues.append("system/readiness freshness/time quality 无效")
        if not (
            readiness.status.success
            and readiness.can_accept_start
            and readiness.motion_ready
            and readiness.backend_sessions_ready
            and readiness.capabilities_verified
        ):
            issues.append("system/readiness 未形成可执行授权")

    permit = probe.permit
    if permit is None:
        issues.append("safety/permit 缺失")
    else:
        if not _epoch_matches(permit.lease.context, run_id, channel_id):
            issues.append("safety/permit run/channel 不匹配")
        if not _received_recently(probe, "permit", 200_000_000):
            issues.append("safety/permit 本地接收过期")
        if not _freshness_is_current(permit.lease.freshness, now_ros_ns):
            issues.append("safety/permit freshness/time quality 无效")
        if (
            permit.decision != SafetyPermit.ALLOW
            or permit.lease.revoked
            or not permit.lease.revoke_status.success
            or permit.latched_faults
        ):
            issues.append("safety/permit 未明确 ALLOW 或存在撤销/锁存故障")

    mission = probe.mission
    if mission is None:
        issues.append("mission/state 缺失")
    else:
        if not _epoch_matches(mission.context, run_id, channel_id):
            issues.append("mission/state run/channel 不匹配")
        if not _received_recently(probe, "mission", 400_000_000):
            issues.append("mission/state 本地接收过期")
        if not (
            mission.has_mission_id
            and uuid_from_msg(mission.mission_id).int != 0
            and mission.state == MissionState.RUNNING
            and mission.last_transition.success
        ):
            issues.append("mission/state 不是健康 RUNNING 任务")

    authorization = probe.authorization
    if authorization is None:
        issues.append("mission/execution_authorization 缺失")
    else:
        if not _epoch_matches(authorization.lease.context, run_id, channel_id):
            issues.append("execution_authorization run/channel 不匹配")
        if not _received_recently(probe, "authorization", 200_000_000):
            issues.append("execution_authorization 本地接收过期")
        if not _freshness_is_current(authorization.lease.freshness, now_ros_ns):
            issues.append("execution_authorization freshness/time quality 无效")
        if (
            mission is None
            or uuid_from_msg(authorization.mission_id) != uuid_from_msg(mission.mission_id)
            or authorization.lease.revoked
            or not authorization.lease.revoke_status.success
            or authorization.mode != ExecutionAuthorization.MODE_AUTONOMOUS
            or "trajectory_controller" not in authorization.allowed_sources
        ):
            issues.append("execution_authorization 未绑定当前任务或未授权 trajectory_controller")

    map_state = probe.map_state
    map_identity = None
    if map_state is None:
        issues.append("map/state 缺失")
    else:
        if not _epoch_matches(map_state.context, run_id, channel_id):
            issues.append("map/state run/channel 不匹配")
        if not _received_recently(probe, "map_state", 400_000_000):
            issues.append("map/state 本地接收过期")
        map_identity = _map_identity(map_state.map)
        if (
            map_identity[0].int == 0
            or map_identity[1] <= 0
            or not map_identity[2]
            or not map_identity[3]
            or map_state.header.frame_id != map_identity[2]
            or not map_state.status.success
            or not map_state.active
            or not map_state.usable_for_navigation
        ):
            issues.append("map/state identity、frame 或可导航状态无效")

    localization = probe.localization
    if localization is None:
        issues.append("localization/state 缺失")
    else:
        if not _epoch_matches(localization.context, run_id, channel_id):
            issues.append("localization/state run/channel 不匹配")
        if not _received_recently(probe, "localization", 100_000_000):
            issues.append("localization/state 本地接收过期")
        if (
            map_identity is None
            or _map_identity(localization.map) != map_identity
            or localization.header.frame_id != map_identity[2]
            or not localization.pose_valid
            or localization.state != LocalizationState.STATE_TRACKING
            or not localization.status.success
            or not _sim_time_quality_valid(
                localization.time_quality, time_from_msg(localization.header.stamp)
            )
        ):
            issues.append("localization/state 地图、状态或 sim-time 质量无效")

    obstacles = probe.obstacles
    if obstacles is None:
        issues.append("environment/obstacles 缺失")
    else:
        if not _epoch_matches(obstacles.context, run_id, channel_id):
            issues.append("environment/obstacles run/channel 不匹配")
        if not _received_recently(probe, "obstacles", 200_000_000):
            issues.append("environment/obstacles 本地接收过期")
        if (
            map_identity is None
            or obstacles.header.frame_id != map_identity[2]
            or obstacles.validity != ObstacleTrackArray.VALID
            or not obstacles.status.success
            or duration_to_ns(obstacles.data_age) < 0
            or duration_to_ns(obstacles.data_age) > 200_000_000
            or not _sim_time_quality_valid(
                obstacles.time_quality, time_from_msg(obstacles.header.stamp)
            )
        ):
            issues.append("environment/obstacles frame、freshness 或 sim-time 质量无效")

    capabilities = probe.capabilities
    vehicle = probe.vehicle_state
    if capabilities is None:
        issues.append("vehicle/capabilities 缺失")
    else:
        metadata = capabilities.metadata
        if not _epoch_matches(metadata.context, run_id, channel_id):
            issues.append("vehicle/capabilities run/channel 不匹配")
        if (
            not capabilities.status.success
            or uuid_from_msg(metadata.backend_instance_id).int == 0
            or uuid_from_msg(metadata.backend_session_id).int == 0
        ):
            issues.append("vehicle/capabilities backend identity 无效")
    if vehicle is None:
        issues.append("vehicle/state 缺失")
    else:
        if not _epoch_matches(vehicle.context, run_id, channel_id):
            issues.append("vehicle/state run/channel 不匹配")
        if not _received_recently(probe, "vehicle_state", 100_000_000):
            issues.append("vehicle/state 本地接收过期")
        if not _freshness_is_current(vehicle.freshness, now_ros_ns):
            issues.append("vehicle/state freshness/time quality 无效")
        if not (
            vehicle.status.success
            and vehicle.drive_available
            and vehicle.steering_available
            and vehicle.brake_available
            and vehicle.stopped
            and not vehicle.faults
            and uuid_from_msg(vehicle.backend_instance_id).int != 0
            and uuid_from_msg(vehicle.backend_session_id).int != 0
        ):
            issues.append("vehicle/state 车辆健康或 backend identity 无效")
        if capabilities is not None and (
            uuid_from_msg(vehicle.backend_instance_id)
            != uuid_from_msg(capabilities.metadata.backend_instance_id)
            or uuid_from_msg(vehicle.backend_session_id)
            != uuid_from_msg(capabilities.metadata.backend_session_id)
        ):
            issues.append("vehicle/state 与 capabilities backend session 不一致")
    return issues


def _runtime_contract_detail(probe: NavigationProbe) -> str:
    issues = _runtime_contract_issues(probe)
    return "ok" if not issues else " | ".join(issues)


def _ready(probe: NavigationProbe) -> bool:
    """确认所有真实安全链输入已到位，再发送导航 Goal。"""

    return not _runtime_contract_issues(probe)


def _goal(probe: NavigationProbe) -> NavigateToPose.Goal:
    """根据夹具发布的当前 session、任务和地图构造完整 Goal。"""

    assert probe.session is not None
    assert probe.mission is not None
    assert probe.map_state is not None
    goal = NavigateToPose.Goal()
    goal.request.context = probe.session.context
    goal.request.request_id = uuid_to_msg(uuid.uuid4())
    goal.request.subject_id = "p1_gazebo_navigation_probe"
    goal.request.authz_context_id = "synthetic_fixture_navigation"
    goal.mission_id = uuid_to_msg(uuid_from_msg(probe.mission.mission_id))
    goal.step_id = uuid_to_msg(uuid.uuid4())
    goal.task_id = uuid_to_msg(uuid.uuid4())
    goal.mission_plan.plan_id = uuid_to_msg(
        uuid.UUID("00000000-0000-4000-8000-000000000101")
    )
    goal.mission_plan.revision = 1
    goal.mission_plan.plan_hash = "sha256:" + "1" * 64
    goal.map.map_id = uuid_to_msg(uuid_from_msg(probe.map_state.map.map_id))
    goal.map.revision = int(probe.map_state.map.revision)
    goal.map.frame_id = probe.map_state.map.frame_id
    goal.map.artifact_hash = probe.map_state.map.artifact_hash
    goal.step.target_pose.header.frame_id = goal.map.frame_id
    # 目标位于无障碍测试地图内，距离约 0.8 m，足以走过完整控制链。
    goal.step.target_pose.pose.position.x = 0.8
    goal.step.target_pose.pose.position.y = 0.0
    goal.step.target_pose.pose.orientation.w = 1.0
    goal.step.position_tolerance_m = 0.10
    goal.step.yaw_tolerance_rad = 0.20
    goal.step.unreachable_policy = goal.step.UNREACHABLE_FAIL
    goal.step.strategy_id = "p1_gazebo_ackermann_baseline"
    return goal


def _command_ids(items) -> set[uuid.UUID]:
    return {
        uuid_from_msg(item.metadata.command_id)
        for item in items
        if uuid_from_msg(item.metadata.command_id).int != 0
    }


def _linked_applied_pairs(
    candidates: list[VehicleCommandCandidate],
    selected: list[SelectedVehicleCommand],
    authorized: list[AuthorizedVehicleCommand],
    acks: list[VehicleCommandAck],
) -> list[tuple[AuthorizedVehicleCommand, VehicleCommandAck]]:
    """返回同一 Goal 窗口内可逐字段追溯到 backend 的授权命令和 ACK。"""

    candidate_ids = _command_ids(candidates)
    selected_by_id = {
        uuid_from_msg(item.metadata.command_id): item
        for item in selected
        if (
            uuid_from_msg(item.metadata.command_id).int != 0
            and uuid_from_msg(item.origin_command_id) in candidate_ids
            and item.selected_source == "trajectory_controller"
        )
    }
    linked: list[tuple[AuthorizedVehicleCommand, VehicleCommandAck]] = []
    for command in authorized:
        if not command.authorization_status.success:
            continue
        command_id = uuid_from_msg(command.metadata.command_id)
        origin_id = uuid_from_msg(command.origin_command_id)
        selected_id = uuid_from_msg(command.selected_command_id)
        backend_id = uuid_from_msg(command.target_backend_session_id)
        if any(
            value.int == 0
            for value in (command_id, origin_id, selected_id, backend_id)
        ):
            continue
        selected_command = selected_by_id.get(selected_id)
        if (
            selected_command is None
            or uuid_from_msg(selected_command.origin_command_id) != origin_id
        ):
            continue
        matching_ack = next(
            (
                ack
                for ack in acks
                if (
                    ack.ack_status == VehicleCommandAck.APPLIED
                    and ack.status.success
                    and uuid_from_msg(ack.command_id) == command_id
                    and uuid_from_msg(ack.origin_command_id) == origin_id
                    and uuid_from_msg(ack.backend_session_id) == backend_id
                )
            ),
            None,
        )
        if matching_ack is not None:
            linked.append((command, matching_ack))
    return linked


def _has_linked_motion_and_stop(probe: NavigationProbe) -> bool:
    pairs = _linked_applied_pairs(
        probe.command_candidates,
        probe.command_selected,
        probe.command_authorized,
        probe.command_acks,
    )
    has_motion = any(
        command.command.longitudinal_mode == VehicleMotionCommand.LONGITUDINAL_SPEED
        and command.command.target_speed_mps > 0.05
        for command, _ack in pairs
    )
    has_stop = any(
        command.command.longitudinal_mode == VehicleMotionCommand.LONGITUDINAL_STOP
        for command, _ack in pairs
    )
    return has_motion and has_stop


def _command_chain_contract_issues(
    probe: NavigationProbe,
    pairs: list[tuple[AuthorizedVehicleCommand, VehicleCommandAck]],
) -> list[str]:
    """核验 Goal 窗口内命令与 ACK 未跨越 session、许可或 backend 身份边界。"""

    session = probe.session
    authorization = probe.authorization
    permit = probe.permit
    readiness = probe.readiness
    if any(value is None for value in (session, authorization, permit, readiness)):
        return ["命令链验证时 session、authorization、permit 或 readiness 缺失"]
    assert session is not None
    assert authorization is not None
    assert permit is not None
    assert readiness is not None
    run_id = uuid_from_msg(session.context.run_id)
    channel_id = uuid_from_msg(session.context.channel_session_id)
    expected_authorization_id = uuid_from_msg(authorization.lease.lease_id)
    expected_permit_id = uuid_from_msg(permit.lease.lease_id)
    expected_readiness_id = uuid_from_msg(readiness.lease.lease_id)
    expected_backend_id = uuid_from_msg(probe.capabilities.metadata.backend_session_id)
    issues: list[str] = []
    if any(
        value.int == 0
        for value in (
            expected_authorization_id,
            expected_permit_id,
            expected_readiness_id,
            expected_backend_id,
        )
    ):
        return ["当前 authorization、permit、readiness 或 backend 身份为零 UUID"]

    candidates = {
        uuid_from_msg(item.metadata.command_id): item
        for item in probe.command_candidates
        if uuid_from_msg(item.metadata.command_id).int != 0
    }
    selected = {
        uuid_from_msg(item.metadata.command_id): item
        for item in probe.command_selected
        if uuid_from_msg(item.metadata.command_id).int != 0
    }
    for command, ack in pairs:
        command_id = uuid_from_msg(command.metadata.command_id)
        selected_item = selected.get(uuid_from_msg(command.selected_command_id))
        candidate_item = candidates.get(uuid_from_msg(command.origin_command_id))
        if selected_item is None or candidate_item is None:
            issues.append(f"命令 {command_id} 缺少 candidate 或 selected 关联")
            continue
        for name, item, context, freshness in (
            ("candidate", candidate_item, candidate_item.metadata.context, candidate_item.freshness),
            ("selected", selected_item, selected_item.metadata.context, selected_item.freshness),
            ("authorized", command, command.metadata.context, command.freshness),
        ):
            if not _epoch_matches(context, run_id, channel_id):
                issues.append(f"命令 {command_id} 的 {name} run/channel 不匹配")
            if not (
                time_from_msg(freshness.generated_stamp) > 0
                and freshness_time_quality_valid(freshness)
                and _sim_time_quality_valid(
                    freshness.time_quality,
                    time_from_msg(freshness.generated_stamp),
                )
            ):
                issues.append(f"命令 {command_id} 的 {name} source timestamp/time quality 无效")
        if candidate_item.metadata.context.source != "trajectory_controller":
            issues.append(f"命令 {command_id} 的 candidate 来源不是 trajectory_controller")
        if selected_item.selected_source != "trajectory_controller":
            issues.append(f"命令 {command_id} 的 selected 来源不是 trajectory_controller")
        if (
            uuid_from_msg(candidate_item.target_backend_session_id) != expected_backend_id
            or uuid_from_msg(selected_item.target_backend_session_id) != expected_backend_id
            or uuid_from_msg(command.target_backend_session_id) != expected_backend_id
            or uuid_from_msg(ack.backend_session_id) != expected_backend_id
        ):
            issues.append(f"命令 {command_id} 跨越了 vehicle backend session")
        if (
            uuid_from_msg(candidate_item.execution_authorization_id)
            != expected_authorization_id
            or uuid_from_msg(selected_item.execution_authorization_id)
            != expected_authorization_id
            or uuid_from_msg(command.execution_authorization_id)
            != expected_authorization_id
        ):
            issues.append(f"命令 {command_id} 的 execution authorization 不匹配")
        if (
            uuid_from_msg(command.safety_permit_id) != expected_permit_id
            or uuid_from_msg(command.readiness_lease_id) != expected_readiness_id
        ):
            issues.append(f"命令 {command_id} 的 safety permit 或 readiness lease 不匹配")
        if not _epoch_matches(ack.context, run_id, channel_id):
            issues.append(f"命令 {command_id} 的 ACK run/channel 不匹配")
        if time_from_msg(ack.stamp) <= 0:
            issues.append(f"命令 {command_id} 的 ACK source stamp 无效")
    return issues


def main() -> int:
    rclpy.init()
    probe = NavigationProbe()
    try:
        probe.spin_until_stable(
            lambda: _ready(probe) and probe.action_client.server_is_ready(),
            30.0,
            0.5,
            "session、readiness、安全许可、车辆状态和导航 Action",
        )
        assert probe.localization is not None
        start_x = probe.localization.pose.pose.position.x
        probe.reset_navigation_evidence()
        goal_future = probe.action_client.send_goal_async(
            _goal(probe),
            feedback_callback=lambda item: probe.feedback.append(item.feedback),
        )
        probe.spin_until(lambda: goal_future.done(), 5.0, "导航 Goal 响应")
        goal_handle = goal_future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError("导航 Goal 被 ActionServer 拒绝")

        result_future = goal_handle.get_result_async()
        probe.spin_until(lambda: result_future.done(), 25.0, "导航 Action 结果")
        result = result_future.result().result
        if result.outcome != NavigateToPose.Result.COMPLETED:
            raise RuntimeError(
                "导航未完成: "
                f"outcome={result.outcome}, "
                f"status={result.status.code.domain}/{result.status.code.code}, "
                f"detail={result.status.detail}; "
                f"terminal_motion={probe.terminal_motion_summary(result)}; "
                f"command_window={probe.command_window_summary()}"
            )
        if not result.status.success:
            raise RuntimeError("导航结果 outcome=COMPLETED 但 status.success=false")

        # Action 完成后继续等待本次运动命令与最终 STOP 都取得同 backend
        # session 的 APPLIED ACK，避免由启动期或其他来源的 ACK 误满足 smoke。
        probe.spin_until(
            lambda: _has_linked_motion_and_stop(probe)
            and any(abs(item.linear.x) < 1e-3 for item in probe.cmd_vel[-8:]),
            3.0,
            "导航运动命令、最终 STOP 及其 APPLIED ACK",
        )
        candidates = probe.command_candidates
        selected = probe.command_selected
        authorized = probe.command_authorized
        acks = probe.command_acks
        odometry = probe.odometry
        cmd_vel = probe.cmd_vel
        if not candidates:
            raise RuntimeError("没有观察到 trajectory_controller 候选命令")
        if not selected:
            raise RuntimeError("没有观察到 command_arbiter 选中命令")
        if not authorized:
            raise RuntimeError("没有观察到 safety_gate 授权命令")
        if not any(item.selected_source == "trajectory_controller" for item in selected):
            raise RuntimeError("选中命令来源不是 trajectory_controller")
        if not any(item.linear.x > 0.05 for item in cmd_vel):
            raise RuntimeError("Gazebo 没有收到正向 cmd_vel")
        if not any(abs(item.linear.x) < 1e-3 for item in cmd_vel[-8:]):
            raise RuntimeError("导航结束后没有观察到零速收口命令")
        if not odometry:
            raise RuntimeError("没有观察到轮速里程计")
        end_x = odometry[-1].pose.pose.position.x
        if end_x - start_x < 0.15:
            raise RuntimeError(
                f"轮速里程计没有体现车辆前进: start_x={start_x:.3f}, end_x={end_x:.3f}"
            )
        if result.has_error_metrics and (
            not math.isfinite(result.position_error_m)
            or result.position_error_m > 0.10 + 1e-3
        ):
            raise RuntimeError(
                f"导航末端位置误差超出探针容差: {result.position_error_m:.3f} m"
            )

        linked_pairs = _linked_applied_pairs(candidates, selected, authorized, acks)
        movement_pairs = [
            pair
            for pair in linked_pairs
            if (
                pair[0].command.longitudinal_mode
                == VehicleMotionCommand.LONGITUDINAL_SPEED
                and pair[0].command.target_speed_mps > 0.05
            )
        ]
        stop_pairs = [
            pair
            for pair in linked_pairs
            if pair[0].command.longitudinal_mode
            == VehicleMotionCommand.LONGITUDINAL_STOP
        ]
        if not movement_pairs:
            raise RuntimeError("正向授权命令无法连续关联到本次 candidate、selected 和 APPLIED ACK")
        if not stop_pairs:
            raise RuntimeError("最终 STOP 无法连续关联到本次 candidate、selected 和 APPLIED ACK")
        assert probe.capabilities is not None
        expected_backend_id = uuid_from_msg(
            probe.capabilities.metadata.backend_session_id
        )
        if expected_backend_id.int == 0:
            raise RuntimeError("vehicle/capabilities backend_session_id 为零 UUID")
        for command, ack in (movement_pairs[-1], stop_pairs[-1]):
            if (
                uuid_from_msg(command.target_backend_session_id) != expected_backend_id
                or uuid_from_msg(ack.backend_session_id) != expected_backend_id
            ):
                raise RuntimeError("授权命令、ACK 与当前 vehicle backend session 不一致")
        command_chain_issues = _command_chain_contract_issues(probe, linked_pairs)
        if command_chain_issues:
            raise RuntimeError(
                "命令链 session/lease/time-quality 契约失败: "
                + " | ".join(command_chain_issues)
            )

        print("navigation_action_completed=True")
        print("trajectory_candidate_observed=True")
        print("arbiter_selected_observed=True")
        print("safety_authorized_observed=True")
        print("backend_applied_ack=True")
        print("backend_applied_ack_linked=True")
        print("final_stop_ack_linked=True")
        print("backend_session_continuity=True")
        print("runtime_snapshot_contract=True")
        print("runtime_snapshot_stable_before_goal=True")
        print("command_chain_identity_contract=True")
        print("gazebo_forward_cmd_vel=True")
        print("wheel_odometry_advanced=True")
        print("navigation_stop_output=True")
        print("p1_gazebo_navigation_smoke=PASS")
        print("evidence_scope=synthetic_fixture_sil_only")
        return 0
    finally:
        probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
