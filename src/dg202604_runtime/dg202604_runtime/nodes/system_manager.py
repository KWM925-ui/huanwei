"""Supervised P1 Lifecycle coordinator and fail-closed readiness publisher."""

from __future__ import annotations

import copy
import uuid
from pathlib import Path

import rclpy
from dg202604_interfaces.msg import ClockStatus, SystemReadiness, TransportSessionState
from lifecycle_msgs.msg import State as LifecycleState
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.clock import Clock, ClockType
from rclpy.node import Node

from ..core.identity_clock import (
    ZERO_UUID,
    ClockSnapshot,
    ClockState,
    IdentitySnapshot,
    MonotonicMessageGuard,
    SessionState,
)
from ..core.profile import ProfileConfig, ProfileError
from ..core.readiness import ComponentEvidence, ReadinessGate
from .common import (
    duration_to_ns,
    freshness_time_quality_valid,
    lease_qos,
    package_profile_paths,
    set_context,
    set_freshness,
    set_result,
    spin_node_until_shutdown,
    time_from_msg,
    uuid_from_msg,
    uuid_to_msg,
)


class SystemManager(Node):
    """Coordinate the two infrastructure Lifecycle nodes and publish readiness.

    The phase machine is deliberately small and explicit: configure/activate
    session_manager first, then clock_monitor, then publish fail-closed
    readiness. It does not own run/session IDs and it never turns ACTIVE into
    motion permission by itself.
    """

    def __init__(self) -> None:
        super().__init__("system_manager")
        _, profile_path, lock_path = package_profile_paths()
        self.declare_parameter("profile_path", str(profile_path))
        self.declare_parameter("profile_lock_path", str(lock_path))
        # P1-01 uses the same coordinator without starting downstream
        # backends. Keeping this as an explicit launch parameter prevents the
        # coordinator from waiting forever for services that are intentionally
        # absent in the infrastructure-only gate.
        self.declare_parameter("enable_backends", True)
        # 隔离导航夹具不启动 mission_supervisor，以避免与 synthetic mission/state
        # 输入争抢同一权威 topic；正式部署保持默认 True。
        self.declare_parameter("enable_mission_supervisor", True)
        # Smoke 编排可显式省略不参与当前导航闭环的下游生命周期节点。
        # 正式部署默认全部启用；省略节点只改变编排集合，不改变任何安全
        # 判定或车辆命令链契约。
        self.declare_parameter("enable_work_safety_interlock", True)
        self.declare_parameter("enable_plan_store", True)
        self.declare_parameter("enable_task_executor", True)
        # 只给隔离的 SIL 集成测试开放外部组件证据入口。正式部署默认空字符串，
        # 因此不会因为测试夹具存在而绕过真实组件的就绪证明。
        self.declare_parameter("readiness_fixture_topic", "")
        # launch_ros may declare this standard parameter from the launch
        # override before the constructor runs. Do not declare it twice.
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)
        self._profile: ProfileConfig | None = None
        self._profile_error: str | None = None
        try:
            if self.get_parameter("use_sim_time").value is not True:
                raise ProfileError("P1 requires use_sim_time=true")
            self._profile = ProfileConfig.load(
                package_profile_paths()[0],
                Path(self.get_parameter("profile_path").value),
                Path(self.get_parameter("profile_lock_path").value),
            )
        except ProfileError as exc:
            self._profile_error = str(exc)
            self.get_logger().error(f"system_manager configuration rejected: {exc}")

        self._publisher = self.create_publisher(
            SystemReadiness,
            "system/readiness",
            lease_qos(deadline_ms=400, lifespan_ms=200),
        )
        self._session_subscription = self.create_subscription(
            TransportSessionState,
            "transport/session_state",
            self._on_session,
            lease_qos(deadline_ms=200, lifespan_ms=100),
        )
        self._clock_subscription = self.create_subscription(
            ClockStatus,
            "system/clock_status",
            self._on_clock_status,
            lease_qos(deadline_ms=200, lifespan_ms=100),
        )
        self._readiness_fixture_topic = str(
            self.get_parameter("readiness_fixture_topic").value
        ).strip()
        self._readiness_fixture_subscription = None
        if self._readiness_fixture_topic:
            # 夹具发布的是独立输入 topic；/system/readiness 仍只由本节点发布。
            self._readiness_fixture_subscription = self.create_subscription(
                SystemReadiness,
                self._readiness_fixture_topic,
                self._on_readiness_fixture,
                lease_qos(deadline_ms=400, lifespan_ms=200),
            )
        self._change_clients = {
            name: self.create_client(ChangeState, f"{name}/change_state")
            for name in (
                "session_manager",
                "clock_monitor",
                "sim_vehicle_backend",
                "sim_work_backend",
                "safety_monitor",
                "command_arbiter",
                "safety_gate",
                "work_safety_interlock",
                "immutable_plan_store",
                "trajectory_controller",
                "navigation_executor",
                "task_executor",
                "mission_supervisor",
            )
        }
        self._state_clients = {
            name: self.create_client(GetState, f"{name}/get_state")
            for name in (
                "session_manager",
                "clock_monitor",
                "sim_vehicle_backend",
                "sim_work_backend",
                "safety_monitor",
                "command_arbiter",
                "safety_gate",
                "work_safety_interlock",
                "immutable_plan_store",
                "trajectory_controller",
                "navigation_executor",
                "task_executor",
                "mission_supervisor",
            )
        }
        backend_nodes = (
            "sim_vehicle_backend",
            "sim_work_backend",
            "safety_monitor",
            "command_arbiter",
            "safety_gate",
            "work_safety_interlock",
            "immutable_plan_store",
            "trajectory_controller",
            "navigation_executor",
            "task_executor",
            "mission_supervisor",
        )
        if not bool(self.get_parameter("enable_backends").value):
            self._backend_nodes = ()
        else:
            enabled = set(backend_nodes)
            if not bool(self.get_parameter("enable_mission_supervisor").value):
                enabled.discard("mission_supervisor")
            if not bool(self.get_parameter("enable_work_safety_interlock").value):
                enabled.discard("work_safety_interlock")
            if not bool(self.get_parameter("enable_plan_store").value):
                enabled.discard("immutable_plan_store")
            if not bool(self.get_parameter("enable_task_executor").value):
                enabled.discard("task_executor")
            # Keep the reviewed activation order even when smoke omits optional
            # nodes; no replacement readiness evidence is created here.
            self._backend_nodes = tuple(name for name in backend_nodes if name in enabled)
        self._backend_index = 0
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._timer = self.create_timer(0.05, self._tick, clock=self._steady_clock)
        self._session_message: TransportSessionState | None = None
        self._clock_message: ClockStatus | None = None
        self._session_received_steady_ns: int | None = None
        self._clock_received_steady_ns: int | None = None
        self._readiness_fixture: SystemReadiness | None = None
        self._readiness_fixture_received_steady_ns: int | None = None
        self._phase = "START_SESSION"
        self._pending = False
        self._producer_boot_id = uuid.uuid4()
        self._sequence = 0
        self._lease_id: uuid.UUID | None = None
        self._lease_session_id: uuid.UUID | None = None
        self._fault_run_rotation = False
        self._after_configure: tuple[str, str] | None = None
        # 三条缓存输入各自绑定其生产者 boot/sequence。不能用一个全局
        # sequence，因为 session_manager、clock_monitor 和测试夹具是不同
        # 的发布者；每条流仍要求会话变化后旧组合永久退休。
        self._session_message_guard = MonotonicMessageGuard()
        self._clock_message_guard = MonotonicMessageGuard()
        self._fixture_message_guard = MonotonicMessageGuard()

    def _on_session(self, message: TransportSessionState) -> None:
        authority_boot_id = uuid_from_msg(message.context.producer_boot_id)
        sequence = int(message.context.sequence)
        raw_epoch = (
            uuid_from_msg(message.context.run_id),
            uuid_from_msg(message.context.channel_session_id),
        )
        if not self._session_message_guard.accept(authority_boot_id, sequence, raw_epoch):
            # authority producer 重启却未轮换 channel 时，旧缓存不能继续
            # 证明 readiness；清空后等待真正的新 session。
            if self._session_message_guard.same_epoch_restart(authority_boot_id, raw_epoch):
                self._session_message_guard.retire_current_epoch()
                self._session_message = None
                self._session_received_steady_ns = None
                self._clock_message = None
                self._clock_received_steady_ns = None
                self._readiness_fixture = None
                self._readiness_fixture_received_steady_ns = None
            return
        self._session_message = message
        self._session_received_steady_ns = self._steady_clock.now().nanoseconds
        session_id = uuid_from_msg(message.context.channel_session_id)
        if session_id != self._lease_session_id:
            self._lease_session_id = session_id
            self._lease_id = uuid.uuid4()

    def _on_clock_status(self, message: ClockStatus) -> None:
        producer_boot_id = uuid_from_msg(message.context.producer_boot_id)
        sequence = int(message.context.sequence)
        raw_epoch = (
            uuid_from_msg(message.context.run_id),
            uuid_from_msg(message.context.channel_session_id),
        )
        if not self._clock_message_guard.accept(producer_boot_id, sequence, raw_epoch):
            if self._clock_message_guard.same_epoch_restart(producer_boot_id, raw_epoch):
                self._clock_message_guard.retire_current_epoch()
                # clock_monitor 重启后必须先完成 session/channel 轮换；旧
                # HEALTHY 不得在等待期间继续满足 readiness。
                self._clock_message = None
                self._clock_received_steady_ns = None
            return
        self._clock_message = message
        self._clock_received_steady_ns = self._steady_clock.now().nanoseconds

    def _on_readiness_fixture(self, message: SystemReadiness) -> None:
        """缓存明确标记的测试证据，不把夹具变成第二个 readiness 发布者。"""

        context = message.lease.context
        producer_boot_id = uuid_from_msg(context.producer_boot_id)
        sequence = int(context.sequence)
        raw_epoch = (
            uuid_from_msg(context.run_id),
            uuid_from_msg(context.channel_session_id),
        )
        if not self._fixture_message_guard.accept(producer_boot_id, sequence, raw_epoch):
            if self._fixture_message_guard.same_epoch_restart(producer_boot_id, raw_epoch):
                self._fixture_message_guard.retire_current_epoch()
                self._readiness_fixture = None
                self._readiness_fixture_received_steady_ns = None
            return
        self._readiness_fixture = copy.deepcopy(message)
        self._readiness_fixture_received_steady_ns = self._steady_clock.now().nanoseconds
    def _tick(self) -> None:
        # The phase machine has three deliberate outcomes:
        #   START_SESSION -> START_CLOCK -> RUNNING: normal startup.
        #   RUNNING -> FAULT_* -> RUNNING: clock fault recovery after the
        #       required session/channel rotation and fresh clock evidence.
        #   any failed service transition -> BLOCKED: readiness stays denied.
        # Service calls are asynchronous, so the timer advances one phase at a
        # time and never starts competing Lifecycle transitions.
        if self._profile_error is not None:
            return
        if self._pending:
            self._publish_readiness()
            return
        if self._phase == "START_SESSION":
            self._ensure_session_ready_for_startup()
        elif self._phase == "START_CLOCK":
            self._ensure_active("clock_monitor", "START_BACKENDS")
        elif self._phase == "START_BACKENDS":
            self._ensure_next_backend_active()
            # A profile may be launched with only the infrastructure nodes
            # (for example, the P1-01 restart probe). Keep publishing a
            # coherent denial while optional downstream services are absent;
            # never turn a missing backend into a startup deadlock.
            self._publish_readiness()
        elif self._phase == "BACKEND_READY":
            self._backend_index += 1
            self._phase = "START_BACKENDS"
            self._publish_readiness()
        elif self._phase == "RUNNING":
            if self._fault_requires_rotation():
                self._fault_run_rotation = self._clock_message.run_rotation_required if self._clock_message else False
                self._phase = "FAULT_CLOCK_DEACTIVATE"
                self._change("clock_monitor", Transition.TRANSITION_DEACTIVATE, "FAULT_SESSION_DEACTIVATE")
            else:
                self._publish_readiness()
        elif self._phase == "FAULT_SESSION_DEACTIVATE":
            self._change("session_manager", Transition.TRANSITION_DEACTIVATE, "FAULT_SESSION_CLEANUP")
        elif self._phase == "FAULT_SESSION_CLEANUP":
            if self._fault_run_rotation:
                self._change("session_manager", Transition.TRANSITION_CLEANUP, "FAULT_SESSION_CONFIGURE")
            else:
                self._change("session_manager", Transition.TRANSITION_ACTIVATE, "FAULT_CLOCK_ACTIVATE")
        elif self._phase == "FAULT_SESSION_CONFIGURE":
            self._change("session_manager", Transition.TRANSITION_CONFIGURE, "FAULT_SESSION_ACTIVATE")
        elif self._phase == "FAULT_SESSION_ACTIVATE":
            self._change("session_manager", Transition.TRANSITION_ACTIVATE, "FAULT_CLOCK_ACTIVATE")
        elif self._phase == "FAULT_CLOCK_ACTIVATE":
            self._change("clock_monitor", Transition.TRANSITION_ACTIVATE, "RUNNING")
        elif self._phase == "BLOCKED":
            self._publish_readiness()

    def _ensure_active(self, node_name: str, next_phase: str) -> None:
        # LifecycleNode exposes state through GetState; no private rclpy state
        # machine is accessed here.
        client = self._state_clients[node_name]
        if not client.service_is_ready():
            return
        future = client.call_async(GetState.Request())
        self._pending = True

        def done(result) -> None:
            self._pending = False
            try:
                state_id = result.result().current_state.id
            except Exception as exc:  # noqa: BLE001
                self._block(f"{node_name} get_state failed: {exc}")
                return
            if state_id == LifecycleState.PRIMARY_STATE_ACTIVE:
                self._phase = next_phase
            elif state_id == LifecycleState.PRIMARY_STATE_INACTIVE:
                self._change(node_name, Transition.TRANSITION_ACTIVATE, next_phase)
            elif state_id == LifecycleState.PRIMARY_STATE_UNCONFIGURED:
                self._change(node_name, Transition.TRANSITION_CONFIGURE, f"CONFIGURED_{node_name}")
                self._after_configure = (node_name, next_phase)
            else:
                self._block(f"{node_name} is not configurable: lifecycle_state={state_id}")

        future.add_done_callback(done)

    def _ensure_next_backend_active(self) -> None:
        """Activate each backend only after session and clock are usable."""
        if self._backend_index >= len(self._backend_nodes):
            self._phase = "RUNNING"
            return
        self._ensure_active(self._backend_nodes[self._backend_index], "BACKEND_READY")

    def _ensure_session_ready_for_startup(self) -> None:
        """Configure the authority and rotate its channel on coordinator restart."""
        client = self._state_clients["session_manager"]
        if not client.service_is_ready():
            return
        future = client.call_async(GetState.Request())
        self._pending = True

        def done(result) -> None:
            self._pending = False
            try:
                state_id = result.result().current_state.id
            except Exception as exc:  # noqa: BLE001
                self._block(f"session_manager get_state failed: {exc}")
                return
            if state_id == LifecycleState.PRIMARY_STATE_ACTIVE:
                # Deactivate/activate invokes the session manager's own
                # rotation rule; this coordinator never mints the ID itself.
                self._change("session_manager", Transition.TRANSITION_DEACTIVATE, "START_SESSION_REACTIVATE")
            elif state_id == LifecycleState.PRIMARY_STATE_INACTIVE:
                self._change("session_manager", Transition.TRANSITION_ACTIVATE, "START_CLOCK")
            elif state_id == LifecycleState.PRIMARY_STATE_UNCONFIGURED:
                self._change("session_manager", Transition.TRANSITION_CONFIGURE, "CONFIGURED_session_manager")
                self._after_configure = ("session_manager", "START_CLOCK")
            else:
                self._block(f"session_manager is not configurable: lifecycle_state={state_id}")

        future.add_done_callback(done)

    def _change(self, node_name: str, transition_id: int, next_phase: str) -> None:
        # All transitions are initiated here so launch and nodes do not race to
        # configure or activate the same component.
        client = self._change_clients[node_name]
        if not client.service_is_ready():
            return
        request = ChangeState.Request()
        request.transition.id = transition_id
        future = client.call_async(request)
        self._pending = True

        def done(result) -> None:
            self._pending = False
            try:
                if not result.result().success:
                    raise RuntimeError(f"transition {transition_id} rejected")
            except Exception as exc:  # noqa: BLE001
                self._block(f"{node_name} transition failed: {exc}")
                return
            if next_phase.startswith("CONFIGURED_"):
                if self._after_configure is None:
                    self._block("missing configure continuation")
                    return
                configured_node, after = self._after_configure
                self._phase = after
                self._change(configured_node, Transition.TRANSITION_ACTIVATE, after)
            elif next_phase == "START_SESSION_REACTIVATE":
                self._change("session_manager", Transition.TRANSITION_ACTIVATE, "START_CLOCK")
            else:
                self._phase = next_phase

        future.add_done_callback(done)

    def _fault_requires_rotation(self) -> bool:
        message = self._clock_message
        return bool(
            message is not None
            and message.channel_session_rotation_required
            and message.context.channel_session_id == (
                self._session_message.context.channel_session_id if self._session_message else None
            )
        )

    def _block(self, detail: str) -> None:
        self.get_logger().error(detail)
        self._phase = "BLOCKED"

    def _publish_readiness(self) -> None:
        # P1-02 supplies backend state/capability topics, but it does not yet
        # supply the safety monitor, command arbiter, safety gate, leases,
        # sensors, navigation, or mission supervisor. Therefore this
        # coordinator must continue to publish a coherent denial: backend
        # lifecycle ACTIVE is evidence of process availability, not permission
        # to move or enable the work device.
        if self._profile is None or self._session_message is None:
            return
        session = self._session_message
        run_id = uuid_from_msg(session.context.run_id)
        # The authority boot ID identifies the session epoch used for matching;
        # the outgoing readiness message below uses system_manager's own boot ID.
        authority_boot_id = uuid_from_msg(session.context.producer_boot_id)
        channel_session_id = uuid_from_msg(session.context.channel_session_id)
        session_fresh = self._lease_message_fresh(
            self._session_received_steady_ns,
            max_age_ns=100_000_000,
        )
        identity = IdentitySnapshot(
            run_id=run_id,
            producer_boot_id=authority_boot_id,
            channel_session_id=channel_session_id,
            run_generation=1,
            session_generation=1,
            state=(
                SessionState.READY
                if session_fresh and session.state == TransportSessionState.READY
                else SessionState.INVALIDATED
            ),
            reason="transport_session_state" if session_fresh else "transport_session_state_stale",
        )
        clock = self._clock_snapshot(identity)
        fixture_evidence = self._fixture_evidence(identity)
        decision = ReadinessGate().evaluate(
            self._steady_clock.now().nanoseconds,
            self._profile,
            identity,
            clock,
            fixture_evidence,
        )
        self._sequence += 1
        now_ns = self.get_clock().now().nanoseconds
        message = SystemReadiness()
        lease_context = message.lease.context
        set_context(
            lease_context,
            run_id=run_id,
            producer_boot_id=self._producer_boot_id,
            channel_session_id=channel_session_id,
            sequence=self._sequence,
            source="system_manager",
        )
        message.lease.lease_id = uuid_to_msg(self._lease_id or uuid.uuid4())
        set_freshness(message.lease.freshness, stamp_ns=now_ns, max_age_ms=200, valid_for_ms=600, sim_time=True)
        message.profile = SystemReadiness.PROFILE_PC_SIL
        message.config_version = self._profile.config_version
        message.config_hash = self._profile.config_hash
        fixture = self._readiness_fixture if fixture_evidence else None
        message.components = copy.deepcopy(fixture.components) if fixture is not None else []
        message.tf_complete = bool(fixture.tf_complete) if fixture is not None else False
        message.time_mode_consistent = bool(
            self._clock_message is not None
            and self._clock_message.use_sim_time
            and self._clock_message.logical_authority_count == 1
            and self._clock_message.state == ClockStatus.HEALTHY
        )
        message.backend_sessions_ready = (
            bool(fixture.backend_sessions_ready) if fixture is not None else False
        )
        message.capabilities_verified = (
            bool(fixture.capabilities_verified) if fixture is not None else False
        )
        message.can_accept_start = decision.can_accept_start
        message.motion_ready = decision.motion_ready
        message.work_ready = decision.work_ready
        domain, code = _split_result_code(decision.status_code)
        set_result(message.status, success=decision.can_accept_start, domain=domain, code=code,
                   detail=",".join(decision.blocking_components) or decision.status_code)
        self._publisher.publish(message)

    def _fixture_evidence(
        self, identity: IdentitySnapshot
    ) -> tuple[ComponentEvidence, ...]:
        """只接受带明确 synthetic 标记且仍新鲜的隔离测试组件证据。

        该入口不会在正式 launch 中生效；没有显式 topic、测试标记、当前
        session 和 profile hash 时，readiness 必须继续按缺证据处理。
        """

        fixture = self._readiness_fixture
        received = self._readiness_fixture_received_steady_ns
        profile = self._profile
        if (
            not self._readiness_fixture_topic
            or fixture is None
            or received is None
            or profile is None
        ):
            return ()
        now_steady = self._steady_clock.now().nanoseconds
        if (
            received > now_steady
            or now_steady - received > profile.readiness_max_origin_age_ns
        ):
            return ()
        context = fixture.lease.context
        try:
            fixture_run_id = uuid_from_msg(context.run_id)
            fixture_channel_id = uuid_from_msg(context.channel_session_id)
            fixture_lease_id = uuid_from_msg(fixture.lease.lease_id)
        except (TypeError, ValueError):
            return ()
        if (
            context.source != "synthetic_fixture"
            or not context.has_test_id
            or context.test_id != "synthetic_fixture"
            or fixture.profile != SystemReadiness.PROFILE_PC_SIL
            or fixture.config_version != profile.config_version
            or fixture.config_hash != profile.config_hash
            or fixture_run_id != identity.run_id
            or fixture_channel_id != identity.channel_session_id
            or fixture_lease_id == ZERO_UUID
            or fixture.lease.revoked
            or not fixture.status.success
            or not fixture.tf_complete
            or not fixture.backend_sessions_ready
            or not fixture.capabilities_verified
        ):
            return ()
        freshness = fixture.lease.freshness
        generated_ns = time_from_msg(freshness.generated_stamp)
        max_age_ns = duration_to_ns(freshness.max_transport_age)
        valid_for_ns = duration_to_ns(freshness.valid_for)
        now_ros = self.get_clock().now().nanoseconds
        if (
            not freshness_time_quality_valid(freshness)
            or generated_ns <= 0
            or max_age_ns <= 0
            or valid_for_ns <= 0
            or now_ros < generated_ns
            or now_ros - generated_ns
            > min(max_age_ns, profile.readiness_max_origin_age_ns)
            or now_steady - received
            > min(valid_for_ns, profile.readiness_max_origin_age_ns)
        ):
            return ()

        evidence: list[ComponentEvidence] = []
        for item in fixture.components:
            name = str(item.component_name).strip()
            if not name:
                return ()
            data_age_ns = duration_to_ns(item.data_age)
            if data_age_ns < 0 or data_age_ns > profile.readiness_max_origin_age_ns:
                return ()
            evidence.append(
                ComponentEvidence(
                    name=name,
                    lifecycle_state=_lifecycle_state_name(item),
                    observed_steady_ns=received - data_age_ns,
                    max_age_ns=profile.readiness_max_origin_age_ns,
                    config_hash=profile.config_hash,
                    run_id=identity.run_id,
                    channel_session_id=identity.channel_session_id,
                    fresh=bool(item.fresh),
                    capabilities_verified=bool(item.capabilities_verified),
                    ready=bool(item.ready and item.status.success),
                )
            )
        return tuple(evidence)

    def _clock_snapshot(self, identity: IdentitySnapshot) -> ClockSnapshot | None:
        # A ClockStatus from another run/session is never allowed to satisfy the
        # readiness gate, even if its state field says HEALTHY.
        message = self._clock_message
        if message is None:
            return None
        if not self._lease_message_fresh(self._clock_received_steady_ns, max_age_ns=100_000_000):
            return None
        if message.context.run_id != self._session_message.context.run_id:
            return None
        if message.context.channel_session_id != self._session_message.context.channel_session_id:
            return None
        state_map = {
            ClockStatus.WAITING_FOR_ADVANCE: ClockState.WAITING_FOR_ADVANCE,
            ClockStatus.HEALTHY: ClockState.HEALTHY,
            ClockStatus.STALL_LATCHED: ClockState.STALL_LATCHED,
            ClockStatus.BACKJUMP_LATCHED: ClockState.BACKJUMP_LATCHED,
            ClockStatus.MODE_INVALID: ClockState.MODE_INVALID,
        }
        state = state_map.get(message.state, ClockState.MODE_INVALID)
        if message.logical_authority_count != 1 or not message.steady_watchdog_healthy:
            state = ClockState.MODE_INVALID
        return ClockSnapshot(state, None, None, "clock_status")

    def _lease_message_fresh(self, received_steady_ns: int | None, *, max_age_ns: int) -> bool:
        """Validate receipt age with steady time; ROS time may be paused."""
        if received_steady_ns is None:
            return False
        age_ns = self._steady_clock.now().nanoseconds - received_steady_ns
        return 0 <= age_ns <= max_age_ns


def _lifecycle_state_name(item) -> str:
    """将 ComponentReadiness 的 lifecycle 数字归一为核心层状态名。"""

    state_id = int(item.lifecycle_state.id)
    if state_id == LifecycleState.PRIMARY_STATE_ACTIVE:
        return "ACTIVE"
    if state_id == LifecycleState.PRIMARY_STATE_INACTIVE:
        return "INACTIVE"
    if state_id == LifecycleState.PRIMARY_STATE_UNCONFIGURED:
        return "UNCONFIGURED"
    if state_id == LifecycleState.PRIMARY_STATE_FINALIZED:
        return "FINALIZED"
    return "UNKNOWN"


def _split_result_code(value: str) -> tuple[str, int]:
    return {
        "INTERFACE/REGISTRY_MISMATCH": ("INTERFACE", 4),
        "TRANSPORT/SESSION_CLOSED": ("TRANSPORT", 1),
        "TRANSPORT/TIME_UNCERTAIN": ("TRANSPORT", 5),
        "COMMON/NOT_READY": ("COMMON", 2),
        "COMMON/OK": ("COMMON", 0),
    }.get(value, ("COMMON", 2))


def main(args=None) -> None:
    rclpy.init(args=args)
    spin_node_until_shutdown(SystemManager())


if __name__ == "__main__":
    main()
