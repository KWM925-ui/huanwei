"""Lifecycle clock monitor with an explicit, session-bound health lease."""

from __future__ import annotations

import uuid
from pathlib import Path

import rclpy
from dg202604_interfaces.msg import ClockStatus, TransportSessionState
from rclpy.clock import Clock, ClockType
from rclpy.lifecycle import LifecycleNode, State, TransitionCallbackReturn
from rosgraph_msgs.msg import Clock as ClockMessage

from ..core.identity_clock import (
    ClockGuard,
    ClockState,
    IdentitySnapshot,
    MonotonicMessageGuard,
    SessionState,
)
from ..core.profile import ProfileConfig, ProfileError
from .common import (
    clock_qos,
    lease_qos,
    package_profile_paths,
    set_context,
    set_freshness,
    set_result,
    spin_node_until_shutdown,
    uuid_from_msg,
)


class ClockMonitor(LifecycleNode):
    """Validate the P1 /clock stream and publish a session-bound ClockStatus.

    ``Lifecycle ACTIVE`` only means this process is running. ClockStatus is the
    separate evidence that /clock is advancing, has one authority, and has not
    triggered a latched stall or backward-jump fault.
    """

    def __init__(self) -> None:
        super().__init__("clock_monitor", enable_communication_interface=True)
        _, profile_path, lock_path = package_profile_paths()
        self.declare_parameter("profile_path", str(profile_path))
        self.declare_parameter("profile_lock_path", str(lock_path))
        # launch_ros may declare this standard parameter from the launch
        # override before the constructor runs. Do not declare it twice.
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)
        # 仅供显式 paused-SIL 编排使用。宽限期间时钟仍报告
        # WAITING_FOR_ADVANCE，绝不会产生 readiness 或运动许可。
        self.declare_parameter("startup_grace_s", 5.0)
        self._profile: ProfileConfig | None = None
        self._guard: ClockGuard | None = None
        self._identity: IdentitySnapshot | None = None
        self._publisher = None
        self._clock_subscription = None
        self._session_subscription = None
        self._timer = None
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._sequence = 0
        self._active = False
        self._activated_steady_ns: int | None = None
        self._startup_grace_ns = 0
        # producer 重启且旧 session 被退休后，ClockGuard 的旧观测也必须
        # 明确清除。该标志一直保持到收到可接受的新 session 并完成重置，
        # 防止 ``_identity=None`` 让后续 session 误走首次启动分支。
        self._clock_guard_reset_required = False
        # Every publishing process owns its own boot ID. The session manager's
        # boot ID is never copied into a clock_monitor message.
        self._producer_boot_id = uuid.uuid4()
        # 仅记录 ClockGuard/authority 状态的变化，帮助定位仿真启动和
        # session 轮换顺序；诊断不参与时钟或安全判定。
        self._last_diagnostic_state: tuple[object, int, int, int] | None = None
        # session_manager 是本节点唯一的会话 authority。对其输入也做
        # boot/sequence 过滤，避免延迟旧心跳回滚 ClockGuard 的 identity。
        self._session_message_guard = MonotonicMessageGuard()

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        # The explicit /clock subscription is intentional: rclpy's time source
        # updates node time, but it does not provide our safety-latch semantics.
        try:
            if self.get_parameter("use_sim_time").value is not True:
                raise ProfileError("P1 requires use_sim_time=true")
            startup_grace_s = float(self.get_parameter("startup_grace_s").value)
            if startup_grace_s < 0.0:
                raise ProfileError("startup_grace_s must be non-negative")
            self._startup_grace_ns = int(startup_grace_s * 1_000_000_000)
            self._profile = ProfileConfig.load(
                package_profile_paths()[0],
                Path(self.get_parameter("profile_path").value),
                Path(self.get_parameter("profile_lock_path").value),
            )
            self._guard = ClockGuard(self._profile.clock_stall_timeout_ns)
            self._clock_guard_reset_required = False
            self._publisher = self.create_lifecycle_publisher(
                ClockStatus,
                "system/clock_status",
                lease_qos(deadline_ms=200, lifespan_ms=100),
            )
            self._clock_subscription = self.create_subscription(
                ClockMessage, "/clock", self._on_clock, clock_qos()
            )
            self._session_subscription = self.create_subscription(
                TransportSessionState,
                "transport/session_state",
                self._on_session,
                lease_qos(deadline_ms=200, lifespan_ms=100),
            )
            self._timer = self.create_timer(0.05, self._check_clock, clock=self._steady_clock)
            return super().on_configure(state)
        except (ProfileError, ValueError, RuntimeError) as exc:
            self.get_logger().error(f"clock_monitor configuration rejected: {exc}")
            return TransitionCallbackReturn.FAILURE

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        result = super().on_activate(state)
        self._active = result == TransitionCallbackReturn.SUCCESS
        if self._active:
            self._activated_steady_ns = self._steady_clock.now().nanoseconds
            self._publish_status()
        return result

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        self._active = False
        self._activated_steady_ns = None
        return super().on_deactivate(state)

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        self._active = False
        self._activated_steady_ns = None
        if self._timer is not None:
            self.destroy_timer(self._timer)
            self._timer = None
        self._publisher = None
        self._session_message_guard.reset()
        self._clock_guard_reset_required = False
        return super().on_cleanup(state)

    def _on_session(self, message: TransportSessionState) -> None:
        # Only the session manager can provide the run/channel IDs. This node
        # combines those IDs with its own producer_boot_id for its output.
        previous = self._identity
        authority_boot_id = uuid_from_msg(message.context.producer_boot_id)
        sequence = int(message.context.sequence)
        raw_epoch = (
            uuid_from_msg(message.context.run_id),
            uuid_from_msg(message.context.channel_session_id),
        )
        if not self._session_message_guard.accept(authority_boot_id, sequence, raw_epoch):
            # 旧/重复 session 只丢弃，不改变现有 ClockGuard 状态；安全消费
            # 者仍会依据当前有效租约和 steady 新鲜度 fail-closed。
            if self._session_message_guard.same_epoch_restart(authority_boot_id, raw_epoch):
                # authority producer 重启但未轮换 session 时，不能继续发布
                # 旧 identity 的 HEALTHY；当前 epoch 退休并等待新会话。
                self._session_message_guard.retire_current_epoch()
                self._identity = None
                self._clock_guard_reset_required = True
            return
        incoming = IdentitySnapshot(
            run_id=uuid_from_msg(message.context.run_id),
            producer_boot_id=self._producer_boot_id,
            channel_session_id=uuid_from_msg(message.context.channel_session_id),
            run_generation=0,
            session_generation=0,
            state=SessionState.READY if message.state == TransportSessionState.READY else SessionState.INVALIDATED,
            reason="transport_session_state",
        )
        if self._guard is not None and incoming.ready:
            session_changed = previous is not None and (
                previous.run_id != incoming.run_id
                or previous.channel_session_id != incoming.channel_session_id
            )
            # ``previous`` 在 producer 重启路径中会被清空；不能因此把
            # 新 session 当成首次启动，否则旧 ClockGuard 观测/锁存会跨
            # session 残留。只有成功重置后才清除该待处理标志。
            reset_required = self._clock_guard_reset_required
            if session_changed or reset_required:
                try:
                    if self._guard.snapshot().state in {
                        ClockState.STALL_LATCHED,
                        ClockState.BACKJUMP_LATCHED,
                        ClockState.MODE_INVALID,
                    }:
                        self._guard.rearm(incoming)
                    else:
                        self._guard.reset_for_new_session(incoming)
                    if reset_required:
                        self._clock_guard_reset_required = False
                except RuntimeError as exc:
                    self.get_logger().warning(f"clock session reset rejected: {exc}")
        self._identity = incoming
        if self._active:
            self._publish_status()

    def _on_clock(self, message: ClockMessage) -> None:
        # Clock samples are observed with the monotonic clock as the watchdog
        # reference; a simulation pause must still cause a safety latch.
        if self._guard is None or self._identity is None or not self._identity.ready:
            return
        stamp_ns = message.clock.sec * 1_000_000_000 + message.clock.nanosec
        steady_ns = self._steady_clock.now().nanoseconds
        self._guard.observe(stamp_ns, steady_ns, self._identity)
        # Do not publish a full ClockStatus for every Gazebo sample.  The
        # steady-clock timer below emits the health lease at 20 Hz, while this
        # callback keeps the guard's per-sample ordering and back-jump checks.
        # A newly latched state is therefore visible within one timer period,
        # still inside the 100 ms consumer freshness contract.

    def _check_clock(self) -> None:
        # This callback runs even when no /clock sample arrives. It is the
        # mechanism that detects a silent simulator rather than only a jump.
        if self._guard is None or self._identity is None or not self._identity.ready:
            return
        now_steady_ns = self._steady_clock.now().nanoseconds
        # paused-SIL 编排可以在节点全部激活后才解除 Gazebo。宽限期间只
        # 保持 WAITING_FOR_ADVANCE，不把“尚未开始仿真”误判为运行期 stall；
        # readiness 和 SafetyPermit 仍然保持拒绝。宽限结束后恢复原有
        # ClockGuard watchdog 和锁存语义。
        if (
            self._activated_steady_ns is not None
            and now_steady_ns - self._activated_steady_ns < self._startup_grace_ns
            and self._guard.snapshot().state is ClockState.WAITING_FOR_ADVANCE
        ):
            self._publish_status()
            return
        self._guard.tick(now_steady_ns, self._identity)
        self._publish_status()

    def _publish_status(self) -> None:
        # A second /clock publisher is a profile error even if the values happen
        # to look valid, because two authorities make time provenance ambiguous.
        if not self._active or self._publisher is None or self._profile is None or self._identity is None:
            return
        if not self._identity.ready or self._guard is None:
            return
        now_ns = self.get_clock().now().nanoseconds
        snapshot = self._guard.snapshot()
        authority_count = self.count_publishers("/clock")
        effective_state = snapshot.state
        if authority_count != 1 and snapshot.state is ClockState.HEALTHY:
            effective_state = ClockState.MODE_INVALID
        diagnostic_state = (
            effective_state,
            snapshot.last_ros_time_ns or 0,
            snapshot.last_steady_time_ns or 0,
            authority_count,
        )
        if (
            self._last_diagnostic_state is None
            or diagnostic_state[0] != self._last_diagnostic_state[0]
            or diagnostic_state[3] != self._last_diagnostic_state[3]
        ):
            self.get_logger().info(
                "clock status transition: "
                f"state={effective_state.value} ros_ns={diagnostic_state[1]} "
                f"steady_ns={diagnostic_state[2]} authorities={authority_count} "
                f"recovery={snapshot.recovery}"
            )
        self._last_diagnostic_state = diagnostic_state
        self._sequence += 1
        message = ClockStatus()
        set_context(
            message.context,
            run_id=self._identity.run_id,
            producer_boot_id=self._identity.producer_boot_id,
            channel_session_id=self._identity.channel_session_id,
            sequence=self._sequence,
            source="clock_monitor",
        )
        set_freshness(message.freshness, stamp_ns=now_ns, max_age_ms=100, valid_for_ms=300, sim_time=True)
        message.state = {
            ClockState.WAITING_FOR_ADVANCE: ClockStatus.WAITING_FOR_ADVANCE,
            ClockState.HEALTHY: ClockStatus.HEALTHY,
            ClockState.STALL_LATCHED: ClockStatus.STALL_LATCHED,
            ClockState.BACKJUMP_LATCHED: ClockStatus.BACKJUMP_LATCHED,
            ClockState.MODE_INVALID: ClockStatus.MODE_INVALID,
        }[effective_state]
        message.use_sim_time = True
        message.clock_authority_topic = "/clock"
        message.logical_authority_count = authority_count
        message.advanced_once = snapshot.state is ClockState.HEALTHY
        message.steady_watchdog_healthy = snapshot.state not in {
            ClockState.STALL_LATCHED,
            ClockState.BACKJUMP_LATCHED,
            ClockState.MODE_INVALID,
        } and authority_count == 1
        message.run_rotation_required = snapshot.state is ClockState.BACKJUMP_LATCHED
        message.channel_session_rotation_required = snapshot.state in {
            ClockState.STALL_LATCHED,
            ClockState.BACKJUMP_LATCHED,
            ClockState.MODE_INVALID,
        }
        message.cache_clear_required = snapshot.state is ClockState.BACKJUMP_LATCHED
        set_result(
            message.status,
            success=message.state == ClockStatus.HEALTHY and message.steady_watchdog_healthy,
            domain="COMMON" if message.state == ClockStatus.HEALTHY else "TRANSPORT",
            code=0 if message.state == ClockStatus.HEALTHY else 5,
            detail="clock healthy" if message.state == ClockStatus.HEALTHY else snapshot.recovery,
        )
        self._publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    spin_node_until_shutdown(ClockMonitor())


if __name__ == "__main__":
    main()
