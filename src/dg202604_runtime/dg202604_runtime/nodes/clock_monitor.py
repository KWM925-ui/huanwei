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
        # Every publishing process owns its own boot ID. The session manager's
        # boot ID is never copied into a clock_monitor message.
        self._producer_boot_id = uuid.uuid4()

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        # The explicit /clock subscription is intentional: rclpy's time source
        # updates node time, but it does not provide our safety-latch semantics.
        try:
            if self.get_parameter("use_sim_time").value is not True:
                raise ProfileError("P1 requires use_sim_time=true")
            self._profile = ProfileConfig.load(
                package_profile_paths()[0],
                Path(self.get_parameter("profile_path").value),
                Path(self.get_parameter("profile_lock_path").value),
            )
            self._guard = ClockGuard(self._profile.clock_stall_timeout_ns)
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
            self._publish_status()
        return result

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        self._active = False
        return super().on_deactivate(state)

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        self._active = False
        if self._timer is not None:
            self.destroy_timer(self._timer)
            self._timer = None
        self._publisher = None
        return super().on_cleanup(state)

    def _on_session(self, message: TransportSessionState) -> None:
        # Only the session manager can provide the run/channel IDs. This node
        # combines those IDs with its own producer_boot_id for its output.
        previous = self._identity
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
            if session_changed:
                try:
                    if self._guard.snapshot().state in {
                        ClockState.STALL_LATCHED,
                        ClockState.BACKJUMP_LATCHED,
                        ClockState.MODE_INVALID,
                    }:
                        self._guard.rearm(incoming)
                    else:
                        self._guard.reset_for_new_session(incoming)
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
        self._publish_status()

    def _check_clock(self) -> None:
        # This callback runs even when no /clock sample arrives. It is the
        # mechanism that detects a silent simulator rather than only a jump.
        if self._guard is None or self._identity is None or not self._identity.ready:
            return
        self._guard.tick(self._steady_clock.now().nanoseconds, self._identity)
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
