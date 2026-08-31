"""Lifecycle session authority for the P1 local DDS run."""

from __future__ import annotations

from pathlib import Path

import rclpy
from dg202604_interfaces.msg import TransportSessionState
from rclpy.clock import Clock, ClockType
from rclpy.lifecycle import LifecycleNode, State, TransitionCallbackReturn

from ..core.identity_clock import RunSessionAuthority
from ..core.profile import ProfileConfig, ProfileError
from .common import (
    lease_qos,
    package_profile_paths,
    set_context,
    set_freshness,
    set_result,
    spin_node_until_shutdown,
    zero_duration,
)


class SessionManager(LifecycleNode):
    """Own run_id/channel_session_id and publish the current local DDS session.

    This node does not decide whether the vehicle may move. It only establishes
    identity and transport-session state; system_manager consumes that state and
    publishes the separate readiness lease.
    """

    def __init__(self) -> None:
        super().__init__("session_manager", enable_communication_interface=True)
        _, profile_path, lock_path = package_profile_paths()
        self.declare_parameter("profile_path", str(profile_path))
        self.declare_parameter("profile_lock_path", str(lock_path))
        # launch_ros may declare this standard parameter from the launch
        # override before the constructor runs. Do not declare it twice.
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)
        self._profile: ProfileConfig | None = None
        self._authority: RunSessionAuthority | None = None
        self._publisher = None
        self._timer = None
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._sequence = 0
        self._rotate_run_on_activate = False

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        # Configuration is fail-closed: a wrong profile or hash prevents the
        # lifecycle node from becoming usable at all.
        try:
            if self.get_parameter("use_sim_time").value is not True:
                raise ProfileError("P1 requires use_sim_time=true")
            self._profile = ProfileConfig.load(
                package_profile_paths()[0],
                Path(self.get_parameter("profile_path").value),
                Path(self.get_parameter("profile_lock_path").value),
            )
            self._authority = self._authority or RunSessionAuthority()
            self._publisher = self.create_lifecycle_publisher(
                TransportSessionState,
                "transport/session_state",
                lease_qos(deadline_ms=200, lifespan_ms=100),
            )
            # 发布周期明显短于 100 ms 的会话年龄上限，给 DDS 和线程调度
            # 留出余量，避免恰好在边界时被安全消费者判为失效。
            self._timer = self.create_timer(0.05, self._publish_state, clock=self._steady_clock)
            return super().on_configure(state)
        except (ProfileError, ValueError, RuntimeError) as exc:
            self.get_logger().error(f"session_manager configuration rejected: {exc}")
            return TransitionCallbackReturn.FAILURE

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        # A fresh activation always invalidates old channel data. A cleanup
        # cycle also rotates the run, which is required after a full reset.
        if self._authority is None or self._profile is None:
            return TransitionCallbackReturn.FAILURE
        if self._authority.snapshot().run_generation == 0:
            self._authority.start_local_run()
        elif self._rotate_run_on_activate:
            self._authority.rotate_run("session_manager_reconfigured")
            self._rotate_run_on_activate = False
        else:
            self._authority.rotate_session("session_manager_reactivated")
        result = super().on_activate(state)
        if result == TransitionCallbackReturn.SUCCESS:
            self._publish_state()
        return result

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        # Deactivation revokes the session before the Lifecycle publisher stops;
        # consumers therefore see CLOSED/expired state instead of stale READY.
        if self._authority is not None and self._authority.snapshot().run_generation:
            self._authority.invalidate_session("session_manager_deactivated")
            self._publish_state()
        return super().on_deactivate(state)

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        self._rotate_run_on_activate = True
        if self._timer is not None:
            self.destroy_timer(self._timer)
            self._timer = None
        self._publisher = None
        return super().on_cleanup(state)

    def _publish_state(self) -> None:
        # The timer uses steady time so session heartbeats continue to expire if
        # /clock pauses. ROS time is still recorded in the message metadata.
        if self._publisher is None or self._authority is None or self._profile is None:
            return
        if not self._publisher.is_activated:
            return
        snapshot = self._authority.snapshot()
        if snapshot.run_generation == 0:
            return
        now_ns = self.get_clock().now().nanoseconds
        self._sequence += 1
        message = TransportSessionState()
        set_context(
            message.context,
            run_id=snapshot.run_id,
            producer_boot_id=snapshot.producer_boot_id,
            channel_session_id=snapshot.channel_session_id,
            sequence=self._sequence,
            source="session_manager",
        )
        set_freshness(message.freshness, stamp_ns=now_ns, max_age_ms=100, valid_for_ms=300, sim_time=True)
        message.local_peer_id = "pc"
        message.remote_peer_id = "pc"
        message.state = TransportSessionState.READY if snapshot.ready else TransportSessionState.CLOSED
        message.bindings = []
        message.heartbeat_age = zero_duration()
        message.sequence_gap_count = 0
        message.duplicate_count = 0
        message.out_of_order_count = 0
        message.dropped_count = 0
        message.rtt_valid = False
        message.rtt = zero_duration()
        message.data_age_valid = True
        message.data_age = zero_duration()
        message.time_quality = message.freshness.time_quality
        set_result(
            message.status,
            success=snapshot.ready,
            domain="COMMON",
            code=0 if snapshot.ready else 2,
            detail="local session ready" if snapshot.ready else snapshot.reason,
        )
        self._publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    spin_node_until_shutdown(SessionManager())


if __name__ == "__main__":
    main()
