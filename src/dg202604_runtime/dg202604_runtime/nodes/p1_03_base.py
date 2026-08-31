"""Lifecycle/session base class shared by the four P1-03 nodes."""

from __future__ import annotations

import uuid
from pathlib import Path

from dg202604_interfaces.msg import TransportSessionState
from lifecycle_msgs.msg import State
from rclpy.clock import Clock, ClockType
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn

from ..core.backend import SessionEpoch
from ..core.identity_clock import MonotonicMessageGuard
from ..core.profile import ProfileConfig, ProfileError
from .common import package_profile_paths, session_epoch_from_message, uuid_from_msg
from .safety_ros import TRANSPORT_SESSION_QOS


class P103LifecycleNode(LifecycleNode):
    """Load the locked profile and follow the sole session authority.

    Subclasses own their domain subscriptions and publications.  This class
    only centralizes immutable profile loading, process identity, and the
    active run/channel epoch so those rules are not copied four times.
    """

    def __init__(self, node_name: str) -> None:
        super().__init__(node_name, enable_communication_interface=True)
        _, profile_path, lock_path = package_profile_paths()
        self.declare_parameter("profile_path", str(profile_path))
        self.declare_parameter("profile_lock_path", str(lock_path))
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)
        self._profile: ProfileConfig | None = None
        self._profile_error: str | None = None
        self._producer_boot_id = uuid.uuid4()
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._epoch: SessionEpoch | None = None
        self._session_subscription = None
        self._active = False
        # 所有继承节点共享同一套 authority boot/sequence 接收边界，避免
        # 每个节点复制一份容易漂移的乱序过滤实现。
        self._session_message_guard = MonotonicMessageGuard()
        # 保留两个只读诊断字段，日志可直接显示最近接受的 authority 游标。
        self._session_authority_boot_id: uuid.UUID | None = None
        self._session_sequence = 0

    @property
    def profile(self) -> ProfileConfig:
        if self._profile is None:
            raise RuntimeError("P1-03 node is not configured")
        return self._profile

    @property
    def producer_boot_id(self) -> uuid.UUID:
        return self._producer_boot_id

    @property
    def epoch(self) -> SessionEpoch | None:
        return self._epoch

    @property
    def steady_now_ns(self) -> int:
        return self._steady_clock.now().nanoseconds

    @property
    def ros_now_ns(self) -> int:
        return self.get_clock().now().nanoseconds

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        try:
            if self.get_parameter("use_sim_time").value is not True:
                raise ProfileError("P1-03 requires use_sim_time=true")
            self._profile = ProfileConfig.load(
                package_profile_paths()[0],
                Path(self.get_parameter("profile_path").value),
                Path(self.get_parameter("profile_lock_path").value),
            )
            self._session_subscription = self.create_subscription(
                TransportSessionState,
                "transport/session_state",
                self._on_session,
                TRANSPORT_SESSION_QOS,
            )
            self._configure_component()
            return super().on_configure(state)
        except (ProfileError, ValueError, RuntimeError, TypeError) as exc:
            self._profile_error = str(exc)
            self.get_logger().error(f"{self.get_name()} configuration rejected: {exc}")
            # Configuration can fail after the common session subscription or
            # one of the component entities has already been created.  Clean
            # those partial resources before Lifecycle retries configure.
            self._cleanup_after_configure_failure()
            return TransitionCallbackReturn.FAILURE

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        if self._profile is None:
            return TransitionCallbackReturn.FAILURE
        self._before_activate()
        result = super().on_activate(state)
        self._active = result == TransitionCallbackReturn.SUCCESS
        if self._active:
            self._after_activate()
        return result

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        self._active = False
        self._before_deactivate()
        return super().on_deactivate(state)

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        self._active = False
        self._epoch = None
        self._cleanup_component()
        if self._session_subscription is not None:
            self.destroy_subscription(self._session_subscription)
            self._session_subscription = None
        self._profile = None
        self._session_message_guard.reset()
        self._session_authority_boot_id = None
        self._session_sequence = 0
        return super().on_cleanup(state)

    def _on_session(self, message: TransportSessionState) -> None:
        authority_boot_id = uuid_from_msg(message.context.producer_boot_id)
        sequence = int(message.context.sequence)
        raw_epoch = (
            uuid_from_msg(message.context.run_id),
            uuid_from_msg(message.context.channel_session_id),
        )
        # A late DDS sample from the previous session must not roll a node back
        # after it has accepted a newer sample.  The shared guard also rejects
        # a producer restart that did not rotate the authority session.
        if not self._session_message_guard.accept(authority_boot_id, sequence, raw_epoch):
            if self._session_message_guard.same_epoch_restart(authority_boot_id, raw_epoch):
                # producer 重启而 authority 未轮换 session 时，当前 epoch
                # 立即退休并清空所有下游证据；旧实例不能继续驱动车辆。
                self._session_message_guard.retire_current_epoch()
                self._epoch = None
                self._session_changed(None)
            return
        self._session_authority_boot_id = authority_boot_id
        self._session_sequence = sequence
        candidate_epoch = session_epoch_from_message(message)
        new_epoch = candidate_epoch
        if new_epoch == self._epoch:
            return
        self._epoch = new_epoch
        self._session_changed(new_epoch)

    def _configure_component(self) -> None:
        raise NotImplementedError

    def _cleanup_component(self) -> None:
        raise NotImplementedError

    def _before_activate(self) -> None:
        pass

    def _after_activate(self) -> None:
        pass

    def _before_deactivate(self) -> None:
        pass

    def _session_changed(self, epoch: SessionEpoch | None) -> None:
        pass

    def _cleanup_after_configure_failure(self) -> None:
        """Best-effort rollback for a failed partial Lifecycle configure."""

        self._active = False
        self._epoch = None
        try:
            self._cleanup_component()
        except Exception as cleanup_error:  # noqa: BLE001
            self.get_logger().warning(
                f"{self.get_name()} partial component cleanup failed: {cleanup_error}"
            )
        if self._session_subscription is not None:
            try:
                self.destroy_subscription(self._session_subscription)
            except Exception:  # noqa: BLE001
                pass
            self._session_subscription = None
        self._profile = None
