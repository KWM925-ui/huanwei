"""Supervised P1 Lifecycle coordinator and fail-closed readiness publisher."""

from __future__ import annotations

import uuid
from pathlib import Path

import rclpy
from dg202604_interfaces.msg import ClockStatus, SystemReadiness, TransportSessionState
from lifecycle_msgs.msg import State as LifecycleState
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.clock import Clock, ClockType
from rclpy.node import Node

from ..core.identity_clock import ClockSnapshot, ClockState, IdentitySnapshot, SessionState
from ..core.profile import ProfileConfig, ProfileError
from ..core.readiness import ReadinessGate
from .common import (
    lease_qos,
    package_profile_paths,
    set_context,
    set_freshness,
    set_result,
    spin_node_until_shutdown,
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
            )
        }
        self._backend_nodes = (
            (
                "sim_vehicle_backend",
                "sim_work_backend",
                "safety_monitor",
                "command_arbiter",
                "safety_gate",
                "work_safety_interlock",
            )
            if bool(self.get_parameter("enable_backends").value)
            else ()
        )
        self._backend_index = 0
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._timer = self.create_timer(0.05, self._tick, clock=self._steady_clock)
        self._session_message: TransportSessionState | None = None
        self._clock_message: ClockStatus | None = None
        self._session_received_steady_ns: int | None = None
        self._clock_received_steady_ns: int | None = None
        self._phase = "START_SESSION"
        self._pending = False
        self._producer_boot_id = uuid.uuid4()
        self._sequence = 0
        self._lease_id: uuid.UUID | None = None
        self._lease_session_id: uuid.UUID | None = None
        self._fault_run_rotation = False
        self._after_configure: tuple[str, str] | None = None

    def _on_session(self, message: TransportSessionState) -> None:
        self._session_message = message
        self._session_received_steady_ns = self._steady_clock.now().nanoseconds
        session_id = uuid_from_msg(message.context.channel_session_id)
        if session_id != self._lease_session_id:
            self._lease_session_id = session_id
            self._lease_id = uuid.uuid4()

    def _on_clock_status(self, message: ClockStatus) -> None:
        self._clock_message = message
        self._clock_received_steady_ns = self._steady_clock.now().nanoseconds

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
        decision = ReadinessGate().evaluate(
            self._steady_clock.now().nanoseconds,
            self._profile,
            identity,
            clock,
            (),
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
        message.components = []
        message.tf_complete = False
        message.time_mode_consistent = bool(
            self._clock_message is not None
            and self._clock_message.use_sim_time
            and self._clock_message.logical_authority_count == 1
            and self._clock_message.state == ClockStatus.HEALTHY
        )
        message.backend_sessions_ready = False
        message.capabilities_verified = False
        message.can_accept_start = decision.can_accept_start
        message.motion_ready = decision.motion_ready
        message.work_ready = decision.work_ready
        domain, code = _split_result_code(decision.status_code)
        set_result(message.status, success=decision.can_accept_start, domain=domain, code=code,
                   detail=",".join(decision.blocking_components) or decision.status_code)
        self._publisher.publish(message)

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
