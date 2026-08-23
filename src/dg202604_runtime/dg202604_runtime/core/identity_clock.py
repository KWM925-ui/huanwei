"""Identity authority and steady-clock-backed simulation clock monitoring."""

from __future__ import annotations

import uuid
from collections.abc import Callable
from dataclasses import dataclass
from enum import Enum


ZERO_UUID = uuid.UUID(int=0)


class IdentityError(RuntimeError):
    pass


class SessionState(Enum):
    CLOSED = "CLOSED"
    READY = "READY"
    INVALIDATED = "INVALIDATED"


@dataclass(frozen=True)
class IdentitySnapshot:
    run_id: uuid.UUID
    producer_boot_id: uuid.UUID
    channel_session_id: uuid.UUID
    run_generation: int
    session_generation: int
    state: SessionState
    reason: str

    @property
    def ready(self) -> bool:
        return self.state is SessionState.READY


class RunSessionAuthority:
    """The session-manager-owned authority for run and channel session IDs.

    ``system_manager`` consumes snapshots but cannot mint IDs. Keeping this
    rule in one small class prevents two coordinators from creating competing
    epochs during startup or recovery.
    """

    def __init__(self, uuid_factory: Callable[[], uuid.UUID] = uuid.uuid4) -> None:
        self._uuid_factory = uuid_factory
        self._issued: set[uuid.UUID] = set()
        self._producer_boot_id = self._mint()
        self._run_id = ZERO_UUID
        self._channel_session_id = ZERO_UUID
        self._run_generation = 0
        self._session_generation = 0
        self._state = SessionState.CLOSED
        self._reason = "not_started"

    def start_local_run(self) -> IdentitySnapshot:
        if self._run_generation != 0:
            raise IdentityError("the authority has already started; rotate instead")
        self._run_id = self._mint()
        self._channel_session_id = self._mint()
        self._run_generation = 1
        self._session_generation = 1
        self._state = SessionState.READY
        self._reason = "local_run_started"
        return self.snapshot()

    def invalidate_session(self, reason: str) -> IdentitySnapshot:
        """Revoke the current session without making old messages valid again."""
        self._require_started()
        self._state = SessionState.INVALIDATED
        self._reason = _require_reason(reason)
        return self.snapshot()

    def rotate_session(self, reason: str) -> IdentitySnapshot:
        """Create a new channel session while preserving the current run."""
        self._require_started()
        self._channel_session_id = self._mint()
        self._session_generation += 1
        self._state = SessionState.READY
        self._reason = _require_reason(reason)
        return self.snapshot()

    def rotate_run(self, reason: str) -> IdentitySnapshot:
        """Create a new run and channel session after reset/backward time jump."""
        self._require_started()
        self._run_id = self._mint()
        self._channel_session_id = self._mint()
        self._run_generation += 1
        self._session_generation += 1
        self._state = SessionState.READY
        self._reason = _require_reason(reason)
        return self.snapshot()

    def snapshot(self) -> IdentitySnapshot:
        return IdentitySnapshot(
            run_id=self._run_id,
            producer_boot_id=self._producer_boot_id,
            channel_session_id=self._channel_session_id,
            run_generation=self._run_generation,
            session_generation=self._session_generation,
            state=self._state,
            reason=self._reason,
        )

    def _mint(self) -> uuid.UUID:
        value = self._uuid_factory()
        if not isinstance(value, uuid.UUID) or value == ZERO_UUID or value in self._issued:
            raise IdentityError("UUID factory returned a zero, reused, or invalid UUID")
        self._issued.add(value)
        return value

    def _require_started(self) -> None:
        if self._run_generation == 0:
            raise IdentityError("run/session authority is not started")


class ClockState(Enum):
    WAITING_FOR_ADVANCE = "WAITING_FOR_ADVANCE"
    HEALTHY = "HEALTHY"
    STALL_LATCHED = "STALL_LATCHED"
    BACKJUMP_LATCHED = "BACKJUMP_LATCHED"
    MODE_INVALID = "MODE_INVALID"


@dataclass(frozen=True)
class ClockSnapshot:
    state: ClockState
    last_ros_time_ns: int | None
    last_steady_time_ns: int | None
    recovery: str

    @property
    def healthy(self) -> bool:
        return self.state is ClockState.HEALTHY


class ClockGuard:
    """Track simulation time while expiry decisions use the monotonic clock."""

    def __init__(self, stall_timeout_ns: int) -> None:
        if type(stall_timeout_ns) is not int or stall_timeout_ns <= 0:
            raise ValueError("stall_timeout_ns must be a positive integer")
        self._stall_timeout_ns = stall_timeout_ns
        self._state = ClockState.WAITING_FOR_ADVANCE
        self._last_ros_ns: int | None = None
        self._last_steady_ns: int | None = None
        self._last_advance_steady_ns: int | None = None
        self._latched_identity: IdentitySnapshot | None = None
        self._recovery = "wait_for_clock_advance"

    def observe(self, ros_time_ns: int, steady_time_ns: int, identity: IdentitySnapshot) -> ClockSnapshot:
        _require_time(ros_time_ns, "ros_time_ns")
        _require_time(steady_time_ns, "steady_time_ns")
        if self._is_latched:
            return self.snapshot()
        if self._last_steady_ns is not None and steady_time_ns < self._last_steady_ns:
            return self._latch(ClockState.MODE_INVALID, identity, "rotate_session_and_recheck_steady_clock")
        if self._last_ros_ns is None:
            self._last_ros_ns = ros_time_ns
            self._last_steady_ns = steady_time_ns
            self._last_advance_steady_ns = steady_time_ns
            return self.snapshot()
        if ros_time_ns < self._last_ros_ns:
            return self._latch(
                ClockState.BACKJUMP_LATCHED,
                identity,
                "rotate_run_and_session_clear_caches",
            )
        if ros_time_ns > self._last_ros_ns:
            self._state = ClockState.HEALTHY
            self._recovery = "none"
            self._last_ros_ns = ros_time_ns
            self._last_advance_steady_ns = steady_time_ns
        self._last_steady_ns = steady_time_ns
        return self.snapshot()

    def tick(self, steady_time_ns: int, identity: IdentitySnapshot) -> ClockSnapshot:
        _require_time(steady_time_ns, "steady_time_ns")
        if self._is_latched:
            return self.snapshot()
        if self._last_steady_ns is not None and steady_time_ns < self._last_steady_ns:
            return self._latch(ClockState.MODE_INVALID, identity, "rotate_session_and_recheck_steady_clock")
        self._last_steady_ns = steady_time_ns
        if self._last_advance_steady_ns is None:
            self._last_advance_steady_ns = steady_time_ns
        if steady_time_ns - self._last_advance_steady_ns >= self._stall_timeout_ns:
            return self._latch(ClockState.STALL_LATCHED, identity, "rotate_session_and_wait_for_advance")
        return self.snapshot()

    def rearm(self, identity: IdentitySnapshot) -> ClockSnapshot:
        if not self._is_latched or self._latched_identity is None:
            raise RuntimeError("clock guard is not latched")
        old = self._latched_identity
        if identity.channel_session_id == old.channel_session_id:
            raise RuntimeError("clock recovery requires a new channel_session_id")
        if self._state is ClockState.BACKJUMP_LATCHED and identity.run_id == old.run_id:
            raise RuntimeError("clock back-jump recovery requires a new run_id")
        if not identity.ready:
            raise RuntimeError("clock recovery requires a ready identity session")
        self._state = ClockState.WAITING_FOR_ADVANCE
        self._last_ros_ns = None
        self._last_steady_ns = None
        self._last_advance_steady_ns = None
        self._latched_identity = None
        self._recovery = "wait_for_clock_advance"
        return self.snapshot()

    def reset_for_new_session(self, identity: IdentitySnapshot) -> ClockSnapshot:
        """Drop observations when a healthy channel session is replaced.

        A new channel session is a new correlation epoch even when no clock
        fault caused it. The next session must observe a fresh advancing sample
        before it can become healthy.
        """
        if not identity.ready:
            raise RuntimeError("new clock session must be ready")
        if (
            self._latched_identity is not None
            and identity.channel_session_id == self._latched_identity.channel_session_id
        ):
            raise RuntimeError("clock reset requires a new channel_session_id")
        self._state = ClockState.WAITING_FOR_ADVANCE
        self._last_ros_ns = None
        self._last_steady_ns = None
        self._last_advance_steady_ns = None
        self._latched_identity = None
        self._recovery = "wait_for_clock_advance"
        return self.snapshot()

    def snapshot(self) -> ClockSnapshot:
        return ClockSnapshot(self._state, self._last_ros_ns, self._last_steady_ns, self._recovery)

    @property
    def _is_latched(self) -> bool:
        return self._state in {
            ClockState.STALL_LATCHED,
            ClockState.BACKJUMP_LATCHED,
            ClockState.MODE_INVALID,
        }

    def _latch(self, state: ClockState, identity: IdentitySnapshot, recovery: str) -> ClockSnapshot:
        self._state = state
        self._latched_identity = identity
        self._recovery = recovery
        return self.snapshot()


def _require_reason(reason: str) -> str:
    if not isinstance(reason, str) or not reason or reason != reason.strip():
        raise IdentityError("rotation/invalidation reason must be a non-empty trimmed string")
    return reason


def _require_time(value: int, label: str) -> None:
    if type(value) is not int or value < 0:
        raise ValueError(f"{label} must be a non-negative integer")
