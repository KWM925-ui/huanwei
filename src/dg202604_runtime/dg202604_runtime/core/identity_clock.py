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


@dataclass(frozen=True)
class ProducerCursor:
    """一个消息流当前被信任的生产者、序列和会话组合。"""

    producer_boot_id: uuid.UUID
    sequence: int
    epoch: tuple[uuid.UUID, uuid.UUID]


class MonotonicMessageGuard:
    """阻止旧 writer 或乱序消息回灌到当前缓存。

    接收端不能只依赖 DDS 的可靠传输和单个 ``sequence`` 字段：生产进程
    重启后 sequence 可能从 1 重新开始，旧 writer 的延迟样本也可能在新
    writer 之后抵达。本守卫把 ``producer_boot_id``、``sequence`` 和
    ``(run_id, channel_session_id)`` 作为一个不可回退的游标：

    * 同一生产者/会话只接受严格递增序列；
    * 生产者 boot 变化但会话不变时拒绝（必须先轮换会话）；
    * 接受新会话后，之前见过的整个 epoch 永久退休，迟到旧包即使来自
      已重启的 writer 也不能再次成为当前状态。

    ``accept`` 只做身份与顺序判断，不替代消息自身的 TTL、时间质量和
    业务字段校验；任何返回 ``False`` 的样本都应被调用方丢弃或保持安全。
    """

    def __init__(self) -> None:
        self._cursor: ProducerCursor | None = None
        # epoch 一旦被替换就永久退休，与旧 writer 的 boot ID 无关；否则
        # 一个新 boot 携带旧 session UUID 仍可能绕过组合键检查。
        self._retired_epochs: set[tuple[uuid.UUID, uuid.UUID]] = set()

    @property
    def cursor(self) -> ProducerCursor | None:
        return self._cursor

    def reset(self) -> None:
        """在节点重新配置或明确开始新的本地消费周期时清空游标。"""

        self._cursor = None
        self._retired_epochs.clear()

    def retire_current_epoch(self) -> None:
        """因检测到 producer 重启而永久撤销当前 epoch。"""

        if self._cursor is not None:
            self._retired_epochs.add(self._cursor.epoch)

    def same_epoch_restart(
        self,
        producer_boot_id: uuid.UUID,
        epoch: tuple[uuid.UUID, uuid.UUID],
    ) -> bool:
        """判断新 boot 是否试图在旧会话内接管同一条消息流。"""

        cursor = self._cursor
        return bool(
            cursor is not None
            and _valid_producer_boot(producer_boot_id)
            and _valid_epoch_tuple(epoch)
            and producer_boot_id != cursor.producer_boot_id
            and epoch == cursor.epoch
        )

    def accept(
        self,
        producer_boot_id: uuid.UUID,
        sequence: int,
        epoch: tuple[uuid.UUID, uuid.UUID],
    ) -> bool:
        """接受一个新的身份游标；旧、重复或非法样本返回 ``False``。"""

        if (
            not _valid_producer_boot(producer_boot_id)
            or type(sequence) is not int
            or sequence <= 0
            or not _valid_epoch_tuple(epoch)
        ):
            return False
        if epoch in self._retired_epochs:
            return False

        cursor = self._cursor
        if cursor is None:
            self._cursor = ProducerCursor(producer_boot_id, sequence, epoch)
            return True

        if producer_boot_id == cursor.producer_boot_id and epoch == cursor.epoch:
            if sequence <= cursor.sequence:
                return False
            self._cursor = ProducerCursor(producer_boot_id, sequence, epoch)
            return True

        # 同一 channel session 内出现新的 producer boot，说明生产者重启
        # 但 authority 没有轮换会话。拒绝并保持旧游标，避免新旧 writer
        # 互相覆盖；调用方可据此清空业务缓存并等待新的 session。
        if epoch == cursor.epoch:
            return False

        # 会话已变化：退休整个旧 epoch，再接受新组合。之后即使旧包由
        # 已重启的 writer 携带另一个 boot ID 延迟到达，也不能回灌。
        self._retired_epochs.add(cursor.epoch)
        self._cursor = ProducerCursor(producer_boot_id, sequence, epoch)
        return True


def _valid_producer_boot(value: uuid.UUID) -> bool:
    return isinstance(value, uuid.UUID) and value != ZERO_UUID


def _valid_epoch_tuple(value: tuple[uuid.UUID, uuid.UUID]) -> bool:
    return (
        isinstance(value, tuple)
        and len(value) == 2
        and all(isinstance(item, uuid.UUID) and item != ZERO_UUID for item in value)
    )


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
