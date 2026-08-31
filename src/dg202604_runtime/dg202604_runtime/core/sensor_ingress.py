"""标准传感器 payload 与时间 sidecar 的严格关联规则。

ROS 2 的 ``PointCloud2``、``Image``、``Imu`` 和 ``Odometry`` 不携带本项目
的 session 身份和时间质量。P2 跨机链路因此必须把标准消息与
``SensorSampleTiming`` 按冻结的四元组逐帧配对，且缓存不能延长样本寿命。
本模块只处理身份、时间和唯一性，不解析任何传感器内容。
"""

from __future__ import annotations

import uuid
from dataclasses import dataclass
from enum import Enum
from typing import Generic, TypeVar

from .identity_clock import ZERO_UUID


T = TypeVar("T")


class AssociationStatus(Enum):
    """一次关联尝试的稳定结果。"""

    WAITING = "WAITING"
    ACCEPTED = "ACCEPTED"
    INVALID = "INVALID"
    STALE = "STALE"
    DUPLICATE = "DUPLICATE"
    SESSION_UNAVAILABLE = "SESSION_UNAVAILABLE"
    SESSION_MISMATCH = "SESSION_MISMATCH"
    PRODUCER_RESTART = "PRODUCER_RESTART"
    OUT_OF_ORDER = "OUT_OF_ORDER"
    EXPIRED = "EXPIRED"


@dataclass(frozen=True)
class SensorSession:
    """由 session_manager 确认的活动 run/channel 身份。"""

    run_id: uuid.UUID
    channel_session_id: uuid.UUID


@dataclass(frozen=True)
class SensorSampleKey:
    """标准 payload 可重建的唯一关联键。"""

    session: SensorSession
    stream_id: str
    source_stamp_ns: int
    source_frame_id: str


@dataclass(frozen=True)
class TimingEvidence:
    """从 ``SensorSampleTiming`` 提取的纯逻辑证据。"""

    schema_version: tuple[int, int, int]
    session: SensorSession
    producer_boot_id: uuid.UUID
    context_sequence: int
    correlation_mode: int
    stream_id: str
    sample_sequence: int
    source_stamp_ns: int
    source_frame_id: str
    source_stamp_valid: bool
    receive_stamp_ns: int
    receive_stamp_valid: bool
    clock_domain: int
    sync_state: int
    status_success: bool


@dataclass(frozen=True)
class AssociatedSample(Generic[T]):
    """已完成逐帧配对、但在实际使用前仍需复查年龄的样本。"""

    key: SensorSampleKey
    payload: T
    timing: TimingEvidence
    first_received_steady_ns: int
    paired_steady_ns: int


@dataclass(frozen=True)
class AssociationDecision(Generic[T]):
    """关联门的结果；只有 ``ACCEPTED`` 才携带样本。"""

    status: AssociationStatus
    detail: str
    sample: AssociatedSample[T] | None = None

    @property
    def accepted(self) -> bool:
        return self.status is AssociationStatus.ACCEPTED and self.sample is not None


@dataclass(frozen=True)
class _PendingPayload(Generic[T]):
    payload: T
    received_steady_ns: int


@dataclass(frozen=True)
class _PendingTiming:
    timing: TimingEvidence
    received_steady_ns: int


class RegisteredSensorAssociation(Generic[T]):
    """为一个 manifest 注册流执行 fail-closed 逐帧关联。

    调用方必须传入同一时钟域的 ``now_source_ns``。steady time 只负责
    session 心跳和 200 ms 配对窗口，绝不替代 payload 的源时间年龄。
    """

    CORRELATION_REGISTERED_STREAM_HEADER = 1
    SYNC_SYNCED = 1
    VALID_CLOCK_DOMAINS = frozenset((1, 2, 3))

    def __init__(
        self,
        *,
        stream_id: str,
        hard_drop_age_ns: int,
        association_cache_window_ns: int = 200_000_000,
        session_max_age_ns: int = 100_000_000,
    ) -> None:
        if not isinstance(stream_id, str) or not stream_id.strip():
            raise ValueError("stream_id 必须是非空受控名称")
        if stream_id != stream_id.strip() or len(stream_id) > 64:
            raise ValueError("stream_id 必须去除首尾空白且不超过 64 字符")
        for label, value in (
            ("hard_drop_age_ns", hard_drop_age_ns),
            ("association_cache_window_ns", association_cache_window_ns),
            ("session_max_age_ns", session_max_age_ns),
        ):
            if type(value) is not int or value <= 0:
                raise ValueError(f"{label} 必须是正整数纳秒")
        if association_cache_window_ns < hard_drop_age_ns:
            raise ValueError("关联缓存窗口不得短于样本 hard-drop 年龄")

        self.stream_id = stream_id
        self.hard_drop_age_ns = hard_drop_age_ns
        self.association_cache_window_ns = association_cache_window_ns
        self.session_max_age_ns = session_max_age_ns
        self._session: SensorSession | None = None
        self._session_received_steady_ns: int | None = None
        self._payloads: dict[SensorSampleKey, _PendingPayload[T]] = {}
        self._timings: dict[SensorSampleKey, _PendingTiming] = {}
        self._blocked_until: dict[SensorSampleKey, int] = {}
        self._timing_producer_boot_id: uuid.UUID | None = None
        self._timing_context_sequence = 0
        self._producer_faulted = False

    @property
    def active_session(self) -> SensorSession | None:
        return self._session

    def session_is_current(self, now_steady_ns: int) -> bool:
        """检查 session 心跳是否仍在冻结的本地年龄预算内。"""

        return self._current_session(now_steady_ns) is not None

    def set_session(
        self,
        session: SensorSession | None,
        *,
        received_steady_ns: int,
    ) -> None:
        """刷新或轮换权威 session；轮换时原子清空全部待配对状态。"""

        self._require_nonnegative_int(received_steady_ns, "received_steady_ns")
        if session is not None and not self._valid_session(session):
            raise ValueError("活动传感器 session 必须包含非零 run/channel UUID")

        if session == self._session:
            self._session_received_steady_ns = received_steady_ns
            return

        self._session = session
        self._session_received_steady_ns = (
            received_steady_ns if session is not None else None
        )
        self._clear_epoch_state()

    def offer_payload(
        self,
        payload: T,
        *,
        source_stamp_ns: int,
        source_frame_id: str,
        received_steady_ns: int,
        now_source_ns: int,
    ) -> AssociationDecision[T]:
        """登记标准 payload，并在 sidecar 已到达时立即形成配对。"""

        self._prune(received_steady_ns)
        session = self._current_session(received_steady_ns)
        if session is None:
            return self._decision(
                AssociationStatus.SESSION_UNAVAILABLE,
                "活动 transport session 缺失或本地心跳已过期",
            )
        invalid = self._validate_sample_fields(
            source_stamp_ns=source_stamp_ns,
            source_frame_id=source_frame_id,
            received_steady_ns=received_steady_ns,
            now_source_ns=now_source_ns,
        )
        if invalid is not None:
            return invalid
        key = SensorSampleKey(
            session,
            self.stream_id,
            source_stamp_ns,
            source_frame_id,
        )
        duplicate = self._reject_duplicate_key(
            key,
            received_steady_ns,
            same_kind_pending=key in self._payloads,
        )
        if duplicate is not None:
            return duplicate

        self._payloads[key] = _PendingPayload(payload, received_steady_ns)
        if key not in self._timings:
            return self._decision(
                AssociationStatus.WAITING,
                "payload 已登记，等待同一四元组的 SensorSampleTiming",
            )
        return self._pair(key, received_steady_ns, now_source_ns)

    def offer_timing(
        self,
        timing: TimingEvidence,
        *,
        received_steady_ns: int,
        now_source_ns: int,
    ) -> AssociationDecision[T]:
        """登记 sidecar；任何身份、时钟或生产者异常都不进入缓存。"""

        self._prune(received_steady_ns)
        session = self._current_session(received_steady_ns)
        if session is None:
            return self._decision(
                AssociationStatus.SESSION_UNAVAILABLE,
                "活动 transport session 缺失或本地心跳已过期",
            )
        if not isinstance(timing, TimingEvidence):
            return self._decision(AssociationStatus.INVALID, "时间 sidecar 类型无效")
        if (
            not isinstance(timing.schema_version, tuple)
            or len(timing.schema_version) != 3
            or any(type(part) is not int or part < 0 for part in timing.schema_version)
            or timing.schema_version != (1, 0, 0)
        ):
            return self._decision(
                AssociationStatus.INVALID,
                "时间 sidecar 的 MessageContext schema_version 不受支持",
            )
        if timing.session != session:
            return self._decision(
                AssociationStatus.SESSION_MISMATCH,
                "时间 sidecar 的 run/channel 与活动 session 不匹配",
            )
        if timing.stream_id != self.stream_id:
            return self._decision(
                AssociationStatus.INVALID,
                "时间 sidecar 的 stream_id 不是本关联门登记的流",
            )
        if timing.correlation_mode != self.CORRELATION_REGISTERED_STREAM_HEADER:
            return self._decision(
                AssociationStatus.INVALID,
                "时间 sidecar 未使用 REGISTERED_STREAM_HEADER 关联模式",
            )
        if (
            not timing.source_stamp_valid
            or not timing.receive_stamp_valid
            or timing.clock_domain not in self.VALID_CLOCK_DOMAINS
            or timing.sync_state != self.SYNC_SYNCED
            or not timing.status_success
        ):
            return self._decision(
                AssociationStatus.INVALID,
                "时间 sidecar 的 source/receive stamp、同步状态或结果状态无效",
            )
        if (
            not isinstance(timing.producer_boot_id, uuid.UUID)
            or timing.producer_boot_id == ZERO_UUID
            or type(timing.context_sequence) is not int
            or timing.context_sequence <= 0
            or type(timing.sample_sequence) is not int
            or timing.sample_sequence <= 0
        ):
            return self._decision(
                AssociationStatus.INVALID,
                "时间 sidecar 的 producer 或序号无效",
            )
        invalid = self._validate_sample_fields(
            source_stamp_ns=timing.source_stamp_ns,
            source_frame_id=timing.source_frame_id,
            received_steady_ns=received_steady_ns,
            now_source_ns=now_source_ns,
        )
        if invalid is not None:
            return invalid
        receive_age_rejection = self._receive_age_rejection(
            timing.receive_stamp_ns,
            now_source_ns,
        )
        if receive_age_rejection is not None:
            return receive_age_rejection
        producer_rejection = self._accept_timing_producer(timing)
        if producer_rejection is not None:
            return producer_rejection

        key = SensorSampleKey(
            session,
            self.stream_id,
            timing.source_stamp_ns,
            timing.source_frame_id,
        )
        duplicate = self._reject_duplicate_key(
            key,
            received_steady_ns,
            same_kind_pending=key in self._timings,
        )
        if duplicate is not None:
            return duplicate

        self._timings[key] = _PendingTiming(timing, received_steady_ns)
        if key not in self._payloads:
            return self._decision(
                AssociationStatus.WAITING,
                "SensorSampleTiming 已登记，等待同一四元组的 payload",
            )
        return self._pair(key, received_steady_ns, now_source_ns)

    def validate_for_use(
        self,
        sample: AssociatedSample[T],
        *,
        now_source_ns: int,
        now_steady_ns: int,
    ) -> AssociationDecision[T]:
        """消费前再次检查 session、配对窗口和源时间年龄。"""

        session = self._current_session(now_steady_ns)
        if session is None:
            return self._decision(
                AssociationStatus.SESSION_UNAVAILABLE,
                "消费时活动 transport session 已过期",
            )
        if sample.key.session != session:
            return self._decision(
                AssociationStatus.SESSION_MISMATCH,
                "消费时样本已属于旧 session",
            )
        if (
            now_steady_ns < sample.first_received_steady_ns
            or now_steady_ns - sample.first_received_steady_ns
            > self.association_cache_window_ns
        ):
            return self._decision(
                AssociationStatus.EXPIRED,
                "消费时已超过关联缓存窗口",
            )
        stale = self._source_age_rejection(sample.key.source_stamp_ns, now_source_ns)
        if stale is not None:
            return stale
        receive_stale = self._receive_age_rejection(
            sample.timing.receive_stamp_ns,
            now_source_ns,
        )
        if receive_stale is not None:
            return receive_stale
        return AssociationDecision(
            AssociationStatus.ACCEPTED,
            "样本在消费时仍满足 session、关联和 hard-drop 契约",
            sample,
        )

    def _pair(
        self,
        key: SensorSampleKey,
        paired_steady_ns: int,
        now_source_ns: int,
    ) -> AssociationDecision[T]:
        payload = self._payloads.pop(key)
        timing = self._timings.pop(key)
        first_received = min(
            payload.received_steady_ns,
            timing.received_steady_ns,
        )
        if paired_steady_ns - first_received > self.association_cache_window_ns:
            self._blocked_until[key] = paired_steady_ns + self.association_cache_window_ns
            return self._decision(
                AssociationStatus.EXPIRED,
                "payload 与 sidecar 未在关联缓存窗口内完成配对",
            )
        stale = self._source_age_rejection(key.source_stamp_ns, now_source_ns)
        if stale is not None:
            self._blocked_until[key] = paired_steady_ns + self.association_cache_window_ns
            return stale
        receive_stale = self._receive_age_rejection(
            timing.timing.receive_stamp_ns,
            now_source_ns,
        )
        if receive_stale is not None:
            self._blocked_until[key] = paired_steady_ns + self.association_cache_window_ns
            return receive_stale

        self._blocked_until[key] = first_received + self.association_cache_window_ns
        sample = AssociatedSample(
            key=key,
            payload=payload.payload,
            timing=timing.timing,
            first_received_steady_ns=first_received,
            paired_steady_ns=paired_steady_ns,
        )
        return AssociationDecision(
            AssociationStatus.ACCEPTED,
            "payload 与 SensorSampleTiming 已按活动 session 和 header 精确配对",
            sample,
        )

    def _accept_timing_producer(
        self,
        timing: TimingEvidence,
    ) -> AssociationDecision[T] | None:
        if self._producer_faulted:
            return self._decision(
                AssociationStatus.PRODUCER_RESTART,
                "同一 session 已检测到 timing producer 轮换，等待 session 轮换",
            )
        if self._timing_producer_boot_id is None:
            self._timing_producer_boot_id = timing.producer_boot_id
            self._timing_context_sequence = timing.context_sequence
            return None
        if timing.producer_boot_id != self._timing_producer_boot_id:
            # 同一 session 内 producer 重启后，旧/new writer 无法安全区分。
            self._producer_faulted = True
            self._payloads.clear()
            self._timings.clear()
            return self._decision(
                AssociationStatus.PRODUCER_RESTART,
                "timing producer 在未轮换 session 时发生变化，关联门已闭锁",
            )
        if timing.context_sequence <= self._timing_context_sequence:
            return self._decision(
                AssociationStatus.OUT_OF_ORDER,
                "时间 sidecar 的 MessageContext.sequence 未严格递增",
            )
        self._timing_context_sequence = timing.context_sequence
        return None

    def _reject_duplicate_key(
        self,
        key: SensorSampleKey,
        received_steady_ns: int,
        *,
        same_kind_pending: bool,
    ) -> AssociationDecision[T] | None:
        # payload 与 sidecar 同键是合法配对；只有同类型重复，或已消费/已
        # 判歧义的键再次出现，才必须拒绝整帧。
        if not same_kind_pending and key not in self._blocked_until:
            return None
        self._payloads.pop(key, None)
        self._timings.pop(key, None)
        self._blocked_until[key] = received_steady_ns + self.association_cache_window_ns
        return self._decision(
            AssociationStatus.DUPLICATE,
            "关联窗口内出现重复或已消费的四元组，整帧按歧义数据拒绝",
        )

    def _validate_sample_fields(
        self,
        *,
        source_stamp_ns: int,
        source_frame_id: str,
        received_steady_ns: int,
        now_source_ns: int,
    ) -> AssociationDecision[T] | None:
        if type(received_steady_ns) is not int or received_steady_ns < 0:
            return self._decision(AssociationStatus.INVALID, "本地 steady 接收时间无效")
        if type(source_stamp_ns) is not int or source_stamp_ns <= 0:
            return self._decision(AssociationStatus.INVALID, "payload 源时间必须为正整数纳秒")
        if type(now_source_ns) is not int or now_source_ns <= 0:
            return self._decision(AssociationStatus.INVALID, "当前源时钟尚未形成有效时间")
        if (
            not isinstance(source_frame_id, str)
            or not source_frame_id.strip()
            or source_frame_id != source_frame_id.strip()
            or len(source_frame_id) > 64
        ):
            return self._decision(AssociationStatus.INVALID, "payload frame_id 无效")
        return self._source_age_rejection(source_stamp_ns, now_source_ns)

    def _source_age_rejection(
        self,
        source_stamp_ns: int,
        now_source_ns: int,
    ) -> AssociationDecision[T] | None:
        if now_source_ns < source_stamp_ns:
            return self._decision(
                AssociationStatus.INVALID,
                "样本源时间位于已同步当前时间之后",
            )
        if now_source_ns - source_stamp_ns > self.hard_drop_age_ns:
            return self._decision(
                AssociationStatus.STALE,
                "样本源时间年龄超过 registered stream 的 hard-drop 上限",
            )
        return None

    def _receive_age_rejection(
        self,
        receive_stamp_ns: int,
        now_source_ns: int,
    ) -> AssociationDecision[T] | None:
        """检查 adapter 接收时间，但绝不把它冒充为原始采集时间。"""

        if type(receive_stamp_ns) is not int or receive_stamp_ns <= 0:
            return self._decision(
                AssociationStatus.INVALID,
                "时间 sidecar 的 receive_stamp 必须为正整数纳秒",
            )
        if now_source_ns < receive_stamp_ns:
            return self._decision(
                AssociationStatus.INVALID,
                "时间 sidecar 的 receive_stamp 位于已同步当前时间之后",
            )
        if now_source_ns - receive_stamp_ns > self.hard_drop_age_ns:
            return self._decision(
                AssociationStatus.STALE,
                "时间 sidecar 的 receive_stamp 年龄超过 registered stream 的 hard-drop 上限",
            )
        return None

    def _current_session(self, now_steady_ns: int) -> SensorSession | None:
        if type(now_steady_ns) is not int or now_steady_ns < 0:
            return None
        if self._session is None or self._session_received_steady_ns is None:
            return None
        if (
            now_steady_ns < self._session_received_steady_ns
            or now_steady_ns - self._session_received_steady_ns
            > self.session_max_age_ns
        ):
            self._session = None
            self._session_received_steady_ns = None
            self._clear_epoch_state()
            return None
        return self._session

    def _prune(self, now_steady_ns: int) -> None:
        if type(now_steady_ns) is not int or now_steady_ns < 0:
            return
        for key, item in tuple(self._payloads.items()):
            if now_steady_ns - item.received_steady_ns > self.association_cache_window_ns:
                self._payloads.pop(key, None)
        for key, item in tuple(self._timings.items()):
            if now_steady_ns - item.received_steady_ns > self.association_cache_window_ns:
                self._timings.pop(key, None)
        for key, blocked_until in tuple(self._blocked_until.items()):
            if now_steady_ns > blocked_until:
                self._blocked_until.pop(key, None)

    def _clear_epoch_state(self) -> None:
        self._payloads.clear()
        self._timings.clear()
        self._blocked_until.clear()
        self._timing_producer_boot_id = None
        self._timing_context_sequence = 0
        self._producer_faulted = False

    @staticmethod
    def _valid_session(session: SensorSession) -> bool:
        return bool(
            isinstance(session, SensorSession)
            and isinstance(session.run_id, uuid.UUID)
            and isinstance(session.channel_session_id, uuid.UUID)
            and session.run_id != ZERO_UUID
            and session.channel_session_id != ZERO_UUID
        )

    @staticmethod
    def _require_nonnegative_int(value: int, label: str) -> None:
        if type(value) is not int or value < 0:
            raise ValueError(f"{label} 必须是非负整数纳秒")

    @staticmethod
    def _decision(
        status: AssociationStatus,
        detail: str,
    ) -> AssociationDecision[T]:
        return AssociationDecision(status, detail)
