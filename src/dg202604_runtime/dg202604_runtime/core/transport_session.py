"""P2 跨机 transport session 的纯逻辑 authority。

这个模块位于 ROS 2 wire 适配层之下，专门处理不可信握手请求的身份、
幂等、时限和启动证明。P1 的本地 DDS ``RunSessionAuthority`` 不调用本
模块，也不改变其 READY 语义。

P2 中只有 J6 一侧的 session_manager 可以创建 run/channel UUID。PC
session_peer 只能提出 REQUEST、回显 CONFIRM，并在权威状态 READY 后才可
发布带该 session 的 sidecar。REQUEST/CONFIRM 的成功仅表示协商推进；
所有 manifest 登记的周期 ingress 首包在隔离 gate 内完成证明以前，状态
始终是 NEGOTIATING，业务 payload 不会从本模块交付。
"""

from __future__ import annotations

import uuid
from dataclasses import dataclass
from enum import Enum
from typing import Callable

from .identity_clock import ZERO_UUID


class TransportSessionError(ValueError):
    """调用方构造了无法安全解释的 handshake 输入。"""


class HandshakePhase(Enum):
    """与 ``EstablishTransportSession`` 冻结常量对应的两个阶段。"""

    REQUEST = 1
    CONFIRM = 2


class TransportSessionPhase(Enum):
    """authority 对当前 P2 profile session 的唯一状态。"""

    CLOSED = "CLOSED"
    NEGOTIATING = "NEGOTIATING"
    READY = "READY"


@dataclass(frozen=True, order=True)
class TransportBindingSpec:
    """一个已冻结的跨机 logical-flow binding。

    ``requested_bindings`` 不能只相信客户端提供的 hash。authority 还逐项
    比较该结构，防止同一 hash 字段搭配不同方向、类型或 QoS 的 payload。
    """

    binding_id: str
    stream_id: str
    direction: int
    transport_kind: int
    ros_name: str
    ros_type: str
    type_hash: str
    qos_profile_id: str
    required: bool
    safety_critical: bool


@dataclass(frozen=True)
class TransportHandshakeRequest:
    """从 service request 转换出的可信值对象。

    ``generated_stamp_ns`` 只被要求为存在的来源时间审计字段；由于 P2
    handshake 前尚不能假定两端时钟同步，pending 的真正过期由 authority
    的 ``steady_now_ns`` 决定。
    """

    schema_version: tuple[int, int, int]
    phase: HandshakePhase
    request_id: uuid.UUID
    requester_boot_id: uuid.UUID
    expected_authority_run_id: uuid.UUID
    expected_authority_boot_id: uuid.UUID
    client_nonce: uuid.UUID
    confirmed_channel_session_id: uuid.UUID
    requested_profile: int
    requester_peer_id: str
    authority_peer_id: str
    profile_config_hash: str
    canonical_binding_set_hash: str
    generated_stamp_ns: int
    max_transport_age_ns: int
    requested_bindings: tuple[TransportBindingSpec, ...]

    def request_fingerprint(self) -> tuple[object, ...]:
        """幂等键冲突检测使用的完整 request 内容，不含 request ID。"""

        return (
            self.schema_version,
            self.phase,
            self.requester_boot_id,
            self.expected_authority_run_id,
            self.expected_authority_boot_id,
            self.client_nonce,
            self.confirmed_channel_session_id,
            self.requested_profile,
            self.requester_peer_id,
            self.authority_peer_id,
            self.profile_config_hash,
            self.canonical_binding_set_hash,
            self.generated_stamp_ns,
            self.max_transport_age_ns,
            self.requested_bindings,
        )

    def pending_fingerprint(self) -> tuple[object, ...]:
        """REQUEST/CONFIRM 必须保持一致的字段集合。

        冻结契约仅允许 phase、request_id 和 confirmed_channel_session_id
        在 CONFIRM 中变化；其余字段逐项一致，避免把同一 nonce 偷换到另
        一个 authority epoch、profile 或 binding set。
        """

        return (
            self.schema_version,
            self.requester_boot_id,
            self.expected_authority_run_id,
            self.expected_authority_boot_id,
            self.client_nonce,
            self.requested_profile,
            self.requester_peer_id,
            self.authority_peer_id,
            self.profile_config_hash,
            self.canonical_binding_set_hash,
            self.generated_stamp_ns,
            self.max_transport_age_ns,
            self.requested_bindings,
        )


@dataclass(frozen=True)
class StartupProof:
    """进入业务消费者前被隔离核对的一条周期 ingress 首包证据。"""

    stream_id: str
    run_id: uuid.UUID
    channel_session_id: uuid.UUID
    producer_boot_id: uuid.UUID
    sequence: int


@dataclass(frozen=True)
class TransportSessionSnapshot:
    """可无损转换为 ``TransportSessionState`` 的 authority 快照。"""

    authority_run_id: uuid.UUID
    authority_boot_id: uuid.UUID
    channel_session_id: uuid.UUID
    requester_boot_id: uuid.UUID
    phase: TransportSessionPhase
    bindings: tuple[TransportBindingSpec, ...]
    required_proof_streams: tuple[str, ...]
    proven_streams: tuple[str, ...]
    detail: str

    @property
    def ready(self) -> bool:
        return self.phase is TransportSessionPhase.READY


@dataclass(frozen=True)
class HandshakeDecision:
    """RPC 的稳定结果；状态和 result code 不依赖诊断文本分支。"""

    accepted: bool
    request_id: uuid.UUID
    client_nonce: uuid.UUID
    snapshot: TransportSessionSnapshot
    domain: str
    code: int
    detail: str


@dataclass(frozen=True)
class StartupProofDecision:
    """隔离证明结果；永远不携带可交付的业务 payload。"""

    accepted: bool
    delivered_to_business: bool
    snapshot: TransportSessionSnapshot
    domain: str
    code: int
    detail: str


@dataclass
class _IdempotencyRecord:
    request: TransportHandshakeRequest
    decision: HandshakeDecision
    negotiation_id: uuid.UUID | None
    phase: HandshakePhase


@dataclass
class _Negotiation:
    request: TransportHandshakeRequest
    channel_session_id: uuid.UUID
    expires_steady_ns: int
    confirmed: bool = False
    proof_cursors: dict[str, tuple[uuid.UUID, int]] | None = None

    def __post_init__(self) -> None:
        if self.proof_cursors is None:
            self.proof_cursors = {}


class TransportSessionAuthority:
    """J6 session_manager 使用的 P2 两阶段握手 state machine。

    该类没有 ROS 依赖，所以 DDS 与 vendor adapter 只需将各自 wire 数据
    转换成同一 ``TransportHandshakeRequest``。它只信任适配层已经绑定的
    peer 身份，并进一步验证 profile、authority epoch、binding set 和
    requester boot；无法证明的输入保持 CLOSED 或当前安全状态。
    """

    PROFILE_P2 = 2

    def __init__(
        self,
        *,
        profile_config_hash: str,
        canonical_binding_set_hash: str,
        required_bindings: tuple[TransportBindingSpec, ...],
        startup_proof_streams: tuple[str, ...],
        requester_peer_id: str = "pc",
        authority_peer_id: str = "j6",
        pending_ttl_cap_ns: int = 1_000_000_000,
        uuid_factory: Callable[[], uuid.UUID] = uuid.uuid4,
    ) -> None:
        self._profile_config_hash = self._validate_hash(
            profile_config_hash, "profile_config_hash"
        )
        self._canonical_binding_set_hash = self._validate_hash(
            canonical_binding_set_hash, "canonical_binding_set_hash"
        )
        self._required_bindings = self._validate_bindings(required_bindings)
        self._startup_proof_streams = self._validate_streams(startup_proof_streams)
        self._requester_peer_id = self._validate_peer_id(
            requester_peer_id, "requester_peer_id"
        )
        self._authority_peer_id = self._validate_peer_id(
            authority_peer_id, "authority_peer_id"
        )
        if type(pending_ttl_cap_ns) is not int or pending_ttl_cap_ns <= 0:
            raise TransportSessionError("pending_ttl_cap_ns 必须是正整数纳秒")
        self._pending_ttl_cap_ns = pending_ttl_cap_ns
        self._uuid_factory = uuid_factory
        self._issued: set[uuid.UUID] = set()
        self._authority_boot_id = self._mint_uuid()
        self._authority_run_id = self._mint_uuid()
        self._negotiation: _Negotiation | None = None
        self._idempotency: dict[tuple[uuid.UUID, uuid.UUID], _IdempotencyRecord] = {}
        self._seen_nonces: set[tuple[uuid.UUID, uuid.UUID]] = set()
        self._last_steady_ns: int | None = None
        self._steady_faulted = False
        self._closed_detail = "P2 transport session 尚未协商"

    @classmethod
    def validate_peer_request_config(
        cls,
        *,
        profile_config_hash: str,
        canonical_binding_set_hash: str,
        requested_bindings: tuple[TransportBindingSpec, ...],
        requester_peer_id: str,
        authority_peer_id: str,
        max_transport_age_ns: int,
    ) -> None:
        """校验 PC peer 可声明的静态握手合同，不创建任何 authority 身份。

        PC 只需保证自己将发送的 profile、binding、peer 名称和请求年龄上限
        是受控值。run、boot 和 channel session UUID 只能由真正的 J6
        authority 实例创建，因此这里刻意不复用 ``__init__``，避免 PC 侧
        配置检查看起来像第二个 authority。
        """

        cls._validate_hash(profile_config_hash, "profile_config_hash")
        cls._validate_hash(
            canonical_binding_set_hash, "canonical_binding_set_hash"
        )
        cls._validate_bindings(requested_bindings)
        cls._validate_peer_id(requester_peer_id, "requester_peer_id")
        cls._validate_peer_id(authority_peer_id, "authority_peer_id")
        if type(max_transport_age_ns) is not int or max_transport_age_ns <= 0:
            raise TransportSessionError("max_transport_age_ns 必须是正整数纳秒")

    @property
    def authority_run_id(self) -> uuid.UUID:
        return self._authority_run_id

    @property
    def authority_boot_id(self) -> uuid.UUID:
        return self._authority_boot_id

    def snapshot(self, *, steady_now_ns: int) -> TransportSessionSnapshot:
        """读取当前权威状态；过期 pending 会在读取前确定性关闭。"""

        self._observe_steady_time(steady_now_ns)
        self._expire_if_needed(steady_now_ns)
        return self._snapshot()

    def handle(
        self,
        request: TransportHandshakeRequest,
        *,
        steady_now_ns: int,
    ) -> HandshakeDecision:
        """处理 REQUEST 或 CONFIRM，所有状态变更在此单一入口发生。"""

        self._observe_steady_time(steady_now_ns)
        self._expire_if_needed(steady_now_ns)
        if not isinstance(request, TransportHandshakeRequest):
            return self._rejected(
                request_id=ZERO_UUID,
                client_nonce=ZERO_UUID,
                detail="transport session 请求类型无效",
                domain="COMMON",
                code=1,
            )
        validation = self._validate_request_shape(request)
        if validation is not None:
            return validation
        if self._steady_faulted:
            return self._rejected(
                request_id=request.request_id,
                client_nonce=request.client_nonce,
                detail="authority steady clock 曾回退，必须重新配置 session_manager",
                domain="TRANSPORT",
                code=1,
            )

        key = (request.requester_boot_id, request.request_id)
        existing = self._idempotency.get(key)
        if existing is not None:
            if existing.request.request_fingerprint() != request.request_fingerprint():
                return self._rejected(
                    request_id=request.request_id,
                    client_nonce=request.client_nonce,
                    detail="同一 requester boot/request ID 携带不同 handshake payload",
                    domain="COMMON",
                    code=4,
                )
            if self._record_is_current(existing):
                return existing.decision
            return self._rejected(
                request_id=request.request_id,
                client_nonce=request.client_nonce,
                detail="REQUEST 已被替换或其 pending session 已过期",
                domain="TRANSPORT",
                code=1,
            )

        contract_error = self._validate_contract(request)
        if contract_error is not None:
            return contract_error
        if request.phase is HandshakePhase.REQUEST:
            return self._handle_request(request, steady_now_ns)
        return self._handle_confirm(request)

    def close_current(self, reason: str) -> TransportSessionSnapshot:
        """撤销当前 profile session，供 lifecycle 停用和链路故障调用。

        该操作不生成新 UUID，也不允许旧 pending 恢复；重新激活后必须由
        peer 发起新的 REQUEST。理由只用于审计文本，不能参与控制分支。
        """

        if not isinstance(reason, str) or not reason.strip() or len(reason) > 256:
            raise TransportSessionError("关闭 session 的 reason 必须是受控非空文本")
        self._negotiation = None
        self._closed_detail = reason
        return self._snapshot()

    def observe_startup_proof(
        self,
        proof: StartupProof,
        *,
        steady_now_ns: int,
    ) -> StartupProofDecision:
        """隔离地记录首条证明包；无论结果都不交付业务消费者。"""

        self._observe_steady_time(steady_now_ns)
        self._expire_if_needed(steady_now_ns)
        negotiation = self._negotiation
        if not isinstance(proof, StartupProof):
            return self._proof_rejected("启动证明包类型无效", "COMMON", 1)
        if negotiation is None or not negotiation.confirmed:
            return self._proof_rejected(
                "尚未完成 CONFIRM，启动证明包保持隔离",
                "TRANSPORT",
                1,
            )
        if self._snapshot().ready:
            return self._proof_rejected(
                "当前 session 已 READY；证明包不作为业务数据重放",
                "TRANSPORT",
                1,
            )
        if proof.stream_id not in self._startup_proof_streams:
            return self._proof_rejected(
                "启动证明流未在当前 manifest 注册",
                "INTERFACE",
                4,
            )
        if (
            proof.run_id != self._authority_run_id
            or proof.channel_session_id != negotiation.channel_session_id
            or not self._valid_nonzero_uuid(proof.producer_boot_id)
            or type(proof.sequence) is not int
            or proof.sequence <= 0
        ):
            return self._proof_rejected(
                "启动证明的 session、producer boot 或 sequence 无效",
                "TRANSPORT",
                1,
            )
        assert negotiation.proof_cursors is not None
        cursor = negotiation.proof_cursors.get(proof.stream_id)
        if cursor is not None:
            producer_boot_id, sequence = cursor
            if producer_boot_id != proof.producer_boot_id or proof.sequence <= sequence:
                return self._proof_rejected(
                    "启动证明 producer 轮换或 sequence 未严格递增",
                    "TRANSPORT",
                    4,
                )
        negotiation.proof_cursors[proof.stream_id] = (
            proof.producer_boot_id,
            proof.sequence,
        )
        if set(negotiation.proof_cursors) == set(self._startup_proof_streams):
            self._closed_detail = ""
        return StartupProofDecision(
            accepted=True,
            delivered_to_business=False,
            snapshot=self._snapshot(),
            domain="COMMON",
            code=0,
            detail="启动证明已隔离核对；READY 后仍需重新发送新鲜业务样本",
        )

    def _handle_request(
        self,
        request: TransportHandshakeRequest,
        steady_now_ns: int,
    ) -> HandshakeDecision:
        nonce_key = (request.requester_boot_id, request.client_nonce)
        if nonce_key in self._seen_nonces:
            return self._rejected(
                request_id=request.request_id,
                client_nonce=request.client_nonce,
                detail="同一 requester boot 不得复用 client nonce",
                domain="COMMON",
                code=4,
            )

        # P2 profile 只能有一个当前 peer session。新 REQUEST 是显式重连，
        # 所以先撤销旧 candidate/READY，再原子建立新 pending，旧缓存不会
        # 跨 session 继续被消费。
        self._negotiation = None
        self._closed_detail = "新 REQUEST 已撤销旧 P2 profile session"
        channel_session_id = self._mint_uuid()
        ttl_ns = min(request.max_transport_age_ns, self._pending_ttl_cap_ns)
        negotiation = _Negotiation(
            request=request,
            channel_session_id=channel_session_id,
            expires_steady_ns=steady_now_ns + ttl_ns,
        )
        self._negotiation = negotiation
        self._seen_nonces.add(nonce_key)
        decision = HandshakeDecision(
            accepted=True,
            request_id=request.request_id,
            client_nonce=request.client_nonce,
            snapshot=self._snapshot(),
            domain="COMMON",
            code=0,
            detail="REQUEST 已接受；等待新的 CONFIRM 和隔离 startup proof",
        )
        self._idempotency[(request.requester_boot_id, request.request_id)] = (
            _IdempotencyRecord(
                request=request,
                decision=decision,
                negotiation_id=channel_session_id,
                phase=HandshakePhase.REQUEST,
            )
        )
        return decision

    def _handle_confirm(self, request: TransportHandshakeRequest) -> HandshakeDecision:
        negotiation = self._negotiation
        if negotiation is None:
            return self._rejected(
                request_id=request.request_id,
                client_nonce=request.client_nonce,
                detail="CONFIRM 没有可匹配的未过期 pending session",
                domain="TRANSPORT",
                code=1,
            )
        pending = negotiation.request
        if (
            request.requester_boot_id != pending.requester_boot_id
            or request.client_nonce != pending.client_nonce
            or request.request_id == pending.request_id
            or request.confirmed_channel_session_id != negotiation.channel_session_id
            or request.pending_fingerprint() != pending.pending_fingerprint()
        ):
            return self._rejected(
                request_id=request.request_id,
                client_nonce=request.client_nonce,
                detail="CONFIRM 未精确匹配当前 pending REQUEST",
                domain="TRANSPORT",
                code=1,
            )
        if negotiation.confirmed:
            # 每个 CONFIRM ID 都独立幂等；不同的新 ID 不能再次确认相同的
            # pending，否则重放者可制造不可审计的第二个确认阶段。
            return self._rejected(
                request_id=request.request_id,
                client_nonce=request.client_nonce,
                detail="当前 pending session 已确认，等待 startup proof",
                domain="TRANSPORT",
                code=1,
            )
        negotiation.confirmed = True
        decision = HandshakeDecision(
            accepted=True,
            request_id=request.request_id,
            client_nonce=request.client_nonce,
            snapshot=self._snapshot(),
            domain="COMMON",
            code=0,
            detail="CONFIRM 已接受；尚未 READY，等待隔离 startup proof",
        )
        self._idempotency[(request.requester_boot_id, request.request_id)] = (
            _IdempotencyRecord(
                request=request,
                decision=decision,
                negotiation_id=negotiation.channel_session_id,
                phase=HandshakePhase.CONFIRM,
            )
        )
        return decision

    def _validate_request_shape(
        self, request: TransportHandshakeRequest
    ) -> HandshakeDecision | None:
        if request.schema_version != (1, 0, 0):
            return self._rejected(
                request_id=self._safe_uuid(request.request_id),
                client_nonce=self._safe_uuid(request.client_nonce),
                detail="handshake schema_version 不受支持",
                domain="INTERFACE",
                code=1,
            )
        if not isinstance(request.phase, HandshakePhase):
            return self._rejected(
                request_id=self._safe_uuid(request.request_id),
                client_nonce=self._safe_uuid(request.client_nonce),
                detail="handshake phase 无效",
                domain="COMMON",
                code=1,
            )
        for label, value in (
            ("request_id", request.request_id),
            ("requester_boot_id", request.requester_boot_id),
            ("expected_authority_run_id", request.expected_authority_run_id),
            ("expected_authority_boot_id", request.expected_authority_boot_id),
            ("client_nonce", request.client_nonce),
        ):
            if not self._valid_nonzero_uuid(value):
                return self._rejected(
                    request_id=self._safe_uuid(request.request_id),
                    client_nonce=self._safe_uuid(request.client_nonce),
                    detail=f"{label} 必须是非零 UUID",
                    domain="COMMON",
                    code=1,
                )
        if request.phase is HandshakePhase.REQUEST:
            if request.confirmed_channel_session_id != ZERO_UUID:
                return self._rejected(
                    request_id=request.request_id,
                    client_nonce=request.client_nonce,
                    detail="REQUEST 的 confirmed_channel_session_id 必须为零 UUID",
                    domain="COMMON",
                    code=1,
                )
        elif not self._valid_nonzero_uuid(request.confirmed_channel_session_id):
            return self._rejected(
                request_id=request.request_id,
                client_nonce=request.client_nonce,
                detail="CONFIRM 必须回显非零 authority channel session UUID",
                domain="COMMON",
                code=1,
            )
        if type(request.generated_stamp_ns) is not int or request.generated_stamp_ns <= 0:
            return self._rejected(
                request_id=request.request_id,
                client_nonce=request.client_nonce,
                detail="handshake generated_stamp 必须是正整数纳秒",
                domain="COMMON",
                code=1,
            )
        if type(request.max_transport_age_ns) is not int or request.max_transport_age_ns <= 0:
            return self._rejected(
                request_id=request.request_id,
                client_nonce=request.client_nonce,
                detail="handshake max_transport_age 必须是正整数纳秒",
                domain="COMMON",
                code=1,
            )
        return None

    def _validate_contract(
        self, request: TransportHandshakeRequest
    ) -> HandshakeDecision | None:
        if (
            request.expected_authority_run_id != self._authority_run_id
            or request.expected_authority_boot_id != self._authority_boot_id
        ):
            return self._rejected(
                request_id=request.request_id,
                client_nonce=request.client_nonce,
                detail="handshake 绑定的 authority run/boot 不是当前 epoch",
                domain="TRANSPORT",
                code=1,
            )
        if request.requested_profile != self.PROFILE_P2:
            return self._rejected(
                request_id=request.request_id,
                client_nonce=request.client_nonce,
                detail="当前 authority 仅接受 P2 transport profile",
                domain="COMMON",
                code=6,
            )
        if (
            request.requester_peer_id != self._requester_peer_id
            or request.authority_peer_id != self._authority_peer_id
        ):
            return self._rejected(
                request_id=request.request_id,
                client_nonce=request.client_nonce,
                detail="请求 peer identity 不匹配已绑定的 transport endpoint",
                domain="COMMON",
                code=5,
            )
        if request.profile_config_hash != self._profile_config_hash:
            return self._rejected(
                request_id=request.request_id,
                client_nonce=request.client_nonce,
                detail="profile_config_hash 与 authority 已冻结配置不一致",
                domain="INTERFACE",
                code=4,
            )
        if request.canonical_binding_set_hash != self._canonical_binding_set_hash:
            return self._rejected(
                request_id=request.request_id,
                client_nonce=request.client_nonce,
                detail="canonical_binding_set_hash 与 authority 已冻结 binding set 不一致",
                domain="INTERFACE",
                code=4,
            )
        try:
            bindings = self._validate_bindings(request.requested_bindings)
        except TransportSessionError as exc:
            return self._rejected(
                request_id=request.request_id,
                client_nonce=request.client_nonce,
                detail=str(exc),
                domain="INTERFACE",
                code=4,
            )
        if bindings != self._required_bindings:
            return self._rejected(
                request_id=request.request_id,
                client_nonce=request.client_nonce,
                detail="requested_bindings 未精确匹配当前 profile manifest",
                domain="INTERFACE",
                code=4,
            )
        return None

    def _record_is_current(self, record: _IdempotencyRecord) -> bool:
        negotiation = self._negotiation
        if negotiation is None or record.negotiation_id != negotiation.channel_session_id:
            return False
        # 当前 session 内每个阶段的网络重试必须返回同一结果。返回缓存的
        # REQUEST response 不会改变 confirmed/READY 状态；它只避免把重试
        # 误判为新 REQUEST 或 nonce 重用。替换、过期或关闭后本函数为 False。
        return True

    def _observe_steady_time(self, steady_now_ns: int) -> None:
        if type(steady_now_ns) is not int or steady_now_ns < 0:
            raise TransportSessionError("steady_now_ns 必须是非负整数纳秒")
        if self._last_steady_ns is not None and steady_now_ns < self._last_steady_ns:
            self._negotiation = None
            self._steady_faulted = True
            self._closed_detail = "authority steady clock 回退，已关闭 P2 transport session"
        self._last_steady_ns = steady_now_ns

    def _expire_if_needed(self, steady_now_ns: int) -> None:
        negotiation = self._negotiation
        # request 的 max_transport_age 与 authority cap 只约束 pre-READY
        # pending 窗口。所有 required proof 已到齐后，会话由短周期权威状态、
        # transport 链路和显式 close_current 维持；继续套用握手 TTL 会让一个
        # 已 READY 的合法会话在约 1 秒后无条件自毁。
        if (
            negotiation is not None
            and not self._negotiation_is_ready(negotiation)
            and steady_now_ns >= negotiation.expires_steady_ns
        ):
            self._negotiation = None
            self._closed_detail = "P2 pending transport session 已按 steady TTL 过期"

    def _negotiation_is_ready(self, negotiation: _Negotiation) -> bool:
        assert negotiation.proof_cursors is not None
        return bool(
            negotiation.confirmed
            and set(negotiation.proof_cursors) == set(self._startup_proof_streams)
        )

    def _snapshot(self) -> TransportSessionSnapshot:
        negotiation = self._negotiation
        if negotiation is None:
            return TransportSessionSnapshot(
                authority_run_id=self._authority_run_id,
                authority_boot_id=self._authority_boot_id,
                channel_session_id=ZERO_UUID,
                requester_boot_id=ZERO_UUID,
                phase=TransportSessionPhase.CLOSED,
                bindings=(),
                required_proof_streams=self._startup_proof_streams,
                proven_streams=(),
                detail=self._closed_detail,
            )
        assert negotiation.proof_cursors is not None
        proof_streams = tuple(sorted(negotiation.proof_cursors))
        phase = (
            TransportSessionPhase.READY
            if self._negotiation_is_ready(negotiation)
            else TransportSessionPhase.NEGOTIATING
        )
        return TransportSessionSnapshot(
            authority_run_id=self._authority_run_id,
            authority_boot_id=self._authority_boot_id,
            channel_session_id=negotiation.channel_session_id,
            requester_boot_id=negotiation.request.requester_boot_id,
            phase=phase,
            bindings=self._required_bindings,
            required_proof_streams=self._startup_proof_streams,
            proven_streams=proof_streams,
            detail=(
                "所有 required startup proof 均已隔离核对"
                if phase is TransportSessionPhase.READY
                else "等待 CONFIRM 或 manifest required startup proof"
            ),
        )

    def _rejected(
        self,
        *,
        request_id: uuid.UUID,
        client_nonce: uuid.UUID,
        detail: str,
        domain: str,
        code: int,
    ) -> HandshakeDecision:
        return HandshakeDecision(
            accepted=False,
            request_id=request_id,
            client_nonce=client_nonce,
            snapshot=self._snapshot(),
            domain=domain,
            code=code,
            detail=detail,
        )

    def _proof_rejected(
        self, detail: str, domain: str, code: int
    ) -> StartupProofDecision:
        return StartupProofDecision(
            accepted=False,
            delivered_to_business=False,
            snapshot=self._snapshot(),
            domain=domain,
            code=code,
            detail=detail,
        )

    def _mint_uuid(self) -> uuid.UUID:
        value = self._uuid_factory()
        if not self._valid_nonzero_uuid(value) or value in self._issued:
            raise TransportSessionError("UUID factory 返回零、重复或非法 UUID")
        self._issued.add(value)
        return value

    @staticmethod
    def _validate_hash(value: str, label: str) -> str:
        if not isinstance(value, str) or not value or value != value.strip() or len(value) > 128:
            raise TransportSessionError(f"{label} 必须是非空且不超过 128 字符的受控值")
        return value

    @staticmethod
    def _validate_peer_id(value: str, label: str) -> str:
        if not isinstance(value, str) or not value or value != value.strip() or len(value) > 64:
            raise TransportSessionError(f"{label} 必须是非空且不超过 64 字符的受控值")
        return value

    @classmethod
    def _validate_bindings(
        cls, value: tuple[TransportBindingSpec, ...]
    ) -> tuple[TransportBindingSpec, ...]:
        if not isinstance(value, tuple) or not value:
            raise TransportSessionError("requested_bindings 必须是非空 tuple")
        if any(not isinstance(item, TransportBindingSpec) for item in value):
            raise TransportSessionError("requested_bindings 包含无效 binding 类型")
        if tuple(sorted(value)) != value:
            raise TransportSessionError("requested_bindings 必须按规范顺序排序")
        if len(set(value)) != len(value):
            raise TransportSessionError("requested_bindings 不得重复")
        for binding in value:
            for label, text, limit in (
                ("binding_id", binding.binding_id, 64),
                ("stream_id", binding.stream_id, 64),
                ("ros_name", binding.ros_name, 128),
                ("ros_type", binding.ros_type, 128),
                ("type_hash", binding.type_hash, 128),
                ("qos_profile_id", binding.qos_profile_id, 64),
            ):
                if not isinstance(text, str) or not text or text != text.strip() or len(text) > limit:
                    raise TransportSessionError(f"binding {label} 无效")
            if type(binding.direction) is not int or binding.direction <= 0:
                raise TransportSessionError("binding direction 无效")
            if type(binding.transport_kind) is not int or binding.transport_kind <= 0:
                raise TransportSessionError("binding transport_kind 无效")
            if type(binding.required) is not bool or type(binding.safety_critical) is not bool:
                raise TransportSessionError("binding required/safety_critical 必须是 bool")
        return value

    @staticmethod
    def _validate_streams(value: tuple[str, ...]) -> tuple[str, ...]:
        if not isinstance(value, tuple) or not value:
            raise TransportSessionError("startup_proof_streams 必须是非空 tuple")
        if tuple(sorted(value)) != value or len(set(value)) != len(value):
            raise TransportSessionError("startup_proof_streams 必须唯一且规范排序")
        for stream in value:
            if not isinstance(stream, str) or not stream or stream != stream.strip() or len(stream) > 128:
                raise TransportSessionError("startup proof stream 名称无效")
        return value

    @staticmethod
    def _valid_nonzero_uuid(value: object) -> bool:
        return isinstance(value, uuid.UUID) and value != ZERO_UUID

    @staticmethod
    def _safe_uuid(value: object) -> uuid.UUID:
        return value if isinstance(value, uuid.UUID) else ZERO_UUID
