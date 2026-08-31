"""P2 transport-session 的薄 ROS 2 边界。

J6 authority 和 PC peer 共享 :mod:`core.transport_session` 的同一份握手
契约。本模块只做 ROS service/topic 与纯逻辑值对象的转换，不能替代 peer
身份绑定、真实跨机 transport 或 P2 HIL 配置。当前 local-DDS smoke 使用
显式 ``synthetic_fixture`` 标记，仅验证 wire 字段和状态机集成。
"""

from __future__ import annotations

import copy
import json
import uuid
from collections.abc import Callable
from dataclasses import dataclass

import rclpy
from dg202604_interfaces.msg import TransportBinding, TransportSessionState
from dg202604_interfaces.srv import EstablishTransportSession
from rclpy.clock import Clock, ClockType
from rclpy.lifecycle import LifecycleNode, State, TransitionCallbackReturn
from rclpy.node import Node

from ..core.identity_clock import ZERO_UUID
from ..core.transport_session import (
    HandshakeDecision,
    HandshakePhase,
    StartupProof,
    StartupProofDecision,
    TransportBindingSpec,
    TransportHandshakeRequest,
    TransportSessionAuthority,
    TransportSessionError,
    TransportSessionPhase,
    TransportSessionSnapshot,
)
from .common import (
    duration_to_ns,
    freshness_time_quality_valid,
    set_context,
    set_freshness,
    set_result,
    spin_node_until_shutdown,
    time_from_msg,
    uuid_from_msg,
    uuid_to_msg,
    zero_duration,
)
from .safety_ros import TRANSPORT_SESSION_QOS


_SERVICE_NAME = "transport/session/establish"
_STATE_TOPIC = "transport/session_state"


def _transport_state_time_current(
    message: TransportSessionState,
    *,
    received_steady_ns: int,
    now_steady_ns: int,
    now_ros_ns: int,
) -> bool:
    """同时检查 authority state 的源时间和本地短租约。

    DDS lifespan 不能替代应用层判断；跨机 state 必须带同步且有效的源时间，
    本地缓存也不能超过消息声明的 ``valid_for`` 或 transport age 上限。
    steady time 只在 PC 本机内部比较，绝不拿两台机器的 steady 值互减。
    """

    if (
        type(received_steady_ns) is not int
        or type(now_steady_ns) is not int
        or type(now_ros_ns) is not int
    ):
        return False
    freshness = message.freshness
    generated_ns = time_from_msg(freshness.generated_stamp)
    max_age_ns = duration_to_ns(freshness.max_transport_age)
    valid_for_ns = duration_to_ns(freshness.valid_for)
    local_age_ns = now_steady_ns - received_steady_ns
    source_age_ns = now_ros_ns - generated_ns
    return bool(
        generated_ns > 0
        and max_age_ns > 0
        and valid_for_ns > 0
        and freshness_time_quality_valid(freshness)
        and local_age_ns >= 0
        and local_age_ns <= min(valid_for_ns, max_age_ns)
        and source_age_ns >= 0
        and source_age_ns <= max_age_ns
    )


@dataclass(frozen=True)
class PeerSessionConfig:
    """PC peer 发送的受控 P2 handshake 常量。"""

    profile_config_hash: str
    canonical_binding_set_hash: str
    requested_bindings: tuple[TransportBindingSpec, ...]
    max_transport_age_ns: int
    requester_peer_id: str = "pc"
    authority_peer_id: str = "j6"


def binding_from_message(message: TransportBinding) -> TransportBindingSpec:
    """保留 wire 的所有字段，最终合法性由核心 authority 一次性判断。"""

    return TransportBindingSpec(
        binding_id=message.binding_id,
        stream_id=message.stream_id,
        direction=int(message.direction),
        transport_kind=int(message.transport_kind),
        ros_name=message.ros_name,
        ros_type=message.ros_type,
        type_hash=message.type_hash,
        qos_profile_id=message.qos_profile_id,
        required=bool(message.required),
        safety_critical=bool(message.safety_critical),
    )


def binding_to_message(value: TransportBindingSpec) -> TransportBinding:
    message = TransportBinding()
    message.binding_id = value.binding_id
    message.stream_id = value.stream_id
    message.direction = value.direction
    message.transport_kind = value.transport_kind
    message.ros_name = value.ros_name
    message.ros_type = value.ros_type
    message.type_hash = value.type_hash
    message.qos_profile_id = value.qos_profile_id
    message.required = value.required
    message.safety_critical = value.safety_critical
    return message


def request_from_message(
    message: EstablishTransportSession.Request,
) -> TransportHandshakeRequest:
    """将 service request 精确映射到纯逻辑输入，不猜测缺失字段。"""

    return TransportHandshakeRequest(
        schema_version=(
            int(message.schema_version.major),
            int(message.schema_version.minor),
            int(message.schema_version.patch),
        ),
        phase=HandshakePhase(int(message.phase)),
        request_id=uuid_from_msg(message.request_id),
        requester_boot_id=uuid_from_msg(message.requester_boot_id),
        expected_authority_run_id=uuid_from_msg(message.expected_authority_run_id),
        expected_authority_boot_id=uuid_from_msg(message.expected_authority_boot_id),
        client_nonce=uuid_from_msg(message.client_nonce),
        confirmed_channel_session_id=uuid_from_msg(
            message.confirmed_channel_session_id
        ),
        requested_profile=int(message.requested_profile),
        requester_peer_id=message.requester_peer_id,
        authority_peer_id=message.authority_peer_id,
        profile_config_hash=message.profile_config_hash,
        canonical_binding_set_hash=message.canonical_binding_set_hash,
        generated_stamp_ns=time_from_msg(message.generated_stamp),
        max_transport_age_ns=duration_to_ns(message.max_transport_age),
        requested_bindings=tuple(binding_from_message(item) for item in message.requested_bindings),
    )


def request_to_message(value: TransportHandshakeRequest) -> EstablishTransportSession.Request:
    """PC peer 只回显 authority 已分配的 session，不能自行生成 UUID。"""

    from .common import time_to_msg

    message = EstablishTransportSession.Request()
    (
        message.schema_version.major,
        message.schema_version.minor,
        message.schema_version.patch,
    ) = value.schema_version
    message.phase = value.phase.value
    message.request_id = uuid_to_msg(value.request_id)
    message.requester_boot_id = uuid_to_msg(value.requester_boot_id)
    message.expected_authority_run_id = uuid_to_msg(value.expected_authority_run_id)
    message.expected_authority_boot_id = uuid_to_msg(value.expected_authority_boot_id)
    message.client_nonce = uuid_to_msg(value.client_nonce)
    message.confirmed_channel_session_id = uuid_to_msg(
        value.confirmed_channel_session_id
    )
    message.requested_profile = value.requested_profile
    message.requester_peer_id = value.requester_peer_id
    message.authority_peer_id = value.authority_peer_id
    message.profile_config_hash = value.profile_config_hash
    message.canonical_binding_set_hash = value.canonical_binding_set_hash
    message.generated_stamp = time_to_msg(value.generated_stamp_ns)
    message.max_transport_age.sec = value.max_transport_age_ns // 1_000_000_000
    message.max_transport_age.nanosec = value.max_transport_age_ns % 1_000_000_000
    message.requested_bindings = [binding_to_message(item) for item in value.requested_bindings]
    return message


class P2SessionManager(LifecycleNode):
    """J6 authority 的 lifecycle service server。

    本节点不从当前 P1 profile 推测 P2 配置。没有由部署层提供的 profile
    hash、binding hash、规范 binding 列表和 proof 流集合时，configure 必须
    失败；这样本地 smoke 的参数不会被误作 J6 HIL 配置。
    """

    def __init__(self) -> None:
        super().__init__("session_manager", enable_communication_interface=True)
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", False)
        self.declare_parameter("profile_config_hash", "")
        self.declare_parameter("canonical_binding_set_hash", "")
        self.declare_parameter("required_bindings_json", "")
        self.declare_parameter("startup_proof_streams_json", "")
        self.declare_parameter("pending_ttl_cap_ms", 1_000)
        self.declare_parameter("requester_peer_id", "pc")
        self.declare_parameter("authority_peer_id", "j6")
        self.declare_parameter("synthetic_fixture", False)
        self._authority: TransportSessionAuthority | None = None
        self._publisher = None
        self._service = None
        self._timer = None
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._sequence = 0

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        try:
            bindings = _bindings_from_json(
                self.get_parameter("required_bindings_json").value
            )
            proof_streams = _strings_from_json(
                self.get_parameter("startup_proof_streams_json").value,
                "startup_proof_streams_json",
            )
            ttl_ms = self.get_parameter("pending_ttl_cap_ms").value
            if type(ttl_ms) is not int or ttl_ms <= 0:
                raise TransportSessionError("pending_ttl_cap_ms 必须是正整数")
            self._authority = TransportSessionAuthority(
                profile_config_hash=self.get_parameter("profile_config_hash").value,
                canonical_binding_set_hash=self.get_parameter(
                    "canonical_binding_set_hash"
                ).value,
                required_bindings=bindings,
                startup_proof_streams=proof_streams,
                requester_peer_id=self.get_parameter("requester_peer_id").value,
                authority_peer_id=self.get_parameter("authority_peer_id").value,
                pending_ttl_cap_ns=ttl_ms * 1_000_000,
            )
            self._publisher = self.create_lifecycle_publisher(
                TransportSessionState,
                _STATE_TOPIC,
                TRANSPORT_SESSION_QOS,
            )
            self._service = self.create_service(
                EstablishTransportSession,
                _SERVICE_NAME,
                self._on_establish,
            )
            self._timer = self.create_timer(
                0.05,
                self._publish_snapshot,
                clock=self._steady_clock,
            )
            return super().on_configure(state)
        except (TransportSessionError, TypeError, ValueError, json.JSONDecodeError) as exc:
            self.get_logger().error(f"P2 session_manager configuration rejected: {exc}")
            return TransitionCallbackReturn.FAILURE

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        if self._authority is None or self._publisher is None:
            return TransitionCallbackReturn.FAILURE
        result = super().on_activate(state)
        if result == TransitionCallbackReturn.SUCCESS:
            self._publish_snapshot()
        return result

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        # 停用是明确的 session 边界；下一次激活只能重新握手，绝不能发布
        # 上一轮 READY。即使随后 topic 停止，消费者也会在短租约到期后停机。
        if self._authority is not None:
            self._authority.close_current("P2 session_manager lifecycle deactivated")
            self._publish_snapshot()
        return super().on_deactivate(state)

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        if self._timer is not None:
            self.destroy_timer(self._timer)
            self._timer = None
        if self._service is not None:
            self.destroy_service(self._service)
            self._service = None
        self._publisher = None
        self._authority = None
        return super().on_cleanup(state)

    def submit_startup_proof(self, proof: StartupProof) -> StartupProofDecision:
        """由未来 P2 ingress adapter 调用的隔离 proof gate。

        方法不接受业务 payload，也没有消费者回调；其唯一输出是 authority
        状态。真实 adapter 仍必须先绑定已认证连接和 manifest stream，再把
        已提取的 identity/sequence 交给这里。
        """

        if self._authority is None:
            raise RuntimeError("P2 session_manager 尚未配置")
        decision = self._authority.observe_startup_proof(
            proof,
            steady_now_ns=self._steady_clock.now().nanoseconds,
        )
        self._publish_snapshot()
        return decision

    def _on_establish(
        self,
        request: EstablishTransportSession.Request,
        response: EstablishTransportSession.Response,
    ) -> EstablishTransportSession.Response:
        authority = self._authority
        if authority is None:
            set_result(
                response.status,
                success=False,
                domain="COMMON",
                code=2,
                detail="P2 session_manager 尚未配置",
            )
            return response
        try:
            decision = authority.handle(
                request_from_message(request),
                steady_now_ns=self._steady_clock.now().nanoseconds,
            )
        except (TransportSessionError, TypeError, ValueError) as exc:
            decision = HandshakeDecision(
                accepted=False,
                request_id=ZERO_UUID,
                client_nonce=ZERO_UUID,
                snapshot=authority.snapshot(
                    steady_now_ns=self._steady_clock.now().nanoseconds
                ),
                domain="COMMON",
                code=1,
                detail=f"无法解析 transport session request: {exc}",
            )
        self._fill_response(response, decision, request.phase)
        self._publish_snapshot()
        return response

    def _fill_response(
        self,
        response: EstablishTransportSession.Response,
        decision: HandshakeDecision,
        requested_phase: int,
    ) -> None:
        response.accepted = decision.accepted
        response.phase = (
            EstablishTransportSession.Response.RESPONSE_REQUEST
            if requested_phase == EstablishTransportSession.Request.REQUEST
            else EstablishTransportSession.Response.RESPONSE_CONFIRM
        )
        response.request_id = uuid_to_msg(decision.request_id)
        response.client_nonce = uuid_to_msg(decision.client_nonce)
        response.authority_run_id = uuid_to_msg(decision.snapshot.authority_run_id)
        response.authority_boot_id = uuid_to_msg(decision.snapshot.authority_boot_id)
        response.accepted_binding_set_hash = (
            self.get_parameter("canonical_binding_set_hash").value
            if decision.accepted
            else ""
        )
        response.session_state = self._state_message(decision.snapshot)
        set_result(
            response.status,
            success=decision.accepted,
            domain=decision.domain,
            code=decision.code,
            detail=decision.detail,
        )

    def _publish_snapshot(self) -> None:
        if self._authority is None or self._publisher is None:
            return
        if not self._publisher.is_activated:
            return
        snapshot = self._authority.snapshot(
            steady_now_ns=self._steady_clock.now().nanoseconds
        )
        self._publisher.publish(self._state_message(snapshot))

    def _state_message(self, snapshot: TransportSessionSnapshot) -> TransportSessionState:
        self._sequence += 1
        message = TransportSessionState()
        set_context(
            message.context,
            run_id=snapshot.authority_run_id,
            producer_boot_id=snapshot.authority_boot_id,
            channel_session_id=snapshot.channel_session_id,
            sequence=self._sequence,
            source="synthetic_fixture"
            if self.get_parameter("synthetic_fixture").value
            else "session_manager",
        )
        if self.get_parameter("synthetic_fixture").value:
            message.context.has_test_id = True
            message.context.test_id = "synthetic_fixture_p2_02_transport_session"
        now_ns = max(1, self.get_clock().now().nanoseconds)
        set_freshness(
            message.freshness,
            stamp_ns=now_ns,
            max_age_ms=100,
            valid_for_ms=300,
            sim_time=bool(self.get_parameter("use_sim_time").value),
        )
        message.local_peer_id = self.get_parameter("authority_peer_id").value
        message.remote_peer_id = self.get_parameter("requester_peer_id").value
        message.state = {
            TransportSessionPhase.CLOSED: TransportSessionState.CLOSED,
            TransportSessionPhase.NEGOTIATING: TransportSessionState.NEGOTIATING,
            TransportSessionPhase.READY: TransportSessionState.READY,
        }[snapshot.phase]
        message.bindings = [binding_to_message(item) for item in snapshot.bindings]
        message.heartbeat_age = zero_duration()
        message.sequence_gap_count = 0
        message.duplicate_count = 0
        message.out_of_order_count = 0
        message.dropped_count = 0
        message.rtt_valid = False
        message.rtt = zero_duration()
        message.data_age_valid = True
        message.data_age = zero_duration()
        message.time_quality = copy.deepcopy(message.freshness.time_quality)
        if snapshot.phase is TransportSessionPhase.READY:
            set_result(message.status, success=True, domain="COMMON", code=0, detail=snapshot.detail)
        elif snapshot.phase is TransportSessionPhase.NEGOTIATING:
            # 对 state 消费者而言，NEGOTIATING 仍不是可用 session；service 的
            # accepted 字段单独表达 RPC 接受，绝不能被解释为 motion readiness。
            set_result(message.status, success=False, domain="COMMON", code=2, detail=snapshot.detail)
        else:
            set_result(message.status, success=False, domain="TRANSPORT", code=1, detail=snapshot.detail)
        return message


class P2SessionPeer(Node):
    """PC 侧非权威 peer：只发 REQUEST/CONFIRM，并等待权威 READY。

    ``auto_begin`` 仅供独立 ``p2_session_peer`` 进程在显式启动时完成一次
    bootstrap。它只在 authority 已发布 CLOSED 时发起 REQUEST，失败、会话
    轮换或 READY 后都不会自动重试或重开会话；恢复必须由部署编排重新启动
    peer 或显式调用 ``begin``。这样 transport 重连不能绕过上层停车和重新
    门禁边界。
    """

    def __init__(
        self,
        *,
        config: PeerSessionConfig | None = None,
        uuid_factory: Callable[[], uuid.UUID] = uuid.uuid4,
        service_name: str = _SERVICE_NAME,
        state_topic: str = _STATE_TOPIC,
        auto_begin: bool = False,
    ) -> None:
        super().__init__("session_peer")
        if config is None:
            self.declare_parameter("profile_config_hash", "")
            self.declare_parameter("canonical_binding_set_hash", "")
            self.declare_parameter("required_bindings_json", "")
            self.declare_parameter("max_transport_age_ms", 1_000)
            self.declare_parameter("requester_peer_id", "pc")
            self.declare_parameter("authority_peer_id", "j6")
            config = _peer_config_from_parameter_values(
                profile_config_hash=self.get_parameter("profile_config_hash").value,
                canonical_binding_set_hash=self.get_parameter(
                    "canonical_binding_set_hash"
                ).value,
                required_bindings_json=self.get_parameter(
                    "required_bindings_json"
                ).value,
                max_transport_age_ms=self.get_parameter(
                    "max_transport_age_ms"
                ).value,
                requester_peer_id=self.get_parameter("requester_peer_id").value,
                authority_peer_id=self.get_parameter("authority_peer_id").value,
            )
        if type(auto_begin) is not bool:
            raise TypeError("auto_begin 必须是 bool")
        self._config = _validate_peer_config(config)
        self._uuid_factory = uuid_factory
        self._issued: set[uuid.UUID] = set()
        self._requester_boot_id = self._mint_uuid()
        self._service = self.create_client(EstablishTransportSession, service_name)
        self._subscription = self.create_subscription(
            TransportSessionState,
            state_topic,
            self._on_state,
            TRANSPORT_SESSION_QOS,
        )
        self._request: TransportHandshakeRequest | None = None
        self._confirm: TransportHandshakeRequest | None = None
        self._candidate_channel_id = ZERO_UUID
        self._confirmed_channel_id = ZERO_UUID
        self._authority_run_id = ZERO_UUID
        self._authority_boot_id = ZERO_UUID
        self._authoritative_state: TransportSessionState | None = None
        self._authoritative_state_received_steady_ns: int | None = None
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._last_error = "等待 authority transport/session_state"
        self._auto_begin = auto_begin
        self._auto_bootstrap_attempted = False
        self._auto_bootstrap_terminal = False
        self._auto_request_future = None
        self._auto_confirm_future = None
        self._auto_timer = (
            self.create_timer(0.05, self._drive_auto_bootstrap)
            if self._auto_begin
            else None
        )

    @property
    def service_ready(self) -> bool:
        return self._service.service_is_ready()

    @property
    def active_session_id(self) -> uuid.UUID | None:
        """只有 CONFIRM 和 authority READY 同时成立时才暴露 sidecar session。"""

        state = self._authoritative_state
        if (
            state is None
            or self._confirmed_channel_id == ZERO_UUID
            or state.state != TransportSessionState.READY
        ):
            return None
        received_steady_ns = self._authoritative_state_received_steady_ns
        if received_steady_ns is None or not _transport_state_time_current(
            state,
            received_steady_ns=received_steady_ns,
            now_steady_ns=self._steady_clock.now().nanoseconds,
            now_ros_ns=self.get_clock().now().nanoseconds,
        ):
            self._revoke_local_session(
                "authority READY state 的源时间、时间质量或本地短租约已失效"
            )
            return None
        try:
            if (
                uuid_from_msg(state.context.run_id) != self._authority_run_id
                or uuid_from_msg(state.context.producer_boot_id) != self._authority_boot_id
                or uuid_from_msg(state.context.channel_session_id)
                != self._confirmed_channel_id
                or not state.status.success
            ):
                return None
        except (TypeError, ValueError):
            return None
        return self._confirmed_channel_id

    @property
    def last_error(self) -> str:
        return self._last_error

    def begin(self):
        """发送 REQUEST；authority 仍 CLOSED/NEGOTIATING 时也允许 bootstrap。"""

        if self._authoritative_state is None:
            raise RuntimeError("尚未收到 authority transport/session_state")
        try:
            authority_run_id = uuid_from_msg(self._authoritative_state.context.run_id)
            authority_boot_id = uuid_from_msg(
                self._authoritative_state.context.producer_boot_id
            )
        except (TypeError, ValueError) as exc:
            raise RuntimeError(f"authority state identity 无效: {exc}") from exc
        if authority_run_id == ZERO_UUID or authority_boot_id == ZERO_UUID:
            raise RuntimeError("authority state 尚未给出非零 run/boot identity")
        self._authority_run_id = authority_run_id
        self._authority_boot_id = authority_boot_id
        self._candidate_channel_id = ZERO_UUID
        self._confirmed_channel_id = ZERO_UUID
        generated_stamp_ns = max(1, self.get_clock().now().nanoseconds)
        self._request = TransportHandshakeRequest(
            schema_version=(1, 0, 0),
            phase=HandshakePhase.REQUEST,
            request_id=self._mint_uuid(),
            requester_boot_id=self._requester_boot_id,
            expected_authority_run_id=authority_run_id,
            expected_authority_boot_id=authority_boot_id,
            client_nonce=self._mint_uuid(),
            confirmed_channel_session_id=ZERO_UUID,
            requested_profile=TransportSessionAuthority.PROFILE_P2,
            requester_peer_id=self._config.requester_peer_id,
            authority_peer_id=self._config.authority_peer_id,
            profile_config_hash=self._config.profile_config_hash,
            canonical_binding_set_hash=self._config.canonical_binding_set_hash,
            generated_stamp_ns=generated_stamp_ns,
            max_transport_age_ns=self._config.max_transport_age_ns,
            requested_bindings=self._config.requested_bindings,
        )
        return self._service.call_async(request_to_message(self._request))

    def accept_request_response(self, response: EstablishTransportSession.Response):
        """校验 REQUEST response 后发送独立 ID 的 CONFIRM。"""

        request = self._request
        if request is None:
            raise RuntimeError("没有可确认的 REQUEST")
        if not self._response_matches(response, request, response_phase=1):
            raise RuntimeError(self._last_error)
        try:
            channel_id = uuid_from_msg(response.session_state.context.channel_session_id)
        except (TypeError, ValueError) as exc:
            raise RuntimeError(f"REQUEST response channel UUID 无效: {exc}") from exc
        if channel_id == ZERO_UUID or response.session_state.state != TransportSessionState.NEGOTIATING:
            self._last_error = "REQUEST response 未提供 NEGOTIATING 的 authority candidate session"
            raise RuntimeError(self._last_error)
        self._candidate_channel_id = channel_id
        confirm = TransportHandshakeRequest(
            schema_version=request.schema_version,
            phase=HandshakePhase.CONFIRM,
            request_id=self._mint_uuid(),
            requester_boot_id=request.requester_boot_id,
            expected_authority_run_id=request.expected_authority_run_id,
            expected_authority_boot_id=request.expected_authority_boot_id,
            client_nonce=request.client_nonce,
            confirmed_channel_session_id=channel_id,
            requested_profile=request.requested_profile,
            requester_peer_id=request.requester_peer_id,
            authority_peer_id=request.authority_peer_id,
            profile_config_hash=request.profile_config_hash,
            canonical_binding_set_hash=request.canonical_binding_set_hash,
            generated_stamp_ns=request.generated_stamp_ns,
            max_transport_age_ns=request.max_transport_age_ns,
            requested_bindings=request.requested_bindings,
        )
        self._confirm = confirm
        return self._service.call_async(request_to_message(confirm))

    def accept_confirm_response(self, response: EstablishTransportSession.Response) -> None:
        """CONFIRM 成功后仍只记录 candidate，等待 authority topic 真正 READY。"""

        request = self._confirm
        if request is None or self._candidate_channel_id == ZERO_UUID:
            raise RuntimeError("没有待验证的 authority candidate session")
        if not self._response_matches(response, request, response_phase=2):
            raise RuntimeError(self._last_error)
        try:
            response_channel = uuid_from_msg(response.session_state.context.channel_session_id)
        except (TypeError, ValueError) as exc:
            raise RuntimeError(f"CONFIRM response channel UUID 无效: {exc}") from exc
        if (
            response_channel != self._candidate_channel_id
            or response.session_state.state != TransportSessionState.NEGOTIATING
        ):
            self._last_error = "CONFIRM response 未精确回显 authority candidate session"
            raise RuntimeError(self._last_error)
        self._confirmed_channel_id = self._candidate_channel_id

    def _response_matches(
        self,
        response: EstablishTransportSession.Response,
        expected: TransportHandshakeRequest,
        *,
        response_phase: int,
    ) -> bool:
        try:
            if not response.accepted:
                self._last_error = "authority response 未接受当前 handshake phase"
                return False
            if int(response.phase) != response_phase:
                self._last_error = "authority response phase 与当前 handshake phase 不匹配"
                return False
            if uuid_from_msg(response.request_id) != expected.request_id:
                self._last_error = "authority response request ID 与本地保存的 phase request ID 不匹配"
                return False
            if uuid_from_msg(response.client_nonce) != expected.client_nonce:
                self._last_error = "authority response client nonce 与当前 handshake 不匹配"
                return False
            if uuid_from_msg(response.authority_run_id) != expected.expected_authority_run_id:
                self._last_error = "authority response run ID 与当前 authority epoch 不匹配"
                return False
            if uuid_from_msg(response.authority_boot_id) != expected.expected_authority_boot_id:
                self._last_error = "authority response boot ID 与当前 authority epoch 不匹配"
                return False
            if (
                response.accepted_binding_set_hash
                != self._config.canonical_binding_set_hash
            ):
                self._last_error = "authority response binding hash 与冻结 profile 不匹配"
                return False
        except (TypeError, ValueError):
            self._last_error = "authority response 的 UUID 或 phase wire 字段无效"
            return False
        return True

    def _on_state(self, message: TransportSessionState) -> None:
        # topic 是唯一权威 READY 信号；response 永远不能单独授权 PC sidecar。
        received_steady_ns = self._steady_clock.now().nanoseconds
        received_ros_ns = self.get_clock().now().nanoseconds
        try:
            run_id = uuid_from_msg(message.context.run_id)
            boot_id = uuid_from_msg(message.context.producer_boot_id)
            channel_id = uuid_from_msg(message.context.channel_session_id)
        except (TypeError, ValueError):
            self._revoke_local_session("authority state identity 无效")
            return
        if run_id == ZERO_UUID or boot_id == ZERO_UUID:
            self._revoke_local_session("authority state 缺少非零 run/boot identity")
            return
        if (
            message.local_peer_id != self._config.authority_peer_id
            or message.remote_peer_id != self._config.requester_peer_id
        ):
            self._revoke_local_session(
                "authority state 的 local/remote peer identity 不匹配"
            )
            return
        if not _transport_state_time_current(
            message,
            received_steady_ns=received_steady_ns,
            now_steady_ns=received_steady_ns,
            now_ros_ns=received_ros_ns,
        ):
            self._revoke_local_session(
                "authority state 的源时间、时间质量或短租约无效"
            )
            return
        self._authoritative_state = copy.deepcopy(message)
        self._authoritative_state_received_steady_ns = received_steady_ns
        if (
            self._confirmed_channel_id != ZERO_UUID
            and (
                run_id != self._authority_run_id
                or boot_id != self._authority_boot_id
                or channel_id != self._confirmed_channel_id
                # CONFIRM 后 authority 必须先维持 NEGOTIATING，直到所有隔离
                # startup proof 到齐。该状态不是撤销，不能因此丢掉刚确认的
                # candidate；真正终止只包括 CLOSED/DEGRADED 或 identity 轮换。
                or message.state
                in (TransportSessionState.CLOSED, TransportSessionState.DEGRADED)
            )
        ):
            self._revoke_local_session(
                "authority session 轮换、关闭或降级；PC sidecar session 已撤销"
            )

    def _revoke_local_session(self, detail: str) -> None:
        """只撤销 PC 缓存，不创建或修改任何 authority identity。"""

        self._authoritative_state = None
        self._authoritative_state_received_steady_ns = None
        self._confirmed_channel_id = ZERO_UUID
        self._candidate_channel_id = ZERO_UUID
        self._last_error = detail

    def _drive_auto_bootstrap(self) -> None:
        """驱动一次受控 REQUEST/CONFIRM，不对失败会话进行隐式重连。"""

        if self._auto_bootstrap_terminal:
            return
        if self._auto_request_future is None:
            state = self._authoritative_state
            # 已存在的 NEGOTIATING/READY session 可能属于其他已认证 peer；绝不
            # 为了新进程启动而撤销它。只有 authority 明确 CLOSED 才开始一次。
            if (
                self._auto_bootstrap_attempted
                or not self.service_ready
                or state is None
                or state.state != TransportSessionState.CLOSED
            ):
                return
            self._auto_bootstrap_attempted = True
            try:
                self._auto_request_future = self.begin()
            except Exception as exc:  # ROS client 异常必须停在未授权状态。
                self._fail_auto_bootstrap("REQUEST", exc)
            return
        if self._auto_confirm_future is None:
            if not self._auto_request_future.done():
                return
            try:
                self._auto_confirm_future = self.accept_request_response(
                    self._auto_request_future.result()
                )
            except Exception as exc:  # service 拒绝、wire 损坏均不能重试旧 nonce。
                self._fail_auto_bootstrap("REQUEST response", exc)
            return
        if not self._auto_confirm_future.done():
            return
        try:
            self.accept_confirm_response(self._auto_confirm_future.result())
        except Exception as exc:  # CONFIRM 不匹配时保持侧车 session 为零。
            self._fail_auto_bootstrap("CONFIRM response", exc)
            return
        self._auto_bootstrap_terminal = True
        self.get_logger().info(
            "P2 transport session CONFIRM 已接受；等待 authority startup proof 后 READY"
        )

    def _fail_auto_bootstrap(self, stage: str, exc: Exception) -> None:
        """记录一次可审计失败并阻止定时器重新打开已关闭的会话。"""

        self._auto_bootstrap_terminal = True
        self._last_error = f"auto bootstrap {stage} 失败: {type(exc).__name__}: {exc}"
        self.get_logger().error(self._last_error)

    def _mint_uuid(self) -> uuid.UUID:
        value = self._uuid_factory()
        if not isinstance(value, uuid.UUID) or value == ZERO_UUID or value in self._issued:
            raise RuntimeError("session_peer UUID factory 返回零、重复或非法 UUID")
        self._issued.add(value)
        return value


def _bindings_from_json(value: object) -> tuple[TransportBindingSpec, ...]:
    if not isinstance(value, str) or not value:
        raise TransportSessionError("required_bindings_json 不能为空")
    raw = json.loads(value)
    if not isinstance(raw, list):
        raise TransportSessionError("required_bindings_json 必须是 JSON array")
    bindings: list[TransportBindingSpec] = []
    required = {
        "binding_id",
        "stream_id",
        "direction",
        "transport_kind",
        "ros_name",
        "ros_type",
        "type_hash",
        "qos_profile_id",
        "required",
        "safety_critical",
    }
    for item in raw:
        if not isinstance(item, dict) or set(item) != required:
            raise TransportSessionError("required_bindings_json 的 binding 字段不完整或未知")
        bindings.append(TransportBindingSpec(**item))
    return tuple(bindings)


def _strings_from_json(value: object, label: str) -> tuple[str, ...]:
    if not isinstance(value, str) or not value:
        raise TransportSessionError(f"{label} 不能为空")
    raw = json.loads(value)
    if not isinstance(raw, list) or not all(isinstance(item, str) for item in raw):
        raise TransportSessionError(f"{label} 必须是 JSON string array")
    return tuple(raw)


def _validate_peer_config(config: PeerSessionConfig) -> PeerSessionConfig:
    if not isinstance(config, PeerSessionConfig):
        raise TypeError("config 必须是 PeerSessionConfig")
    # 只调用无状态合同校验。PC 绝不能为了检查本地参数而创建临时 authority
    # run/boot UUID，否则会模糊 J6 是唯一 session identity 创建者的边界。
    TransportSessionAuthority.validate_peer_request_config(
        profile_config_hash=config.profile_config_hash,
        canonical_binding_set_hash=config.canonical_binding_set_hash,
        requested_bindings=config.requested_bindings,
        requester_peer_id=config.requester_peer_id,
        authority_peer_id=config.authority_peer_id,
        max_transport_age_ns=config.max_transport_age_ns,
    )
    return config


def _peer_config_from_parameter_values(
    *,
    profile_config_hash: object,
    canonical_binding_set_hash: object,
    required_bindings_json: object,
    max_transport_age_ms: object,
    requester_peer_id: object,
    authority_peer_id: object,
) -> PeerSessionConfig:
    """将 peer 进程参数变成受控配置；缺少真实 P2 profile 时拒绝启动。"""

    if type(max_transport_age_ms) is not int or max_transport_age_ms <= 0:
        raise TransportSessionError("max_transport_age_ms 必须是正整数")
    return _validate_peer_config(
        PeerSessionConfig(
            profile_config_hash=profile_config_hash,
            canonical_binding_set_hash=canonical_binding_set_hash,
            requested_bindings=_bindings_from_json(required_bindings_json),
            max_transport_age_ns=max_transport_age_ms * 1_000_000,
            requester_peer_id=requester_peer_id,
            authority_peer_id=authority_peer_id,
        )
    )


def main_manager(args=None) -> None:
    rclpy.init(args=args)
    spin_node_until_shutdown(P2SessionManager())


def main_peer(args=None) -> None:
    """运行 PC 非权威 bootstrap peer；真实 profile 参数必须由部署层注入。"""

    rclpy.init(args=args)
    spin_node_until_shutdown(P2SessionPeer(auto_begin=True))
