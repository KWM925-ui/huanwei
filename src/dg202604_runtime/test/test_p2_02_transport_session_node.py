"""P2-02 ROS wire 边界的定向测试。"""

from __future__ import annotations

import uuid

import pytest

from dg202604_interfaces.msg import TransportSessionState
from dg202604_interfaces.srv import EstablishTransportSession

from dg202604_runtime.core.identity_clock import ZERO_UUID
from dg202604_runtime.core.transport_session import (
    HandshakePhase,
    TransportBindingSpec,
    TransportHandshakeRequest,
    TransportSessionAuthority,
)
from dg202604_runtime.nodes.common import set_context, set_freshness, uuid_to_msg
from dg202604_runtime.nodes.transport_session import (
    P2SessionPeer,
    PeerSessionConfig,
    _peer_config_from_parameter_values,
    _transport_state_time_current,
    request_from_message,
    request_to_message,
)


def u(value: int) -> uuid.UUID:
    return uuid.UUID(int=value)


def binding() -> TransportBindingSpec:
    return TransportBindingSpec(
        binding_id="lidar",
        stream_id="sensors/lidar/points",
        direction=1,
        transport_kind=1,
        ros_name="sensors/lidar/points",
        ros_type="sensor_msgs/msg/PointCloud2",
        type_hash="fixture-hash",
        qos_profile_id="fixture_qos",
        required=True,
        safety_critical=True,
    )


class FixedClock:
    def __init__(self, nanoseconds: int) -> None:
        self._nanoseconds = nanoseconds

    def now(self):
        return type("FixedTime", (), {"nanoseconds": self._nanoseconds})()


def handshake(*, phase: HandshakePhase, request_id: uuid.UUID) -> TransportHandshakeRequest:
    return TransportHandshakeRequest(
        schema_version=(1, 0, 0),
        phase=phase,
        request_id=request_id,
        requester_boot_id=u(2),
        expected_authority_run_id=u(3),
        expected_authority_boot_id=u(4),
        client_nonce=u(5),
        confirmed_channel_session_id=ZERO_UUID if phase is HandshakePhase.REQUEST else u(6),
        requested_profile=2,
        requester_peer_id="pc",
        authority_peer_id="j6",
        profile_config_hash="profile-hash",
        canonical_binding_set_hash="bindings-hash",
        generated_stamp_ns=100,
        max_transport_age_ns=200,
        requested_bindings=(binding(),),
    )


def test_service_request_round_trip_preserves_all_frozen_fields() -> None:
    original = handshake(phase=HandshakePhase.CONFIRM, request_id=u(1))

    assert request_from_message(request_to_message(original)) == original


def response_for(request: TransportHandshakeRequest) -> EstablishTransportSession.Response:
    response = EstablishTransportSession.Response()
    response.accepted = True
    response.phase = EstablishTransportSession.Response.RESPONSE_CONFIRM
    response.request_id = uuid_to_msg(request.request_id)
    response.client_nonce = uuid_to_msg(request.client_nonce)
    response.authority_run_id = uuid_to_msg(request.expected_authority_run_id)
    response.authority_boot_id = uuid_to_msg(request.expected_authority_boot_id)
    response.accepted_binding_set_hash = "bindings-hash"
    response.session_state.state = TransportSessionState.NEGOTIATING
    set_context(
        response.session_state.context,
        run_id=request.expected_authority_run_id,
        producer_boot_id=request.expected_authority_boot_id,
        channel_session_id=request.confirmed_channel_session_id,
        sequence=1,
        source="session_manager",
    )
    return response


def test_peer_confirm_response_requires_the_saved_confirm_request_id() -> None:
    confirm = handshake(phase=HandshakePhase.CONFIRM, request_id=u(10))
    peer = object.__new__(P2SessionPeer)
    peer._config = PeerSessionConfig(
        profile_config_hash="profile-hash",
        canonical_binding_set_hash="bindings-hash",
        requested_bindings=(binding(),),
        max_transport_age_ns=200,
    )
    peer._confirm = confirm
    peer._candidate_channel_id = confirm.confirmed_channel_session_id
    peer._confirmed_channel_id = ZERO_UUID
    peer._last_error = ""

    P2SessionPeer.accept_confirm_response(peer, response_for(confirm))
    assert peer._confirmed_channel_id == confirm.confirmed_channel_session_id

    peer._confirmed_channel_id = ZERO_UUID
    wrong_id = response_for(confirm)
    wrong_id.request_id = uuid_to_msg(u(11))
    with pytest.raises(RuntimeError, match="request ID"):
        P2SessionPeer.accept_confirm_response(peer, wrong_id)
    assert peer._confirmed_channel_id == ZERO_UUID


def test_peer_keeps_confirmed_candidate_while_authority_is_negotiating() -> None:
    """CONFIRM 后的 NEGOTIATING 是等待 proof，不是 session 撤销。"""

    peer = object.__new__(P2SessionPeer)
    peer._config = PeerSessionConfig(
        profile_config_hash="profile-hash",
        canonical_binding_set_hash="bindings-hash",
        requested_bindings=(binding(),),
        max_transport_age_ns=200,
    )
    peer._authority_run_id = u(3)
    peer._authority_boot_id = u(4)
    peer._candidate_channel_id = u(6)
    peer._confirmed_channel_id = u(6)
    peer._authoritative_state = None
    peer._authoritative_state_received_steady_ns = None
    peer._steady_clock = FixedClock(100)
    peer.get_clock = lambda: FixedClock(100)
    peer._last_error = ""

    state = TransportSessionState()
    state.state = TransportSessionState.NEGOTIATING
    state.local_peer_id = "j6"
    state.remote_peer_id = "pc"
    set_context(
        state.context,
        run_id=u(3),
        producer_boot_id=u(4),
        channel_session_id=u(6),
        sequence=1,
        source="session_manager",
    )
    set_freshness(
        state.freshness,
        stamp_ns=100,
        max_age_ms=100,
        valid_for_ms=300,
        sim_time=False,
    )

    P2SessionPeer._on_state(peer, state)

    assert peer._confirmed_channel_id == u(6)
    assert peer._candidate_channel_id == u(6)
    assert peer.active_session_id is None


def test_transport_state_requires_current_source_and_local_lease() -> None:
    state = TransportSessionState()
    set_freshness(
        state.freshness,
        stamp_ns=1_000,
        max_age_ms=100,
        valid_for_ms=300,
        sim_time=False,
    )

    assert _transport_state_time_current(
        state,
        received_steady_ns=2_000,
        now_steady_ns=2_050,
        now_ros_ns=1_050,
    )
    assert not _transport_state_time_current(
        state,
        received_steady_ns=2_000,
        now_steady_ns=100_002_001,
        now_ros_ns=1_050,
    )
    assert not _transport_state_time_current(
        state,
        received_steady_ns=2_000,
        now_steady_ns=2_050,
        now_ros_ns=999,
    )


def test_peer_active_session_revokes_expired_ready_cache() -> None:
    peer = object.__new__(P2SessionPeer)
    peer._authority_run_id = u(3)
    peer._authority_boot_id = u(4)
    peer._candidate_channel_id = u(6)
    peer._confirmed_channel_id = u(6)
    peer._authoritative_state_received_steady_ns = 1
    peer._steady_clock = FixedClock(100_000_002)
    peer.get_clock = lambda: FixedClock(1_001)
    peer._last_error = ""

    state = TransportSessionState()
    state.state = TransportSessionState.READY
    state.status.success = True
    set_context(
        state.context,
        run_id=u(3),
        producer_boot_id=u(4),
        channel_session_id=u(6),
        sequence=1,
        source="session_manager",
    )
    set_freshness(
        state.freshness,
        stamp_ns=1_000,
        max_age_ms=100,
        valid_for_ms=300,
        sim_time=False,
    )
    peer._authoritative_state = state

    assert peer.active_session_id is None
    assert peer._confirmed_channel_id == ZERO_UUID
    assert "短租约" in peer.last_error


def test_peer_parameter_validation_does_not_construct_an_authority(monkeypatch) -> None:
    """PC 配置检查不能借验证之名生成 authority run/boot UUID。"""

    def authority_constructor_must_not_run(*_args, **_kwargs):
        raise AssertionError("peer parameter validation must not construct authority")

    monkeypatch.setattr(
        TransportSessionAuthority,
        "__init__",
        authority_constructor_must_not_run,
    )

    config = _peer_config_from_parameter_values(
        profile_config_hash="profile-hash",
        canonical_binding_set_hash="bindings-hash",
        required_bindings_json=(
            '[{"binding_id":"lidar","stream_id":"sensors/lidar/points",'
            '"direction":1,"transport_kind":1,'
            '"ros_name":"sensors/lidar/points",'
            '"ros_type":"sensor_msgs/msg/PointCloud2",'
            '"type_hash":"fixture-hash","qos_profile_id":"fixture_qos",'
            '"required":true,"safety_critical":true}]'
        ),
        max_transport_age_ms=200,
        requester_peer_id="pc",
        authority_peer_id="j6",
    )

    assert config.max_transport_age_ns == 200_000_000
    assert config.requested_bindings == (binding(),)
