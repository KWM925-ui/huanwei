"""P2-02 跨机两阶段 transport session 核心的负向契约测试。"""

from __future__ import annotations

import uuid

import pytest

from dg202604_runtime.core.identity_clock import ZERO_UUID
from dg202604_runtime.core.transport_session import (
    HandshakePhase,
    StartupProof,
    TransportBindingSpec,
    TransportHandshakeRequest,
    TransportSessionAuthority,
    TransportSessionPhase,
)


class SequenceUuidFactory:
    def __init__(self) -> None:
        self._value = 100

    def __call__(self) -> uuid.UUID:
        value = uuid.UUID(int=self._value)
        self._value += 1
        return value


def u(value: int) -> uuid.UUID:
    return uuid.UUID(int=value)


def binding(binding_id: str, stream_id: str) -> TransportBindingSpec:
    return TransportBindingSpec(
        binding_id=binding_id,
        stream_id=stream_id,
        direction=1,
        transport_kind=1,
        ros_name=stream_id,
        ros_type="example_msgs/msg/Fixture",
        type_hash=f"hash-{binding_id}",
        qos_profile_id="fixture_qos",
        required=True,
        safety_critical=True,
    )


@pytest.fixture
def required_bindings() -> tuple[TransportBindingSpec, ...]:
    return tuple(
        sorted(
            (
                binding("lidar", "sensors/lidar/points"),
                binding("vehicle", "vehicle/state"),
            )
        )
    )


@pytest.fixture
def authority(required_bindings: tuple[TransportBindingSpec, ...]) -> TransportSessionAuthority:
    return TransportSessionAuthority(
        profile_config_hash="profile-fixture-hash",
        canonical_binding_set_hash="bindings-fixture-hash",
        required_bindings=required_bindings,
        startup_proof_streams=("sensors/lidar/points", "vehicle/state"),
        pending_ttl_cap_ns=100,
        uuid_factory=SequenceUuidFactory(),
    )


def request(
    authority: TransportSessionAuthority,
    required_bindings: tuple[TransportBindingSpec, ...],
    *,
    phase: HandshakePhase = HandshakePhase.REQUEST,
    request_id: uuid.UUID = u(1),
    requester_boot_id: uuid.UUID = u(2),
    nonce: uuid.UUID = u(3),
    confirmed: uuid.UUID = ZERO_UUID,
    generated_stamp_ns: int = 10,
    max_transport_age_ns: int = 80,
    **overrides,
) -> TransportHandshakeRequest:
    values = {
        "schema_version": (1, 0, 0),
        "phase": phase,
        "request_id": request_id,
        "requester_boot_id": requester_boot_id,
        "expected_authority_run_id": authority.authority_run_id,
        "expected_authority_boot_id": authority.authority_boot_id,
        "client_nonce": nonce,
        "confirmed_channel_session_id": confirmed,
        "requested_profile": TransportSessionAuthority.PROFILE_P2,
        "requester_peer_id": "pc",
        "authority_peer_id": "j6",
        "profile_config_hash": "profile-fixture-hash",
        "canonical_binding_set_hash": "bindings-fixture-hash",
        "generated_stamp_ns": generated_stamp_ns,
        "max_transport_age_ns": max_transport_age_ns,
        "requested_bindings": required_bindings,
    }
    values.update(overrides)
    return TransportHandshakeRequest(**values)


def confirm_from(
    authority: TransportSessionAuthority,
    required_bindings: tuple[TransportBindingSpec, ...],
    request_value: TransportHandshakeRequest,
    channel_id: uuid.UUID,
    *,
    request_id: uuid.UUID = u(4),
    **overrides,
) -> TransportHandshakeRequest:
    values = dict(request_value.__dict__)
    values.update(
        phase=HandshakePhase.CONFIRM,
        request_id=request_id,
        confirmed_channel_session_id=channel_id,
    )
    values.update(overrides)
    return TransportHandshakeRequest(**values)


def test_request_confirm_proofs_progress_to_ready_only_after_all_required_streams(
    authority: TransportSessionAuthority,
    required_bindings: tuple[TransportBindingSpec, ...],
) -> None:
    first = request(authority, required_bindings)
    requested = authority.handle(first, steady_now_ns=1)

    assert requested.accepted
    assert requested.snapshot.phase is TransportSessionPhase.NEGOTIATING
    assert requested.snapshot.channel_session_id != ZERO_UUID

    confirmed = authority.handle(
        confirm_from(authority, required_bindings, first, requested.snapshot.channel_session_id),
        steady_now_ns=2,
    )
    assert confirmed.accepted
    assert confirmed.snapshot.phase is TransportSessionPhase.NEGOTIATING

    lidar = authority.observe_startup_proof(
        StartupProof(
            stream_id="sensors/lidar/points",
            run_id=authority.authority_run_id,
            channel_session_id=requested.snapshot.channel_session_id,
            producer_boot_id=u(30),
            sequence=1,
        ),
        steady_now_ns=3,
    )
    assert lidar.accepted
    assert not lidar.delivered_to_business
    assert lidar.snapshot.phase is TransportSessionPhase.NEGOTIATING

    vehicle = authority.observe_startup_proof(
        StartupProof(
            stream_id="vehicle/state",
            run_id=authority.authority_run_id,
            channel_session_id=requested.snapshot.channel_session_id,
            producer_boot_id=u(31),
            sequence=1,
        ),
        steady_now_ns=4,
    )
    assert vehicle.accepted
    assert not vehicle.delivered_to_business
    assert vehicle.snapshot.phase is TransportSessionPhase.READY
    assert authority.snapshot(steady_now_ns=5).ready


def test_request_is_idempotent_but_same_id_with_different_payload_is_conflict(
    authority: TransportSessionAuthority,
    required_bindings: tuple[TransportBindingSpec, ...],
) -> None:
    first = request(authority, required_bindings)
    accepted = authority.handle(first, steady_now_ns=1)
    replayed = authority.handle(first, steady_now_ns=2)
    conflict = authority.handle(
        request(authority, required_bindings, max_transport_age_ns=81),
        steady_now_ns=3,
    )

    assert replayed == accepted
    assert not conflict.accepted
    assert (conflict.domain, conflict.code) == ("COMMON", 4)
    assert authority.snapshot(steady_now_ns=4).channel_session_id == accepted.snapshot.channel_session_id


def test_request_retry_remains_idempotent_after_confirm_without_reopening_session(
    authority: TransportSessionAuthority,
    required_bindings: tuple[TransportBindingSpec, ...],
) -> None:
    first = request(authority, required_bindings)
    requested = authority.handle(first, steady_now_ns=1)
    confirmed = authority.handle(
        confirm_from(authority, required_bindings, first, requested.snapshot.channel_session_id),
        steady_now_ns=2,
    )
    replayed = authority.handle(first, steady_now_ns=3)

    assert confirmed.accepted
    assert replayed == requested
    assert authority.snapshot(steady_now_ns=4).channel_session_id == requested.snapshot.channel_session_id


def test_request_rejects_client_proposed_session_and_wrong_authority_epoch(
    authority: TransportSessionAuthority,
    required_bindings: tuple[TransportBindingSpec, ...],
) -> None:
    proposed = authority.handle(
        request(authority, required_bindings, confirmed=u(99)), steady_now_ns=1
    )
    stale_authority = authority.handle(
        request(
            authority,
            required_bindings,
            request_id=u(8),
            nonce=u(9),
            expected_authority_run_id=u(98),
        ),
        steady_now_ns=2,
    )

    assert not proposed.accepted
    assert (proposed.domain, proposed.code) == ("COMMON", 1)
    assert not stale_authority.accepted
    assert (stale_authority.domain, stale_authority.code) == ("TRANSPORT", 1)
    assert authority.snapshot(steady_now_ns=3).phase is TransportSessionPhase.CLOSED


def test_request_rejects_unknown_schema_before_any_session_is_created(
    authority: TransportSessionAuthority,
    required_bindings: tuple[TransportBindingSpec, ...],
) -> None:
    rejected = authority.handle(
        request(authority, required_bindings, schema_version=(2, 0, 0)),
        steady_now_ns=1,
    )

    assert not rejected.accepted
    assert (rejected.domain, rejected.code) == ("INTERFACE", 1)
    assert authority.snapshot(steady_now_ns=2).phase is TransportSessionPhase.CLOSED


def test_confirm_requires_new_id_same_nonce_exact_pending_fields_and_candidate_uuid(
    authority: TransportSessionAuthority,
    required_bindings: tuple[TransportBindingSpec, ...],
) -> None:
    first = request(authority, required_bindings)
    requested = authority.handle(first, steady_now_ns=1)
    same_id = authority.handle(
        confirm_from(
            authority,
            required_bindings,
            first,
            requested.snapshot.channel_session_id,
            request_id=first.request_id,
        ),
        steady_now_ns=2,
    )
    changed_hash = authority.handle(
        confirm_from(
            authority,
            required_bindings,
            first,
            requested.snapshot.channel_session_id,
            request_id=u(11),
            profile_config_hash="other",
        ),
        steady_now_ns=3,
    )
    wrong_candidate = authority.handle(
        confirm_from(
            authority,
            required_bindings,
            first,
            u(88),
            request_id=u(12),
        ),
        steady_now_ns=4,
    )

    assert not same_id.accepted
    assert not changed_hash.accepted
    assert not wrong_candidate.accepted
    assert authority.snapshot(steady_now_ns=5).phase is TransportSessionPhase.NEGOTIATING


def test_new_request_atomically_replaces_pending_and_retired_confirm_is_closed(
    authority: TransportSessionAuthority,
    required_bindings: tuple[TransportBindingSpec, ...],
) -> None:
    old = request(authority, required_bindings)
    old_accepted = authority.handle(old, steady_now_ns=1)
    newer = request(
        authority,
        required_bindings,
        request_id=u(10),
        nonce=u(11),
    )
    new_accepted = authority.handle(newer, steady_now_ns=2)
    retired_confirm = authority.handle(
        confirm_from(
            authority,
            required_bindings,
            old,
            old_accepted.snapshot.channel_session_id,
            request_id=u(12),
        ),
        steady_now_ns=3,
    )
    old_replay = authority.handle(old, steady_now_ns=4)

    assert new_accepted.accepted
    assert new_accepted.snapshot.channel_session_id != old_accepted.snapshot.channel_session_id
    assert not retired_confirm.accepted
    assert (retired_confirm.domain, retired_confirm.code) == ("TRANSPORT", 1)
    assert not old_replay.accepted
    assert authority.snapshot(steady_now_ns=5).channel_session_id == new_accepted.snapshot.channel_session_id


def test_pending_ttl_uses_minimum_of_request_and_server_cap_and_never_reactivates(
    authority: TransportSessionAuthority,
    required_bindings: tuple[TransportBindingSpec, ...],
) -> None:
    first = request(authority, required_bindings, max_transport_age_ns=1_000)
    requested = authority.handle(first, steady_now_ns=10)
    # server cap is 100 ns, so exact expiry at 110 closes the pending session.
    expired = authority.snapshot(steady_now_ns=110)
    confirm = authority.handle(
        confirm_from(
            authority,
            required_bindings,
            first,
            requested.snapshot.channel_session_id,
        ),
        steady_now_ns=111,
    )

    assert expired.phase is TransportSessionPhase.CLOSED
    assert not confirm.accepted
    assert (confirm.domain, confirm.code) == ("TRANSPORT", 1)
    assert authority.snapshot(steady_now_ns=112).phase is TransportSessionPhase.CLOSED


def test_ready_session_is_not_reclassified_as_expired_pending(
    authority: TransportSessionAuthority,
    required_bindings: tuple[TransportBindingSpec, ...],
) -> None:
    """握手 TTL 只约束 pre-READY，不能无条件杀死已证明的活动会话。"""

    first = request(authority, required_bindings, max_transport_age_ns=80)
    requested = authority.handle(first, steady_now_ns=1)
    authority.handle(
        confirm_from(
            authority,
            required_bindings,
            first,
            requested.snapshot.channel_session_id,
        ),
        steady_now_ns=2,
    )
    for sequence, stream_id in enumerate(
        ("sensors/lidar/points", "vehicle/state"), start=1
    ):
        decision = authority.observe_startup_proof(
            StartupProof(
                stream_id=stream_id,
                run_id=authority.authority_run_id,
                channel_session_id=requested.snapshot.channel_session_id,
                producer_boot_id=u(30 + sequence),
                sequence=1,
            ),
            steady_now_ns=2 + sequence,
        )
        assert decision.accepted

    assert authority.snapshot(steady_now_ns=1_000).phase is TransportSessionPhase.READY
    assert authority.close_current("transport link closed").phase is TransportSessionPhase.CLOSED


def test_proof_is_quarantined_rejects_wrong_session_and_requires_monotonic_identity(
    authority: TransportSessionAuthority,
    required_bindings: tuple[TransportBindingSpec, ...],
) -> None:
    first = request(authority, required_bindings)
    requested = authority.handle(first, steady_now_ns=1)
    authority.handle(
        confirm_from(authority, required_bindings, first, requested.snapshot.channel_session_id),
        steady_now_ns=2,
    )
    wrong_session = authority.observe_startup_proof(
        StartupProof("vehicle/state", authority.authority_run_id, u(99), u(30), 1),
        steady_now_ns=3,
    )
    accepted = authority.observe_startup_proof(
        StartupProof(
            "vehicle/state",
            authority.authority_run_id,
            requested.snapshot.channel_session_id,
            u(30),
            2,
        ),
        steady_now_ns=4,
    )
    regression = authority.observe_startup_proof(
        StartupProof(
            "vehicle/state",
            authority.authority_run_id,
            requested.snapshot.channel_session_id,
            u(30),
            2,
        ),
        steady_now_ns=5,
    )
    restarted = authority.observe_startup_proof(
        StartupProof(
            "vehicle/state",
            authority.authority_run_id,
            requested.snapshot.channel_session_id,
            u(31),
            3,
        ),
        steady_now_ns=6,
    )

    assert not wrong_session.accepted
    assert accepted.accepted and not accepted.delivered_to_business
    assert not regression.accepted
    assert not restarted.accepted
    assert authority.snapshot(steady_now_ns=7).phase is TransportSessionPhase.NEGOTIATING


def test_steady_clock_regression_closes_current_session_fail_closed(
    authority: TransportSessionAuthority,
    required_bindings: tuple[TransportBindingSpec, ...],
) -> None:
    authority.handle(request(authority, required_bindings), steady_now_ns=10)
    snapshot = authority.snapshot(steady_now_ns=9)
    retry = authority.handle(
        request(authority, required_bindings, request_id=u(10), nonce=u(11)),
        steady_now_ns=10,
    )

    assert snapshot.phase is TransportSessionPhase.CLOSED
    assert "回退" in snapshot.detail
    assert not retry.accepted
    assert (retry.domain, retry.code) == ("TRANSPORT", 1)
