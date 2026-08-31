"""Pure P1-03 rules for leases, arbitration, and final safety gates.

ROS 2 nodes translate wire messages into these value objects.  Keeping this
module independent of DDS gives PC-SIL, J6-HIL, and the real vehicle one shared
policy and lets the negative cases run as fast unit tests.

The independent safety monitor does not consume complete ``SystemReadiness``.
Readiness eventually includes the safety monitor itself, so consuming it here
would create a circular proof.  The final vehicle/work gates consume readiness,
execution authorization, and the safety permit together.
"""

from __future__ import annotations

import uuid
from dataclasses import dataclass
from enum import IntEnum

from .backend import (
    MotionLimitValues,
    SessionEpoch,
    ValidationResult,
    VehicleCommandValues,
    VehicleValidationConfig,
    WorkCommandValues,
    WorkLimitValues,
    WorkValidationConfig,
    validate_vehicle_command,
    validate_work_command,
)
from .identity_clock import ZERO_UUID


PERMIT_DENY = 0
PERMIT_LIMIT = 1
PERMIT_ALLOW = 2

# Frozen application budgets from qos_profiles.yaml.  A node parameter must
# not silently widen these safety windows.
READINESS_VALID_CAP_NS = 600_000_000
READINESS_ORIGIN_CAP_NS = 200_000_000
EXECUTION_VALID_CAP_NS = 400_000_000
EXECUTION_ORIGIN_CAP_NS = 150_000_000
SAFETY_PERMIT_VALID_CAP_NS = 200_000_000
SAFETY_PERMIT_ORIGIN_CAP_NS = 75_000_000
VEHICLE_CANDIDATE_VALID_CAP_NS = 100_000_000
VEHICLE_CANDIDATE_ORIGIN_CAP_NS = 50_000_000
VEHICLE_SELECTED_VALID_CAP_NS = 100_000_000
VEHICLE_SELECTED_ORIGIN_CAP_NS = 70_000_000
VEHICLE_SELECTED_HOP_CAP_NS = 20_000_000
WORK_AUTHORIZED_VALID_CAP_NS = 200_000_000
WORK_AUTHORIZED_ORIGIN_CAP_NS = 200_000_000
WORK_AUTHORIZED_HOP_CAP_NS = 100_000_000


@dataclass(frozen=True)
class SafetyDecision:
    """Machine-readable result; ``detail`` is for diagnosis, not branching."""

    accepted: bool
    domain: str
    code: int
    detail: str
    expires_at_steady_ns: int | None = None
    cause: "SafetyDecisionCause" = None

    def __post_init__(self) -> None:
        if self.cause is None:
            object.__setattr__(self, "cause", SafetyDecisionCause.GENERAL)


class SafetyDecisionCause(IntEnum):
    """区分拒绝来自独立安全证据还是命令自身时间窗。"""

    GENERAL = 0
    COMMAND_TIMING = 1


@dataclass(frozen=True)
class LeaseEvidence:
    """A short lease plus local ROS/steady receipt timestamps.

    Both receipt timestamps are required so forwarding cannot reset the TTL and
    a paused simulation clock cannot keep the lease alive indefinitely.
    """

    name: str
    lease_id: uuid.UUID
    epoch: SessionEpoch
    producer_boot_id: uuid.UUID
    generated_ros_ns: int
    max_transport_age_ns: int
    valid_for_ns: int
    received_ros_ns: int
    received_steady_ns: int
    time_quality_valid: bool = True
    status_success: bool = True
    revoked: bool = False
    allowed_sources: tuple[str, ...] = ()
    schema_version: tuple[int, int, int] = (1, 0, 0)


def validate_lease(
    lease: LeaseEvidence | None,
    *,
    expected_name: str,
    expected_epoch: SessionEpoch,
    now_ros_ns: int,
    now_steady_ns: int,
    valid_for_cap_ns: int,
    origin_age_cap_ns: int,
) -> SafetyDecision:
    """Validate identity, origin age, and non-extendable lease lifetime."""

    if lease is None:
        return _deny("SAFETY", 6, f"{expected_name} lease is missing")
    if lease.name != expected_name:
        return _deny("INTERFACE", 4, "lease kind does not match the consumer")
    if lease.schema_version != (1, 0, 0):
        return _deny("INTERFACE", 1, f"{expected_name} lease schema mismatch")
    if lease.epoch != expected_epoch:
        return _deny("SAFETY", 7, f"{expected_name} lease session mismatch")
    if lease.lease_id == ZERO_UUID or lease.producer_boot_id == ZERO_UUID:
        return _deny("INTERFACE", 3, f"{expected_name} lease identity is zero")
    if not lease.time_quality_valid:
        return _deny("TRANSPORT", 5, f"{expected_name} lease time quality is invalid")
    if not lease.status_success or lease.revoked:
        return _deny("SAFETY", 1, f"{expected_name} lease is revoked or denied")
    _require_nonnegative(now_ros_ns, "now_ros_ns")
    _require_nonnegative(now_steady_ns, "now_steady_ns")
    _require_positive(valid_for_cap_ns, "valid_for_cap_ns")
    _require_positive(origin_age_cap_ns, "origin_age_cap_ns")
    if (
        type(lease.generated_ros_ns) is not int
        or lease.generated_ros_ns <= 0
        or type(lease.max_transport_age_ns) is not int
        or lease.max_transport_age_ns <= 0
        or type(lease.valid_for_ns) is not int
        or lease.valid_for_ns <= 0
        or type(lease.received_ros_ns) is not int
        or lease.received_ros_ns <= 0
        or type(lease.received_steady_ns) is not int
        or lease.received_steady_ns < 0
    ):
        return _deny("TRANSPORT", 3, f"{expected_name} lease timing is invalid")

    receipt_origin_age = lease.received_ros_ns - lease.generated_ros_ns
    current_origin_age = now_ros_ns - lease.generated_ros_ns
    elapsed_steady = now_steady_ns - lease.received_steady_ns
    if receipt_origin_age < 0 or current_origin_age < 0 or elapsed_steady < 0:
        return _deny("TRANSPORT", 3, f"{expected_name} lease timestamp is from the future")
    origin_cap = min(lease.max_transport_age_ns, origin_age_cap_ns)
    if receipt_origin_age > origin_cap or current_origin_age > origin_cap:
        return _deny("TRANSPORT", 3, f"{expected_name} lease origin is stale")

    # current_origin_age includes transport delay while ROS time advances;
    # receipt_origin_age + elapsed_steady keeps expiring during a /clock pause.
    total_age = max(current_origin_age, receipt_origin_age + elapsed_steady)
    remaining = min(lease.valid_for_ns, valid_for_cap_ns) - total_age
    if remaining <= 0:
        return _deny("SAFETY", 6, f"{expected_name} lease has expired")
    return SafetyDecision(
        True,
        "COMMON",
        0,
        f"{expected_name} lease valid",
        now_steady_ns + remaining,
    )


@dataclass(frozen=True)
class CandidateValues:
    """Candidate command metadata normalized by a ROS adapter."""

    source: str
    priority: int
    producer_boot_id: uuid.UUID
    epoch: SessionEpoch
    sequence: int
    command_id: uuid.UUID
    backend_session_id: uuid.UUID
    execution_authorization_id: uuid.UUID
    generated_ros_ns: int
    max_transport_age_ns: int
    valid_for_ns: int
    received_ros_ns: int
    received_steady_ns: int
    payload: object
    time_quality_valid: bool = True
    test_id: str = ""
    schema_version: tuple[int, int, int] = (1, 0, 0)
    controller_status_success: bool = True


@dataclass(frozen=True)
class SelectedVehicleValues:
    """command_arbiter output as consumed by the final vehicle gate."""

    producer_boot_id: uuid.UUID
    epoch: SessionEpoch
    sequence: int
    command_id: uuid.UUID
    origin_command_id: uuid.UUID
    selected_source: str
    backend_session_id: uuid.UUID
    execution_authorization_id: uuid.UUID
    generated_ros_ns: int
    max_transport_age_ns: int
    valid_for_ns: int
    received_ros_ns: int
    received_steady_ns: int
    payload: VehicleCommandValues
    time_quality_valid: bool = True
    schema_version: tuple[int, int, int] = (1, 0, 0)


@dataclass(frozen=True)
class SourceRule:
    source: str
    allowed_priorities: tuple[int, ...]
    enabled: bool = True
    test_id_required: bool = False


@dataclass(frozen=True)
class CandidateRejection:
    source: str
    domain: str
    code: int
    detail: str
    # Keep the rejected command identity for evidence and replay diagnosis.
    # The default preserves compatibility with existing pure-rule callers.
    command_id: uuid.UUID = ZERO_UUID


@dataclass(frozen=True)
class SelectionDecision:
    selected: CandidateValues | None
    rejected: tuple[CandidateRejection, ...]
    status: SafetyDecision


class CommandArbiter:
    """Admit registered sources and select one candidate deterministically."""

    def __init__(self, rules: tuple[SourceRule, ...]) -> None:
        self._rules: dict[str, SourceRule] = {}
        for rule in rules:
            if not rule.source or rule.source in self._rules:
                raise ValueError("source rules must have unique non-empty names")
            if not rule.allowed_priorities:
                raise ValueError("source rule must allow at least one priority")
            self._rules[rule.source] = rule
        self._bound_epoch: SessionEpoch | None = None
        self._producer_boot: dict[str, uuid.UUID] = {}
        self._last_sequence: dict[str, int] = {}
        self._seen_command_ids: set[uuid.UUID] = set()
        self._seen_command_order: list[uuid.UUID] = []
        self._replay_cache_size = 1024

    def bind_session(self, epoch: SessionEpoch) -> None:
        """Clear producer/replay state whenever the channel session changes."""

        if epoch != self._bound_epoch:
            self._bound_epoch = epoch
            self._producer_boot.clear()
            self._last_sequence.clear()
            self._seen_command_ids.clear()
            self._seen_command_order.clear()

    def select(
        self,
        candidates: tuple[CandidateValues, ...],
        *,
        expected_epoch: SessionEpoch,
        readiness_lease: LeaseEvidence | None,
        execution_lease: LeaseEvidence | None,
        now_ros_ns: int,
        now_steady_ns: int,
    ) -> SelectionDecision:
        self.bind_session(expected_epoch)
        rejected: list[CandidateRejection] = []
        readiness = validate_lease(
            readiness_lease,
            expected_name="system_readiness",
            expected_epoch=expected_epoch,
            now_ros_ns=now_ros_ns,
            now_steady_ns=now_steady_ns,
            valid_for_cap_ns=READINESS_VALID_CAP_NS,
            origin_age_cap_ns=READINESS_ORIGIN_CAP_NS,
        )
        execution = validate_lease(
            execution_lease,
            expected_name="execution_authorization",
            expected_epoch=expected_epoch,
            now_ros_ns=now_ros_ns,
            now_steady_ns=now_steady_ns,
            valid_for_cap_ns=EXECUTION_VALID_CAP_NS,
            origin_age_cap_ns=EXECUTION_ORIGIN_CAP_NS,
        )
        if not readiness.accepted or not execution.accepted:
            reason = readiness if not readiness.accepted else execution
            rejected.extend(
                CandidateRejection(
                    item.source, reason.domain, reason.code, reason.detail, item.command_id
                )
                for item in candidates
            )
            return SelectionDecision(None, tuple(rejected), reason)

        assert execution_lease is not None
        valid: list[tuple[CandidateValues, SafetyDecision]] = []
        for candidate in candidates:
            admission = self._validate_candidate(
                candidate,
                expected_epoch=expected_epoch,
                execution_lease=execution_lease,
                now_ros_ns=now_ros_ns,
                now_steady_ns=now_steady_ns,
            )
            if admission.accepted:
                valid.append((candidate, admission))
            else:
                rejected.append(
                    _reject_candidate(
                        candidate,
                        admission.domain,
                        admission.code,
                        admission.detail,
                    )
                )
        if not valid:
            return SelectionDecision(
                None,
                tuple(rejected),
                _deny("SAFETY", 1, "no candidate passed arbiter admission"),
            )

        # Frozen tie break: higher priority, fresher origin, higher sequence,
        # then lexicographically smaller registered source.
        selected, selected_timing = sorted(
            valid,
            key=lambda item: (
                -item[0].priority,
                -item[0].generated_ros_ns,
                -item[0].sequence,
                item[0].source,
            ),
        )[0]
        # Only the command actually emitted is consumed.  Recording every
        # admissible candidate would silently burn a lower-priority source that
        # remained pending and could be selected after the winner expires.
        self._record_admitted(selected)
        return SelectionDecision(
            selected,
            tuple(rejected),
            SafetyDecision(
                True,
                "COMMON",
                0,
                "candidate selected",
                _earliest_expiry(readiness, execution, selected_timing),
            ),
        )

    def _validate_candidate(
        self,
        candidate: CandidateValues,
        *,
        expected_epoch: SessionEpoch,
        execution_lease: LeaseEvidence,
        now_ros_ns: int,
        now_steady_ns: int,
    ) -> SafetyDecision:
        rule = self._rules.get(candidate.source)
        if candidate.schema_version != (1, 0, 0):
            return _deny("INTERFACE", 1, "candidate schema mismatch")
        if rule is None or not rule.enabled:
            return _deny("SAFETY", 10, "source is not registered or enabled")
        if candidate.priority not in rule.allowed_priorities:
            return _deny("SAFETY", 9, "priority is not allowed for source")
        if not candidate.controller_status_success:
            return _deny("BACKEND", 2, "candidate producer reported a controller failure")
        if rule.test_id_required and not candidate.test_id:
            return _deny("SAFETY", 10, "test source requires test_id")
        if candidate.epoch != expected_epoch:
            return _deny("SAFETY", 7, "candidate session mismatch")
        if candidate.producer_boot_id == ZERO_UUID or candidate.command_id == ZERO_UUID:
            return _deny("INTERFACE", 3, "candidate identity is zero")
        if candidate.backend_session_id == ZERO_UUID:
            return _deny("BACKEND", 1, "backend session is zero")
        if candidate.execution_authorization_id != execution_lease.lease_id:
            return _deny("SAFETY", 7, "execution lease ID does not match")
        if not execution_lease.allowed_sources:
            return _deny("SAFETY", 10, "execution lease has no allowed source")
        if candidate.source not in execution_lease.allowed_sources:
            return _deny("SAFETY", 10, "execution lease does not allow source")
        if type(candidate.sequence) is not int or candidate.sequence <= 0:
            return _deny("TRANSPORT", 4, "candidate sequence is invalid")
        if candidate.source in self._producer_boot and self._producer_boot[candidate.source] != candidate.producer_boot_id:
            return _deny("INTERFACE", 3, "producer restarted without a new session")
        if candidate.command_id in self._seen_command_ids:
            return _deny("TRANSPORT", 4, "candidate command ID was replayed")
        if candidate.sequence <= self._last_sequence.get(candidate.source, 0):
            return _deny("TRANSPORT", 4, "candidate sequence duplicated or regressed")
        timing = _validate_command_timing(
            generated_ros_ns=candidate.generated_ros_ns,
            max_transport_age_ns=candidate.max_transport_age_ns,
            valid_for_ns=candidate.valid_for_ns,
            received_ros_ns=candidate.received_ros_ns,
            received_steady_ns=candidate.received_steady_ns,
            time_quality_valid=candidate.time_quality_valid,
            now_ros_ns=now_ros_ns,
            now_steady_ns=now_steady_ns,
            valid_for_cap_ns=VEHICLE_CANDIDATE_VALID_CAP_NS,
            origin_age_cap_ns=VEHICLE_CANDIDATE_ORIGIN_CAP_NS,
            hop_age_cap_ns=None,
        )
        return timing

    def _record_admitted(self, candidate: CandidateValues) -> None:
        self._producer_boot[candidate.source] = candidate.producer_boot_id
        self._last_sequence[candidate.source] = candidate.sequence
        self._seen_command_ids.add(candidate.command_id)
        self._seen_command_order.append(candidate.command_id)
        if len(self._seen_command_order) > self._replay_cache_size:
            expired = self._seen_command_order.pop(0)
            self._seen_command_ids.discard(expired)


@dataclass(frozen=True)
class SafetyInputs:
    """Only independent safety evidence; no complete readiness lease."""

    epoch: SessionEpoch | None
    clock_healthy: bool
    vehicle_state_fresh: bool
    vehicle_state_safe: bool
    work_state_fresh: bool
    work_state_safe: bool
    localization_safe: bool
    obstacles_safe: bool
    hazards_safe: bool
    external_watchdogs_healthy: bool
    physical_estop_known: bool
    physical_estop_active: bool


@dataclass(frozen=True)
class SafetyPermitValues:
    decision: int
    motion_limits: MotionLimitValues
    work_limits: WorkLimitValues
    faults: tuple[CandidateRejection, ...]


def evaluate_safety(
    inputs: SafetyInputs,
    *,
    motion_limits: MotionLimitValues,
    work_limits: WorkLimitValues,
) -> tuple[SafetyDecision, SafetyPermitValues]:
    """Create a fail-closed permit from current independent evidence."""

    faults: list[CandidateRejection] = []
    if inputs.epoch is None:
        faults.append(_fault("session_manager", "SAFETY", 7, "no active session"))
    if not inputs.clock_healthy:
        faults.append(_fault("clock_monitor", "TRANSPORT", 5, "clock is not healthy"))
    if not inputs.vehicle_state_fresh:
        faults.append(_fault("vehicle_state", "SAFETY", 6, "vehicle state is stale"))
    if not inputs.vehicle_state_safe:
        faults.append(_fault("vehicle_state", "SAFETY", 3, "vehicle is not stopped or healthy"))
    if not inputs.work_state_fresh:
        faults.append(_fault("work_state", "SAFETY", 6, "work state is stale"))
    if not inputs.work_state_safe:
        faults.append(_fault("work_state", "SAFETY", 4, "work device is not safe"))
    if not inputs.localization_safe:
        faults.append(_fault("localization", "SAFETY", 6, "localization safety evidence is absent"))
    if not inputs.obstacles_safe:
        faults.append(_fault("obstacles", "SAFETY", 6, "obstacle safety evidence is absent"))
    if not inputs.hazards_safe:
        faults.append(_fault("hazards", "SAFETY", 6, "hazard safety evidence is absent"))
    if not inputs.external_watchdogs_healthy:
        faults.append(_fault("external_watchdogs", "BACKEND", 5, "external watchdog is not healthy"))
    if not inputs.physical_estop_known:
        faults.append(_fault("physical_estop", "SAFETY", 5, "physical emergency-stop state is unknown"))
    elif inputs.physical_estop_active:
        faults.append(_fault("physical_estop", "SAFETY", 5, "physical emergency stop is active"))
    if faults:
        first = faults[0]
        return _deny(first.domain, first.code, first.detail), SafetyPermitValues(
            PERMIT_DENY,
            motion_limits,
            work_limits,
            tuple(faults),
        )
    return _ok("safety permit allow"), SafetyPermitValues(
        PERMIT_ALLOW,
        motion_limits,
        work_limits,
        (),
    )


@dataclass(frozen=True)
class LatchedFaultValues:
    """Stable software-latch identity and machine result code."""

    fault_id: str
    domain: str
    code: int
    detail: str


@dataclass(frozen=True)
class ResetRequestValues:
    """Security-stripped fields needed for deterministic reset admission."""

    request_id: uuid.UUID
    epoch: SessionEpoch
    producer_boot_id: uuid.UUID
    sequence: int
    source: str
    subject_id: str
    authz_context_id: str
    fault_or_latch_id: str
    expected_safety_revision: int
    reason: str


@dataclass(frozen=True)
class ResetConditions:
    """Independent conditions that a software reset is forbidden to bypass."""

    expected_epoch: SessionEpoch
    active_fault_ids: tuple[str, ...]
    vehicle_stopped: bool
    work_device_safe: bool
    physical_estop_known: bool
    physical_estop_active: bool


class SafetyLatchRegistry:
    """Own software latches and admit one explicitly authorized reset at a time.

    The registry never creates a permit or command.  Removing a software latch
    only changes the safety revision; the command gates still require a new
    execution authorization after a deny/reset boundary.
    """

    def __init__(self, allowed_sources: tuple[str, ...]) -> None:
        if not allowed_sources or any(not item or item != item.strip() for item in allowed_sources):
            raise ValueError("reset sources must be non-empty trimmed strings")
        if len(allowed_sources) != len(set(allowed_sources)):
            raise ValueError("reset sources must be unique")
        self._allowed_sources = frozenset(allowed_sources)
        self._faults: dict[str, LatchedFaultValues] = {}
        self._revision = 0

    @property
    def revision(self) -> int:
        return self._revision

    @property
    def faults(self) -> tuple[LatchedFaultValues, ...]:
        return tuple(self._faults[key] for key in sorted(self._faults))

    def latch(self, fault: LatchedFaultValues) -> None:
        if not fault.fault_id or fault.fault_id != fault.fault_id.strip():
            raise ValueError("fault_id must be a non-empty trimmed string")
        previous = self._faults.get(fault.fault_id)
        if previous != fault:
            self._faults[fault.fault_id] = fault
            self._revision += 1

    def reset(self, request: ResetRequestValues, conditions: ResetConditions) -> SafetyDecision:
        if request.epoch != conditions.expected_epoch:
            return _deny("SAFETY", 7, "reset request session mismatch")
        if request.request_id == ZERO_UUID or request.producer_boot_id == ZERO_UUID:
            return _deny("INTERFACE", 3, "reset request identity is zero")
        if type(request.sequence) is not int or request.sequence <= 0:
            return _deny("TRANSPORT", 4, "reset request sequence is invalid")
        if request.source not in self._allowed_sources:
            return _deny("COMMON", 5, "reset source is not authorized")
        if not request.subject_id or not request.authz_context_id:
            return _deny("COMMON", 5, "reset subject or authorization context is missing")
        if not request.reason or request.reason != request.reason.strip():
            return _deny("COMMON", 1, "reset reason must be a non-empty trimmed string")
        if type(request.expected_safety_revision) is not int or request.expected_safety_revision < 0:
            return _deny("COMMON", 1, "expected safety revision is invalid")
        if request.expected_safety_revision != self._revision:
            return _deny("COMMON", 4, "safety revision changed before reset")
        if request.fault_or_latch_id not in self._faults:
            return _deny("COMMON", 1, "requested software latch does not exist")
        if conditions.active_fault_ids:
            return _deny("SAFETY", 2, "one or more fault sources remain active")
        if not conditions.vehicle_stopped:
            return _deny("SAFETY", 3, "vehicle is not confirmed stopped")
        if not conditions.work_device_safe:
            return _deny("SAFETY", 4, "work device is not confirmed safe")
        if not conditions.physical_estop_known or conditions.physical_estop_active:
            return _deny("SAFETY", 5, "physical emergency stop is not confirmed reset")
        del self._faults[request.fault_or_latch_id]
        self._revision += 1
        return _ok("software safety latch reset; motion remains unauthorized")


class ExplicitRearmGuard:
    """Require a different execution lease after a deny or reset boundary."""

    def __init__(self) -> None:
        self._blocked_id = ZERO_UUID
        self._requires_new_authorization = True

    def inhibit(self, current_authorization_id: uuid.UUID) -> None:
        self._blocked_id = current_authorization_id
        self._requires_new_authorization = True

    def permits(self, current_authorization_id: uuid.UUID) -> bool:
        if current_authorization_id == ZERO_UUID:
            return False
        if not self._requires_new_authorization:
            return True
        if current_authorization_id == self._blocked_id:
            return False
        self._requires_new_authorization = False
        self._blocked_id = ZERO_UUID
        return True


@dataclass(frozen=True)
class PermitEvidence:
    lease: LeaseEvidence
    decision: int
    motion_limits: MotionLimitValues
    work_limits: WorkLimitValues


def authorize_vehicle(
    selected: SelectedVehicleValues | None,
    *,
    expected_epoch: SessionEpoch,
    expected_backend_session_id: uuid.UUID,
    readiness_lease: LeaseEvidence | None,
    execution_lease: LeaseEvidence | None,
    permit: PermitEvidence | None,
    vehicle_limits: MotionLimitValues,
    vehicle_config: VehicleValidationConfig,
    now_ros_ns: int,
    now_steady_ns: int,
) -> SafetyDecision:
    """Require all leases and intersect permit/backend vehicle limits."""

    base = _validate_gate_leases(
        expected_epoch, readiness_lease, execution_lease, permit, now_ros_ns, now_steady_ns
    )
    if not base.accepted:
        return base
    assert permit is not None and execution_lease is not None
    if permit.decision == PERMIT_DENY:
        return _deny("SAFETY", 1, "safety permit denies vehicle command")
    if selected is None:
        return _deny("SAFETY", 1, "no selected vehicle command")
    if selected.schema_version != (1, 0, 0):
        return _deny("INTERFACE", 1, "selected vehicle command schema mismatch")
    if selected.epoch != expected_epoch:
        return _deny("SAFETY", 7, "selected vehicle command session mismatch")
    if selected.backend_session_id != expected_backend_session_id:
        return _deny("BACKEND", 1, "selected vehicle backend session mismatch")
    if selected.producer_boot_id == ZERO_UUID:
        return _deny("INTERFACE", 3, "selected vehicle producer identity is zero")
    if type(selected.sequence) is not int or selected.sequence <= 0:
        return _deny("TRANSPORT", 4, "selected vehicle sequence is invalid")
    if selected.command_id == ZERO_UUID or selected.origin_command_id == ZERO_UUID:
        return _deny("INTERFACE", 3, "selected vehicle command identity is zero")
    if selected.execution_authorization_id != execution_lease.lease_id:
        return _deny("SAFETY", 7, "selected vehicle authorization mismatch")
    if not execution_lease.allowed_sources:
        return _deny("SAFETY", 10, "execution lease has no allowed source")
    if selected.selected_source not in execution_lease.allowed_sources:
        return _deny("SAFETY", 10, "execution lease does not allow selected source")
    timing = _validate_command_timing(
        generated_ros_ns=selected.generated_ros_ns,
        max_transport_age_ns=selected.max_transport_age_ns,
        valid_for_ns=selected.valid_for_ns,
        received_ros_ns=selected.received_ros_ns,
        received_steady_ns=selected.received_steady_ns,
        time_quality_valid=selected.time_quality_valid,
        now_ros_ns=now_ros_ns,
        now_steady_ns=now_steady_ns,
        valid_for_cap_ns=VEHICLE_SELECTED_VALID_CAP_NS,
        origin_age_cap_ns=VEHICLE_SELECTED_ORIGIN_CAP_NS,
        hop_age_cap_ns=VEHICLE_SELECTED_HOP_CAP_NS,
    )
    if not timing.accepted:
        return timing
    effective_limits = tighten_motion_limits(vehicle_limits, permit.motion_limits)
    validation = validate_vehicle_command(selected.payload, effective_limits, vehicle_config)
    if not validation.valid:
        return _validation_decision(validation)
    return SafetyDecision(
        True,
        "COMMON",
        0,
        "vehicle command authorized",
        _earliest_expiry(base, timing),
    )


def authorize_work(
    candidate: CandidateValues | None,
    *,
    expected_epoch: SessionEpoch,
    expected_backend_session_id: uuid.UUID,
    readiness_lease: LeaseEvidence | None,
    execution_lease: LeaseEvidence | None,
    permit: PermitEvidence | None,
    work_limits: WorkLimitValues,
    work_config: WorkValidationConfig,
    now_ros_ns: int,
    now_steady_ns: int,
) -> SafetyDecision:
    """Require all leases and intersect permit/coordinator work limits."""

    base = _validate_gate_leases(
        expected_epoch, readiness_lease, execution_lease, permit, now_ros_ns, now_steady_ns
    )
    if not base.accepted:
        return base
    assert permit is not None and execution_lease is not None
    if permit.decision == PERMIT_DENY or not permit.work_limits.work_enable:
        return _deny("SAFETY", 4, "safety permit disables work device")
    if candidate is None:
        return _deny("SAFETY", 1, "no work command candidate")
    if candidate.source != "work_device_coordinator":
        return _deny("INTERFACE", 3, "work command source is not the registered coordinator")
    if candidate.schema_version != (1, 0, 0):
        return _deny("INTERFACE", 1, "work candidate schema mismatch")
    if candidate.producer_boot_id == ZERO_UUID or candidate.command_id == ZERO_UUID:
        return _deny("INTERFACE", 3, "work candidate identity is zero")
    if type(candidate.sequence) is not int or candidate.sequence <= 0:
        return _deny("TRANSPORT", 4, "work candidate sequence is invalid")
    if not candidate.controller_status_success:
        return _deny("BACKEND", 2, "work candidate producer reported a controller failure")
    if candidate.epoch != expected_epoch:
        return _deny("SAFETY", 7, "work command session mismatch")
    if candidate.backend_session_id != expected_backend_session_id:
        return _deny("BACKEND", 1, "work backend session mismatch")
    if candidate.execution_authorization_id != execution_lease.lease_id:
        return _deny("SAFETY", 7, "work authorization mismatch")
    if not execution_lease.allowed_sources:
        return _deny("SAFETY", 10, "execution lease has no allowed source")
    if candidate.source not in execution_lease.allowed_sources:
        return _deny("SAFETY", 10, "execution lease does not allow work source")
    if not isinstance(candidate.payload, WorkCommandValues):
        return _deny("INTERFACE", 1, "work candidate payload type is invalid")
    timing = _validate_command_timing(
        generated_ros_ns=candidate.generated_ros_ns,
        max_transport_age_ns=candidate.max_transport_age_ns,
        valid_for_ns=candidate.valid_for_ns,
        received_ros_ns=candidate.received_ros_ns,
        received_steady_ns=candidate.received_steady_ns,
        time_quality_valid=candidate.time_quality_valid,
        now_ros_ns=now_ros_ns,
        now_steady_ns=now_steady_ns,
        valid_for_cap_ns=WORK_AUTHORIZED_VALID_CAP_NS,
        origin_age_cap_ns=WORK_AUTHORIZED_ORIGIN_CAP_NS,
        hop_age_cap_ns=WORK_AUTHORIZED_HOP_CAP_NS,
    )
    if not timing.accepted:
        return timing
    validation = validate_work_command(
        candidate.payload,
        _tighten_work_limits(work_limits, permit.work_limits),
        work_config,
    )
    if not validation.valid:
        return _validation_decision(validation)
    return SafetyDecision(
        True,
        "COMMON",
        0,
        "work command authorized",
        _earliest_expiry(base, timing),
    )


def _validate_gate_leases(
    expected_epoch: SessionEpoch,
    readiness_lease: LeaseEvidence | None,
    execution_lease: LeaseEvidence | None,
    permit: PermitEvidence | None,
    now_ros_ns: int,
    now_steady_ns: int,
) -> SafetyDecision:
    checks = [
        validate_lease(
            readiness_lease,
            expected_name="system_readiness",
            expected_epoch=expected_epoch,
            now_ros_ns=now_ros_ns,
            now_steady_ns=now_steady_ns,
            valid_for_cap_ns=READINESS_VALID_CAP_NS,
            origin_age_cap_ns=READINESS_ORIGIN_CAP_NS,
        ),
        validate_lease(
            execution_lease,
            expected_name="execution_authorization",
            expected_epoch=expected_epoch,
            now_ros_ns=now_ros_ns,
            now_steady_ns=now_steady_ns,
            valid_for_cap_ns=EXECUTION_VALID_CAP_NS,
            origin_age_cap_ns=EXECUTION_ORIGIN_CAP_NS,
        ),
    ]
    for decision in checks:
        if not decision.accepted:
            return decision
    if permit is None:
        return _deny("SAFETY", 6, "safety permit is missing")
    if permit.decision not in (PERMIT_DENY, PERMIT_LIMIT, PERMIT_ALLOW):
        return _deny("INTERFACE", 1, "safety permit decision is invalid")
    permit_check = validate_lease(
        permit.lease,
        expected_name="safety_permit",
        expected_epoch=expected_epoch,
        now_ros_ns=now_ros_ns,
        now_steady_ns=now_steady_ns,
        valid_for_cap_ns=SAFETY_PERMIT_VALID_CAP_NS,
        origin_age_cap_ns=SAFETY_PERMIT_ORIGIN_CAP_NS,
    )
    if not permit_check.accepted:
        return permit_check
    checks.append(permit_check)
    return SafetyDecision(
        True,
        "COMMON",
        0,
        "gate leases valid",
        _earliest_expiry(*checks),
    )


def _validate_command_timing(
    *,
    generated_ros_ns: int,
    max_transport_age_ns: int,
    valid_for_ns: int,
    received_ros_ns: int,
    received_steady_ns: int,
    time_quality_valid: bool,
    now_ros_ns: int,
    now_steady_ns: int,
    valid_for_cap_ns: int,
    origin_age_cap_ns: int,
    hop_age_cap_ns: int | None,
) -> SafetyDecision:
    if not time_quality_valid:
        return _deny(
            "TRANSPORT",
            5,
            "command time quality is invalid",
            cause=SafetyDecisionCause.COMMAND_TIMING,
        )
    _require_nonnegative(now_ros_ns, "now_ros_ns")
    _require_nonnegative(now_steady_ns, "now_steady_ns")
    if any(
        type(value) is not int
        for value in (
            generated_ros_ns,
            max_transport_age_ns,
            valid_for_ns,
            received_ros_ns,
            received_steady_ns,
        )
    ) or (
        generated_ros_ns <= 0
        or max_transport_age_ns <= 0
        or valid_for_ns <= 0
        or received_ros_ns <= 0
        or received_steady_ns < 0
    ):
        return _deny(
            "TRANSPORT",
            3,
            "command freshness metadata is invalid",
            cause=SafetyDecisionCause.COMMAND_TIMING,
        )
    receipt_origin_age = received_ros_ns - generated_ros_ns
    current_origin_age = now_ros_ns - generated_ros_ns
    elapsed_steady = now_steady_ns - received_steady_ns
    if receipt_origin_age < 0 or current_origin_age < 0 or elapsed_steady < 0:
        return _deny(
            "TRANSPORT",
            3,
            "command timestamp is from the future",
            cause=SafetyDecisionCause.COMMAND_TIMING,
        )
    if receipt_origin_age > min(max_transport_age_ns, origin_age_cap_ns) or current_origin_age > min(
        max_transport_age_ns, origin_age_cap_ns
    ):
        return _deny(
            "TRANSPORT",
            3,
            "command origin age is outside its bound",
            cause=SafetyDecisionCause.COMMAND_TIMING,
        )
    if hop_age_cap_ns is not None and elapsed_steady > hop_age_cap_ns:
        return _deny(
            "TRANSPORT",
            3,
            "command transport hop is stale",
            cause=SafetyDecisionCause.COMMAND_TIMING,
        )
    total_age = max(current_origin_age, receipt_origin_age + elapsed_steady)
    remaining = min(valid_for_ns, valid_for_cap_ns) - total_age
    if remaining <= 0:
        return _deny(
            "SAFETY",
            8,
            "command valid_for has expired",
            cause=SafetyDecisionCause.COMMAND_TIMING,
        )
    return SafetyDecision(True, "COMMON", 0, "command timing valid", now_steady_ns + remaining)


def tighten_motion_limits(base: MotionLimitValues, permit: MotionLimitValues) -> MotionLimitValues:
    """Intersect valid fields; a permit can never widen a backend limit."""

    def cap(bit: int, base_value: float, permit_value: float) -> tuple[int, float]:
        base_valid = bool(base.valid_fields & bit)
        permit_valid = bool(permit.valid_fields & bit)
        if base_valid and permit_valid:
            return bit, min(base_value, permit_value)
        if permit_valid:
            return bit, permit_value
        if base_valid:
            return bit, base_value
        return 0, 0.0

    values = (
        cap(1, base.max_forward_speed_mps, permit.max_forward_speed_mps),
        cap(2, base.max_reverse_speed_mps, permit.max_reverse_speed_mps),
        cap(4, base.max_acceleration_mps2, permit.max_acceleration_mps2),
        cap(8, base.max_deceleration_mps2, permit.max_deceleration_mps2),
        cap(16, base.max_front_wheel_angle_rad, permit.max_front_wheel_angle_rad),
        cap(32, base.max_front_wheel_angle_rate_radps, permit.max_front_wheel_angle_rate_radps),
    )
    return MotionLimitValues(
        sum(item[0] for item in values),
        values[0][1],
        values[1][1],
        values[2][1],
        values[3][1],
        values[4][1],
        values[5][1],
    )


# Keep the old private name for local callers while exposing the operation to
# ROS adapters that must report the exact limits applied to a command.
_tighten_motion_limits = tighten_motion_limits


def _tighten_work_limits(base: WorkLimitValues, permit: WorkLimitValues) -> WorkLimitValues:
    """Intersect work limits and preserve the permit's revision identity."""

    return WorkLimitValues(
        decision=min(base.decision, permit.decision),
        work_enable=base.work_enable and permit.work_enable,
        allowed_modes_mask=base.allowed_modes_mask & permit.allowed_modes_mask,
        max_brush_intensity=min(base.max_brush_intensity, permit.max_brush_intensity),
        max_suction_intensity=min(base.max_suction_intensity, permit.max_suction_intensity),
        max_spray_intensity=min(base.max_spray_intensity, permit.max_spray_intensity),
        stop_on_capacity_full=base.stop_on_capacity_full and permit.stop_on_capacity_full,
        limit_revision=permit.limit_revision or base.limit_revision,
        max_vehicle_speed_mps=_merge_optional_speed(
            base.max_vehicle_speed_mps, permit.max_vehicle_speed_mps
        ),
    )


def _validation_decision(result: ValidationResult) -> SafetyDecision:
    return _deny(result.domain, result.code, result.detail)


def _merge_optional_speed(base: float, permit: float) -> float:
    """Intersect optional work speed caps without treating zero as a cap."""

    if base < 0.0 or permit < 0.0:
        return 0.0
    if base == 0.0:
        return permit
    if permit == 0.0:
        return base
    return min(base, permit)


def _reject_candidate(candidate: CandidateValues, domain: str, code: int, detail: str) -> CandidateRejection:
    return CandidateRejection(candidate.source, domain, code, detail, candidate.command_id)


def _fault(source: str, domain: str, code: int, detail: str) -> CandidateRejection:
    return CandidateRejection(source, domain, code, detail)


def _ok(detail: str) -> SafetyDecision:
    return SafetyDecision(True, "COMMON", 0, detail)


def _deny(
    domain: str,
    code: int,
    detail: str,
    *,
    cause: SafetyDecisionCause = SafetyDecisionCause.GENERAL,
) -> SafetyDecision:
    return SafetyDecision(False, domain, code, detail, cause=cause)


def _earliest_expiry(*decisions: SafetyDecision) -> int:
    expiries = [item.expires_at_steady_ns for item in decisions]
    if any(value is None for value in expiries):
        raise ValueError("accepted safety decisions must carry steady expiry")
    return min(value for value in expiries if value is not None)


def _require_nonnegative(value: int, label: str) -> None:
    if type(value) is not int or value < 0:
        raise ValueError(f"{label} must be a non-negative integer")


def _require_positive(value: int, label: str) -> None:
    if type(value) is not int or value <= 0:
        raise ValueError(f"{label} must be a positive integer")
