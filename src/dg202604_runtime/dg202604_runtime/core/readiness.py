"""Fail-closed readiness aggregation for the P1 infrastructure stage."""

from __future__ import annotations

import uuid
from dataclasses import dataclass

from .identity_clock import ClockSnapshot, IdentitySnapshot
from .profile import ProfileConfig


@dataclass(frozen=True)
class ComponentEvidence:
    name: str
    lifecycle_state: str
    observed_steady_ns: int
    max_age_ns: int
    config_hash: str
    run_id: uuid.UUID
    channel_session_id: uuid.UUID
    fresh: bool = True
    capabilities_verified: bool = False
    ready: bool = True


@dataclass(frozen=True)
class ReadinessDecision:
    infrastructure_ready: bool
    can_accept_start: bool
    motion_ready: bool
    work_ready: bool
    status_code: str
    blocking_components: tuple[str, ...]


class ReadinessGate:
    """Evaluate current evidence without retaining or reviving old readiness.

    Missing evidence, stale evidence, and an ACTIVE-but-unready component all
    produce a denial. P1-01 intentionally has no synthetic component evidence.
    """

    def evaluate(
        self,
        now_steady_ns: int,
        profile: ProfileConfig | None,
        identity: IdentitySnapshot | None,
        clock: ClockSnapshot | None,
        evidence: tuple[ComponentEvidence, ...] = (),
    ) -> ReadinessDecision:
        if type(now_steady_ns) is not int or now_steady_ns < 0:
            raise ValueError("now_steady_ns must be a non-negative integer")
        if profile is None:
            return self._deny("INTERFACE/REGISTRY_MISMATCH", ("profile_config",))
        if identity is None or not identity.ready:
            return self._deny("TRANSPORT/SESSION_CLOSED", ("session_manager",))
        if clock is None or not clock.healthy:
            return self._deny("TRANSPORT/TIME_UNCERTAIN", ("clock_monitor",))

        by_name: dict[str, ComponentEvidence] = {}
        duplicate_names: set[str] = set()
        for item in evidence:
            if item.name in by_name:
                duplicate_names.add(item.name)
            by_name[item.name] = item
        blocked: list[str] = sorted(duplicate_names)
        for requirement in profile.required_components:
            item = by_name.get(requirement.name)
            valid = item is not None and self._component_valid(
                now_steady_ns,
                profile,
                identity,
                item,
                requirement.capability_required,
            )
            if not valid:
                blocked.append(requirement.name)
        blocked = sorted(set(blocked))
        if blocked:
            return ReadinessDecision(True, False, False, False, "COMMON/NOT_READY", tuple(blocked))
        return ReadinessDecision(True, True, True, True, "COMMON/OK", ())

    @staticmethod
    def _component_valid(
        now_steady_ns: int,
        profile: ProfileConfig,
        identity: IdentitySnapshot,
        item: ComponentEvidence,
        capability_required: bool,
    ) -> bool:
        if type(item.observed_steady_ns) is not int or type(item.max_age_ns) is not int:
            return False
        age = now_steady_ns - item.observed_steady_ns
        return (
            item.lifecycle_state == "ACTIVE"
            and item.fresh
            and item.ready
            and item.max_age_ns > 0
            and 0 <= age <= item.max_age_ns
            and item.config_hash == profile.config_hash
            and item.run_id == identity.run_id
            and item.channel_session_id == identity.channel_session_id
            and (item.capabilities_verified or not capability_required)
        )

    @staticmethod
    def _deny(status_code: str, blocked: tuple[str, ...]) -> ReadinessDecision:
        return ReadinessDecision(False, False, False, False, status_code, blocked)
