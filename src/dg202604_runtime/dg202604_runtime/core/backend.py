"""Pure P1 backend admission and executor-watchdog logic.

This module intentionally has no ROS imports.  The Lifecycle nodes translate
ROS messages into these small value objects, while unit tests exercise the
safety decisions without needing DDS, simulation time, or generated IDL.
"""

from __future__ import annotations

import math
import uuid
from collections import deque
from dataclasses import dataclass
from enum import Enum


ZERO_UUID = uuid.UUID(int=0)


class DecisionKind(Enum):
    ACCEPTED = "ACCEPTED"
    REJECTED = "REJECTED"
    EXPIRED = "EXPIRED"
    SUPERSEDED = "SUPERSEDED"


@dataclass(frozen=True)
class SessionEpoch:
    run_id: uuid.UUID
    channel_session_id: uuid.UUID


@dataclass(frozen=True)
class CommandEnvelope:
    """The common metadata shared by authorized vehicle and work commands."""

    schema_version: tuple[int, int, int]
    run_id: uuid.UUID
    producer_boot_id: uuid.UUID
    channel_session_id: uuid.UUID
    sequence: int
    source: str
    command_id: uuid.UUID
    target_backend_session_id: uuid.UUID
    critical_authorization_ids: tuple[uuid.UUID, ...]
    generated_ros_ns: int
    max_transport_age_ns: int
    valid_for_ns: int
    time_quality_valid: bool
    authorization_succeeded: bool


@dataclass(frozen=True)
class CommandDecision:
    kind: DecisionKind
    domain: str
    code: int
    detail: str
    expires_at_steady_ns: int | None = None

    @property
    def accepted(self) -> bool:
        return self.kind is DecisionKind.ACCEPTED


class BackendCommandGate:
    """Admit commands only for one current system and backend session.

    The first accepted producer boot ID is bound for the current channel
    session.  A producer restart therefore cannot silently continue with the
    old session; the session authority must rotate the channel first.
    """

    def __init__(
        self,
        *,
        backend_session_id: uuid.UUID,
        expected_source: str,
        max_origin_age_ns: int,
        valid_for_cap_ns: int,
        replay_cache_size: int = 256,
    ) -> None:
        _require_nonzero_uuid(backend_session_id, "backend_session_id")
        if not expected_source or expected_source != expected_source.strip():
            raise ValueError("expected_source must be a non-empty trimmed string")
        _require_positive(max_origin_age_ns, "max_origin_age_ns")
        _require_positive(valid_for_cap_ns, "valid_for_cap_ns")
        _require_positive(replay_cache_size, "replay_cache_size")
        self.backend_session_id = backend_session_id
        self.expected_source = expected_source
        self.max_origin_age_ns = max_origin_age_ns
        self.valid_for_cap_ns = valid_for_cap_ns
        self._session: SessionEpoch | None = None
        self._producer_boot_id: uuid.UUID | None = None
        self._last_sequence: int | None = None
        self._seen_order: deque[uuid.UUID] = deque()
        self._seen_ids: set[uuid.UUID] = set()
        self._replay_cache_size = replay_cache_size

    def bind_session(self, session: SessionEpoch) -> None:
        _require_nonzero_uuid(session.run_id, "run_id")
        _require_nonzero_uuid(session.channel_session_id, "channel_session_id")
        if session != self._session:
            self._session = session
            self._producer_boot_id = None
            self._last_sequence = None
            self._seen_order.clear()
            self._seen_ids.clear()

    def unbind_session(self) -> None:
        self._session = None
        self._producer_boot_id = None
        self._last_sequence = None
        self._seen_order.clear()
        self._seen_ids.clear()

    def evaluate(
        self,
        envelope: CommandEnvelope,
        *,
        now_ros_ns: int,
        now_steady_ns: int,
    ) -> CommandDecision:
        _require_nonnegative(now_ros_ns, "now_ros_ns")
        _require_nonnegative(now_steady_ns, "now_steady_ns")
        if self._session is None:
            return _reject("BACKEND", 1, "no active system session")
        if envelope.schema_version != (1, 0, 0):
            return _reject("INTERFACE", 1, "authorized command schema must be 1.0.0")
        if (
            envelope.run_id != self._session.run_id
            or envelope.channel_session_id != self._session.channel_session_id
            or envelope.target_backend_session_id != self.backend_session_id
        ):
            return _reject("BACKEND", 1, "run, channel, or backend session mismatch")
        if envelope.source != self.expected_source:
            return _reject("BACKEND", 2, "unexpected authorized-command source")
        if (
            envelope.producer_boot_id == ZERO_UUID
            or envelope.command_id == ZERO_UUID
            or any(value == ZERO_UUID for value in envelope.critical_authorization_ids)
        ):
            return _reject("BACKEND", 2, "zero command or authorization identity")
        if not envelope.authorization_succeeded:
            return _reject("BACKEND", 2, "upstream authorization status is not successful")
        if type(envelope.sequence) is not int or envelope.sequence <= 0:
            return _reject("TRANSPORT", 4, "command sequence must be positive")
        if not envelope.time_quality_valid:
            return _expired("command source time is not valid and synchronized")
        if envelope.generated_ros_ns <= 0 or envelope.max_transport_age_ns <= 0:
            return _expired("command has no usable origin-age bound")
        origin_age_ns = now_ros_ns - envelope.generated_ros_ns
        allowed_origin_age_ns = min(envelope.max_transport_age_ns, self.max_origin_age_ns)
        if origin_age_ns < 0 or origin_age_ns > allowed_origin_age_ns:
            return _expired("command origin age is outside its permitted bound")
        if envelope.valid_for_ns <= 0:
            return _expired("command valid_for is zero or negative")
        if self._producer_boot_id is not None and envelope.producer_boot_id != self._producer_boot_id:
            return _reject("BACKEND", 1, "producer restarted without a new channel session")
        if envelope.command_id in self._seen_ids:
            return _superseded("command_id was already accepted in this session")
        if self._last_sequence is not None and envelope.sequence <= self._last_sequence:
            return _superseded("command sequence duplicated or regressed")

        self._producer_boot_id = envelope.producer_boot_id
        self._last_sequence = envelope.sequence
        self._remember(envelope.command_id)
        # ``generated_ros_ns`` remains the original command timestamp across
        # arbiter/gate hops.  Subtract that already-consumed age before arming
        # the local steady-clock watchdog; otherwise every adapter hop would
        # silently grant a fresh full ``valid_for`` window.
        remaining_ns = min(envelope.valid_for_ns, self.valid_for_cap_ns) - origin_age_ns
        if remaining_ns <= 0:
            return _expired("command valid_for elapsed before backend admission")
        return CommandDecision(
            DecisionKind.ACCEPTED,
            "COMMON",
            0,
            "authorized command admitted",
            now_steady_ns + remaining_ns,
        )

    def _remember(self, command_id: uuid.UUID) -> None:
        if len(self._seen_order) >= self._replay_cache_size:
            oldest = self._seen_order.popleft()
            self._seen_ids.remove(oldest)
        self._seen_order.append(command_id)
        self._seen_ids.add(command_id)


# VehicleMotionCommand bit and enum values are repeated here deliberately.  The
# pure core cannot import generated ROS classes, and the interface smoke tests
# separately freeze the IDL constants to these values.
VEHICLE_VALID_LONGITUDINAL_MODE = 1
VEHICLE_VALID_TARGET_SPEED = 2
VEHICLE_VALID_TARGET_ACCELERATION = 4
VEHICLE_VALID_ACCELERATION_LIMIT = 8
VEHICLE_VALID_DECELERATION_LIMIT = 16
VEHICLE_VALID_FRONT_WHEEL_ANGLE = 32
VEHICLE_VALID_FRONT_WHEEL_ANGLE_RATE_LIMIT = 64
VEHICLE_VALID_GEAR = 128
VEHICLE_VALID_STOP_MODE = 256
VEHICLE_ALL_FIELDS = 511
VEHICLE_MODE_SPEED = 1
VEHICLE_MODE_ACCELERATION = 2
VEHICLE_MODE_STOP = 3
VEHICLE_GEAR_NEUTRAL = 2
VEHICLE_GEAR_DRIVE = 3
VEHICLE_GEAR_REVERSE = 4


class VehicleLeaseExpiryAction(Enum):
    """授权车辆命令租约到期后，backend 允许采取的两种动作。"""

    RETIRE_CONFIRMED_STOP = "RETIRE_CONFIRMED_STOP"
    ENTER_STOPPING = "ENTER_STOPPING"


def vehicle_lease_expiry_action(
    *,
    longitudinal_mode: int,
    stopped_confirmed: bool,
) -> VehicleLeaseExpiryAction:
    """区分保护性 STOP 的正常退休与运动命令的失效停车。

    STOP 只有在 backend 已从其注册状态源确认车辆静止后，才可以在
    租约到期时保持健康 READY。运动命令以及尚未确认静止的 STOP 都
    必须进入 fail-closed 的 STOPPING，不能借由租约到期静默重新使能。
    """

    if longitudinal_mode == VEHICLE_MODE_STOP and stopped_confirmed:
        return VehicleLeaseExpiryAction.RETIRE_CONFIRMED_STOP
    return VehicleLeaseExpiryAction.ENTER_STOPPING


@dataclass(frozen=True)
class VehicleCommandValues:
    valid_fields: int
    longitudinal_mode: int
    target_speed_mps: float
    target_acceleration_mps2: float
    acceleration_limit_mps2: float
    deceleration_limit_mps2: float
    front_wheel_angle_rad: float
    front_wheel_angle_rate_limit_radps: float
    gear: int
    stop_mode: int


@dataclass(frozen=True)
class MotionLimitValues:
    valid_fields: int
    max_forward_speed_mps: float
    max_reverse_speed_mps: float
    max_acceleration_mps2: float
    max_deceleration_mps2: float
    max_front_wheel_angle_rad: float
    max_front_wheel_angle_rate_radps: float


@dataclass(frozen=True)
class VehicleValidationConfig:
    max_forward_speed_mps: float
    max_reverse_speed_mps: float
    max_acceleration_mps2: float
    max_deceleration_mps2: float
    max_front_wheel_angle_rad: float
    max_front_wheel_angle_rate_radps: float
    supported_gears: tuple[int, ...]
    supported_stop_modes: tuple[int, ...]


@dataclass(frozen=True)
class ValidationResult:
    valid: bool
    domain: str
    code: int
    detail: str


def validate_vehicle_command(
    command: VehicleCommandValues,
    limits: MotionLimitValues,
    config: VehicleValidationConfig,
) -> ValidationResult:
    """Validate the P1 minimal speed/stop executor without hidden field reuse."""
    fields = command.valid_fields
    if type(fields) is not int or fields <= 0 or fields & ~VEHICLE_ALL_FIELDS:
        return _invalid("vehicle valid_fields is empty or contains unknown bits")
    if not fields & VEHICLE_VALID_LONGITUDINAL_MODE:
        return _invalid("longitudinal_mode must be explicitly valid")
    if command.gear not in config.supported_gears and fields & VEHICLE_VALID_GEAR:
        return _unsupported("requested gear is not in VehicleCapabilities")

    if command.longitudinal_mode == VEHICLE_MODE_ACCELERATION:
        return _unsupported("P1-02 minimal executor does not implement acceleration mode")
    if command.longitudinal_mode == VEHICLE_MODE_SPEED:
        required = VEHICLE_VALID_TARGET_SPEED | VEHICLE_VALID_GEAR
        forbidden = VEHICLE_VALID_TARGET_ACCELERATION | VEHICLE_VALID_STOP_MODE
        if fields & required != required or fields & forbidden:
            return _invalid("speed mode needs target_speed and gear only")
        speed = command.target_speed_mps
        if not math.isfinite(speed):
            return _invalid("target_speed_mps must be finite")
        if speed > 0 and command.gear != VEHICLE_GEAR_DRIVE:
            return _invalid("positive target speed requires DRIVE")
        if speed < 0 and command.gear != VEHICLE_GEAR_REVERSE:
            return _invalid("negative target speed requires REVERSE")
        if speed == 0 and command.gear not in {
            VEHICLE_GEAR_NEUTRAL,
            VEHICLE_GEAR_DRIVE,
            VEHICLE_GEAR_REVERSE,
        }:
            return _invalid("zero speed requires N, D, or R")
        if speed > config.max_forward_speed_mps or speed < -config.max_reverse_speed_mps:
            return _invalid("target speed exceeds VehicleCapabilities")
        if limits.valid_fields & 1 and speed > limits.max_forward_speed_mps:
            return _invalid("target speed exceeds applied forward limit")
        if limits.valid_fields & 2 and speed < -limits.max_reverse_speed_mps:
            return _invalid("target speed exceeds applied reverse limit")
    elif command.longitudinal_mode == VEHICLE_MODE_STOP:
        if not fields & VEHICLE_VALID_STOP_MODE:
            return _invalid("stop mode must be explicitly valid")
        if fields & (VEHICLE_VALID_TARGET_SPEED | VEHICLE_VALID_TARGET_ACCELERATION):
            return _invalid("stop mode cannot carry a speed or acceleration target")
        if command.stop_mode not in config.supported_stop_modes:
            return _unsupported("requested stop mode is not in VehicleCapabilities")
    else:
        return _invalid("unknown longitudinal mode")

    checks = (
        (
            VEHICLE_VALID_ACCELERATION_LIMIT,
            command.acceleration_limit_mps2,
            config.max_acceleration_mps2,
            limits.valid_fields & 4,
            limits.max_acceleration_mps2,
            "acceleration limit",
        ),
        (
            VEHICLE_VALID_DECELERATION_LIMIT,
            command.deceleration_limit_mps2,
            config.max_deceleration_mps2,
            limits.valid_fields & 8,
            limits.max_deceleration_mps2,
            "deceleration limit",
        ),
        (
            VEHICLE_VALID_FRONT_WHEEL_ANGLE,
            abs(command.front_wheel_angle_rad),
            config.max_front_wheel_angle_rad,
            limits.valid_fields & 16,
            limits.max_front_wheel_angle_rad,
            "front-wheel angle",
        ),
        (
            VEHICLE_VALID_FRONT_WHEEL_ANGLE_RATE_LIMIT,
            command.front_wheel_angle_rate_limit_radps,
            config.max_front_wheel_angle_rate_radps,
            limits.valid_fields & 32,
            limits.max_front_wheel_angle_rate_radps,
            "front-wheel angle-rate limit",
        ),
    )
    for field, value, capability_max, limit_active, applied_max, label in checks:
        if fields & field:
            if not math.isfinite(value) or value < 0 or value > capability_max:
                return _invalid(f"{label} is invalid or exceeds VehicleCapabilities")
            if limit_active and value > applied_max:
                return _invalid(f"{label} exceeds applied MotionLimits")
    if not fields & VEHICLE_VALID_FRONT_WHEEL_ANGLE and command.front_wheel_angle_rad != 0:
        return _invalid("undeclared front-wheel angle must be zero")
    return ValidationResult(True, "COMMON", 0, "vehicle command supported")


WORK_VALID_ENABLE = 1
WORK_VALID_MODE = 2
WORK_VALID_BRUSH_INTENSITY = 4
WORK_VALID_SUCTION_INTENSITY = 8
WORK_VALID_SPRAY_INTENSITY = 16
WORK_VALID_STOP_ON_CAPACITY_FULL = 32
WORK_ALL_FIELDS = 63
WORK_MODE_OFF = 0
WORK_DECISION_DENY = 0


@dataclass(frozen=True)
class WorkCommandValues:
    valid_fields: int
    device_id: str
    enable: bool
    mode: int
    brush_intensity: float
    suction_intensity: float
    spray_intensity: float
    stop_on_capacity_full: bool
    required_interlock_revision: int


@dataclass(frozen=True)
class WorkLimitValues:
    decision: int
    work_enable: bool
    allowed_modes_mask: int
    max_brush_intensity: float
    max_suction_intensity: float
    max_spray_intensity: float
    stop_on_capacity_full: bool
    limit_revision: int
    # Optional vehicle-speed cap carried by the work safety contract.  Zero
    # means that this work layer does not impose an additional speed limit;
    # the vehicle safety contract remains authoritative for motion limits.
    max_vehicle_speed_mps: float = 0.0


@dataclass(frozen=True)
class WorkValidationConfig:
    device_id: str
    supported_modes: tuple[int, ...]
    supported_command_fields: int
    max_brush_intensity: float
    max_suction_intensity: float
    max_spray_intensity: float


def validate_work_command(
    command: WorkCommandValues,
    limits: WorkLimitValues,
    config: WorkValidationConfig,
) -> ValidationResult:
    """Reject unsupported work fields instead of silently ignoring hardware gaps."""
    fields = command.valid_fields
    required = WORK_VALID_ENABLE | WORK_VALID_MODE
    if type(fields) is not int or fields & required != required or fields & ~WORK_ALL_FIELDS:
        return _invalid("work enable/mode must be explicit and valid_fields must be known")
    if fields & ~config.supported_command_fields:
        return _unsupported("requested work field is not in WorkDeviceCapabilities")
    if command.device_id != config.device_id:
        return _unsupported("work device_id does not match this backend")
    if command.mode not in config.supported_modes:
        return _unsupported("requested work mode is not supported")
    if command.enable:
        if command.mode == WORK_MODE_OFF:
            return _invalid("enabled work command cannot use MODE_OFF")
        if not fields & WORK_VALID_STOP_ON_CAPACITY_FULL or not command.stop_on_capacity_full:
            return _invalid("enabled work command must explicitly stop on capacity full")
        if limits.decision == WORK_DECISION_DENY or not limits.work_enable:
            return _invalid("applied work safety limits deny enable")
        if not limits.allowed_modes_mask & (1 << command.mode):
            return _invalid("requested mode is not allowed by the interlock")
        if (
            command.required_interlock_revision <= 0
            or command.required_interlock_revision != limits.limit_revision
        ):
            return _invalid("work interlock revision is missing or mismatched")
        if limits.stop_on_capacity_full is not True:
            return _invalid("applied work limits do not preserve capacity-full stop")
    elif command.mode != WORK_MODE_OFF:
        return _invalid("disabled work command must use MODE_OFF")

    intensity_checks = (
        (
            WORK_VALID_BRUSH_INTENSITY,
            command.brush_intensity,
            config.max_brush_intensity,
            limits.max_brush_intensity,
            "brush intensity",
        ),
        (
            WORK_VALID_SUCTION_INTENSITY,
            command.suction_intensity,
            config.max_suction_intensity,
            limits.max_suction_intensity,
            "suction intensity",
        ),
        (
            WORK_VALID_SPRAY_INTENSITY,
            command.spray_intensity,
            config.max_spray_intensity,
            limits.max_spray_intensity,
            "spray intensity",
        ),
    )
    for field, value, capability_max, applied_max, label in intensity_checks:
        if fields & field:
            if not math.isfinite(value) or not 0 <= value <= capability_max or value > applied_max:
                return _invalid(f"{label} is invalid or exceeds capability/interlock limits")
        elif value != 0:
            return _invalid(f"undeclared {label} must be zero")
    return ValidationResult(True, "COMMON", 0, "work command supported")


@dataclass(frozen=True)
class WatchdogSnapshot:
    active: bool
    tripped: bool
    last_input_steady_ns: int | None
    trip_count: int


class HeartbeatStartupGate:
    """在运行期 watchdog 武装前确认 backend 心跳已经稳定。

    资格窗口不会延长运行期 timeout。任一达到 ``max_gap_ns`` 的启动
    间隔或 steady clock 回退都会清空资格；调用方一旦允许执行器 active，
    应绕过资格等待并立即武装真正的 ``ExecutorWatchdog``。
    """

    def __init__(self, qualification_ns: int, max_gap_ns: int) -> None:
        _require_positive(qualification_ns, "qualification_ns")
        _require_positive(max_gap_ns, "max_gap_ns")
        self.qualification_ns = qualification_ns
        self.max_gap_ns = max_gap_ns
        self._first_input_ns: int | None = None
        self._last_input_ns: int | None = None

    def observe(self, now_steady_ns: int) -> bool:
        _require_nonnegative(now_steady_ns, "now_steady_ns")
        if (
            self._last_input_ns is None
            or now_steady_ns <= self._last_input_ns
            or now_steady_ns - self._last_input_ns >= self.max_gap_ns
        ):
            self._first_input_ns = now_steady_ns
            self._last_input_ns = now_steady_ns
            return False
        self._last_input_ns = now_steady_ns
        assert self._first_input_ns is not None
        return now_steady_ns - self._first_input_ns >= self.qualification_ns

    def reset(self) -> None:
        self._first_input_ns = None
        self._last_input_ns = None


class ExecutorWatchdog:
    """Independent steady-clock final-command watchdog for a minimal actuator."""

    def __init__(self, timeout_ns: int) -> None:
        _require_positive(timeout_ns, "timeout_ns")
        self.timeout_ns = timeout_ns
        self._active = False
        self._tripped = False
        self._last_input_ns: int | None = None
        self._last_now_ns: int | None = None
        self._armed_at_ns: int | None = None
        self._trip_count = 0

    def arm(self, now_steady_ns: int) -> WatchdogSnapshot:
        """Start the watchdog window before the backend publishes anything."""
        self._advance(now_steady_ns)
        if self._armed_at_ns is None:
            self._armed_at_ns = now_steady_ns
        return self.snapshot()

    def feed(self, now_steady_ns: int, *, active: bool) -> WatchdogSnapshot:
        self._advance(now_steady_ns)
        self._last_input_ns = now_steady_ns
        # A triggered watchdog is latched.  A late state message, including a
        # message from a backend that just restarted, must not auto-rearm the
        # simulated actuator.  Re-arming belongs to a future explicit reset
        # protocol and is deliberately absent from this minimal P1 core.
        if not self._tripped:
            self._active = bool(active)
        return self.snapshot()

    def tick(self, now_steady_ns: int) -> WatchdogSnapshot:
        regressed = self._last_now_ns is not None and now_steady_ns < self._last_now_ns
        self._advance(now_steady_ns)
        if regressed:
            self._trip()
        elif (
            self._last_input_ns is not None
            and now_steady_ns - self._last_input_ns >= self.timeout_ns
            and not self._tripped
        ):
            self._trip()
        elif (
            self._last_input_ns is None
            and self._armed_at_ns is not None
            and now_steady_ns - self._armed_at_ns >= self.timeout_ns
            and not self._tripped
        ):
            # No backend heartbeat is itself a fault.  This closes the gap
            # between watchdog startup and the first backend state message.
            self._trip()
        return self.snapshot()

    def invalidate(self) -> WatchdogSnapshot:
        """Latch the safe state when the producer/backend session changes."""
        self._trip()
        return self.snapshot()

    def snapshot(self) -> WatchdogSnapshot:
        return WatchdogSnapshot(
            self._active,
            self._tripped,
            self._last_input_ns,
            self._trip_count,
        )

    def _advance(self, now_steady_ns: int) -> None:
        _require_nonnegative(now_steady_ns, "now_steady_ns")
        self._last_now_ns = now_steady_ns

    def _trip(self) -> None:
        self._active = False
        self._tripped = True
        self._trip_count += 1


def _reject(domain: str, code: int, detail: str) -> CommandDecision:
    return CommandDecision(DecisionKind.REJECTED, domain, code, detail)


def _expired(detail: str) -> CommandDecision:
    return CommandDecision(DecisionKind.EXPIRED, "BACKEND", 3, detail)


def _superseded(detail: str) -> CommandDecision:
    return CommandDecision(DecisionKind.SUPERSEDED, "TRANSPORT", 4, detail)


def _invalid(detail: str) -> ValidationResult:
    return ValidationResult(False, "BACKEND", 2, detail)


def _unsupported(detail: str) -> ValidationResult:
    return ValidationResult(False, "BACKEND", 4, detail)


def _require_nonzero_uuid(value: uuid.UUID, label: str) -> None:
    if not isinstance(value, uuid.UUID) or value == ZERO_UUID:
        raise ValueError(f"{label} must be a nonzero UUID")


def _require_positive(value: int, label: str) -> None:
    if type(value) is not int or value <= 0:
        raise ValueError(f"{label} must be a positive integer")


def _require_nonnegative(value: int, label: str) -> None:
    if type(value) is not int or value < 0:
        raise ValueError(f"{label} must be a non-negative integer")
