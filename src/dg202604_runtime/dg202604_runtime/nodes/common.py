"""Small ROS 2 conversion and QoS helpers shared by P1 nodes."""

from __future__ import annotations

import uuid
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration, Time
from dg202604_interfaces.msg import (
    FreshnessMetadata,
    MessageContext,
    ResultCode,
    ResultStatus,
    TimeQuality,
    TransportSessionState,
)
from rclpy.duration import Duration as RclpyDuration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from unique_identifier_msgs.msg import UUID as UUIDMessage


def spin_node_until_shutdown(node: Node) -> None:
    """Spin one node and treat ROS context teardown as a normal process exit.

    SIGINT/SIGTERM can close the default rclpy context while the executor is
    waiting. Suppress only that shutdown path; an RCLError raised while the
    context is still valid remains a real fault and is re-raised.
    """
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001 - only suppressed after context shutdown
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def package_profile_paths() -> tuple[Path, Path, Path]:
    """Resolve installed read-only profile assets; nodes must not edit these files."""
    share = Path(get_package_share_directory("dg202604_runtime"))
    return share, share / "config/profiles/p1_pc_sil.json", share / "config/profiles/p1_pc_sil.lock.json"


def lease_qos(*, deadline_ms: int, lifespan_ms: int) -> QoSProfile:
    """Build the volatile keep-last-1 QoS used by short safety/state leases.

    DDS deadline/lifespan only help transport filtering and diagnostics. The
    nodes still apply the application-level freshness and session checks.
    """
    return QoSProfile(
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.VOLATILE,
        deadline=RclpyDuration(nanoseconds=deadline_ms * 1_000_000),
        lifespan=RclpyDuration(nanoseconds=lifespan_ms * 1_000_000),
    )


def stream_qos(*, depth: int, deadline_ms: int = 0, lifespan_ms: int = 0) -> QoSProfile:
    """Build the finite volatile QoS used by P1 command and safety streams."""

    if type(depth) is not int or depth <= 0:
        raise ValueError("stream QoS depth must be a positive integer")
    if type(deadline_ms) is not int or deadline_ms < 0:
        raise ValueError("stream QoS deadline must be a non-negative integer")
    if type(lifespan_ms) is not int or lifespan_ms < 0:
        raise ValueError("stream QoS lifespan must be a non-negative integer")
    return QoSProfile(
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.VOLATILE,
        deadline=RclpyDuration(nanoseconds=deadline_ms * 1_000_000),
        lifespan=RclpyDuration(nanoseconds=lifespan_ms * 1_000_000),
    )


def state_snapshot_qos() -> QoSProfile:
    """构造可靠、瞬态本地、只保留最新一条的权威状态 QoS。

    这种 QoS 让新打开或重连的上位机立即拿到机器人真实状态，不需要在界面内部维护
    第二套任务状态机。它仅适用于显示/状态快照，不能替代短租约授权。
    """

    return QoSProfile(
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=QoSReliabilityPolicy.RELIABLE,
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    )


def clock_qos() -> QoSProfile:
    """Use the ROS clock transport profile; safety expiry uses steady time below."""
    return QoSProfile(
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=QoSReliabilityPolicy.BEST_EFFORT,
        durability=QoSDurabilityPolicy.VOLATILE,
    )


def uuid_to_msg(value: uuid.UUID) -> UUIDMessage:
    message = UUIDMessage()
    message.uuid = list(value.bytes)
    return message


def uuid_from_msg(message: UUIDMessage) -> uuid.UUID:
    return uuid.UUID(bytes=bytes(message.uuid))


def duration_to_ns(message: Duration) -> int:
    """Convert a ROS duration without accepting implicit floating-point units."""

    return int(message.sec) * 1_000_000_000 + int(message.nanosec)


def time_from_msg(message: Time) -> int:
    """Convert a ROS time stamp to integer nanoseconds."""

    return int(message.sec) * 1_000_000_000 + int(message.nanosec)


def schema_version_tuple(context: MessageContext) -> tuple[int, int, int]:
    """Return the generated schema tuple used by pure admission rules."""

    return (
        int(context.schema_version.major),
        int(context.schema_version.minor),
        int(context.schema_version.patch),
    )


def session_epoch_from_message(message: TransportSessionState):
    """Extract a ready, nonzero run/channel epoch from the authority message."""

    from ..core.backend import SessionEpoch
    from ..core.identity_clock import ZERO_UUID

    if message.state != TransportSessionState.READY:
        return None
    run_id = uuid_from_msg(message.context.run_id)
    channel_session_id = uuid_from_msg(message.context.channel_session_id)
    if run_id == ZERO_UUID or channel_session_id == ZERO_UUID:
        return None
    return SessionEpoch(run_id, channel_session_id)


def freshness_time_quality_valid(freshness: FreshnessMetadata) -> bool:
    """Require an explicit source stamp and synchronized producer clock."""

    return bool(
        time_from_msg(freshness.generated_stamp) > 0
        and freshness.time_quality.source_stamp_valid
        and freshness.time_quality.sync_state == TimeQuality.SYNC_SYNCED
    )


def time_to_msg(nanoseconds: int) -> Time:
    message = Time()
    message.sec = nanoseconds // 1_000_000_000
    message.nanosec = nanoseconds % 1_000_000_000
    return message


def zero_duration() -> Duration:
    return Duration(sec=0, nanosec=0)


def set_time_quality(target: TimeQuality, *, sim_time: bool, stamp_ns: int) -> None:
    target.source_stamp_valid = stamp_ns > 0
    target.clock_domain = TimeQuality.CLOCK_SIM_TIME if sim_time else TimeQuality.CLOCK_SYSTEM_TIME
    target.sync_state = TimeQuality.SYNC_SYNCED if stamp_ns > 0 else TimeQuality.SYNC_UNKNOWN
    target.receive_stamp_valid = stamp_ns > 0
    target.receive_stamp = time_to_msg(stamp_ns)


def set_context(
    target: MessageContext,
    *,
    run_id: uuid.UUID,
    producer_boot_id: uuid.UUID,
    channel_session_id: uuid.UUID,
    sequence: int,
    source: str,
) -> None:
    """Fill the common identity header without inventing a second authority."""
    target.schema_version.major = 1
    target.schema_version.minor = 0
    target.schema_version.patch = 0
    target.run_id = uuid_to_msg(run_id)
    target.producer_boot_id = uuid_to_msg(producer_boot_id)
    target.channel_session_id = uuid_to_msg(channel_session_id)
    target.sequence = sequence
    target.source = source
    target.has_test_id = False
    target.test_id = ""


def set_freshness(target, *, stamp_ns: int, max_age_ms: int, valid_for_ms: int, sim_time: bool) -> None:
    """Attach ROS-time freshness metadata; steady timers enforce expiry independently."""
    target.generated_stamp = time_to_msg(stamp_ns)
    target.max_transport_age = Duration(sec=max_age_ms // 1000, nanosec=(max_age_ms % 1000) * 1_000_000)
    target.valid_for = Duration(sec=valid_for_ms // 1000, nanosec=(valid_for_ms % 1000) * 1_000_000)
    set_time_quality(target.time_quality, sim_time=sim_time, stamp_ns=stamp_ns)


def set_result(target: ResultStatus, *, success: bool, domain: str, code: int, detail: str) -> None:
    """Map a machine result code and keep human detail out of control branching.

    ``ResultStatus.detail`` is bounded to 256 characters by the ROS interface.
    Clamp diagnostic text here so an oversized component list cannot crash a
    control node while assigning the generated message field.
    """
    catalog = {
        ("COMMON", 0): (ResultCode.SEVERITY_INFO, False, ResultCode.RECOVERY_NONE),
        ("COMMON", 2): (ResultCode.SEVERITY_WARNING, True, ResultCode.RECOVERY_RETRY),
        ("INTERFACE", 4): (ResultCode.SEVERITY_ERROR, False, ResultCode.RECOVERY_RECONFIGURE),
        ("TRANSPORT", 1): (ResultCode.SEVERITY_ERROR, True, ResultCode.RECOVERY_RETRY),
        ("TRANSPORT", 4): (ResultCode.SEVERITY_ERROR, True, ResultCode.RECOVERY_RECONFIGURE),
        ("TRANSPORT", 5): (ResultCode.SEVERITY_ERROR, True, ResultCode.RECOVERY_RECONFIGURE),
        ("BACKEND", 1): (ResultCode.SEVERITY_ERROR, True, ResultCode.RECOVERY_RECONFIGURE),
        ("BACKEND", 2): (ResultCode.SEVERITY_ERROR, True, ResultCode.RECOVERY_RETRY),
        ("BACKEND", 3): (ResultCode.SEVERITY_ERROR, True, ResultCode.RECOVERY_RETRY),
        ("BACKEND", 4): (ResultCode.SEVERITY_ERROR, False, ResultCode.RECOVERY_RECONFIGURE),
        ("BACKEND", 5): (ResultCode.SEVERITY_CRITICAL, False, ResultCode.RECOVERY_OPERATOR),
        ("MISSION", 1): (ResultCode.SEVERITY_ERROR, False, ResultCode.RECOVERY_OPERATOR),
        ("MISSION", 2): (ResultCode.SEVERITY_WARNING, True, ResultCode.RECOVERY_RETRY),
        ("MISSION", 3): (ResultCode.SEVERITY_ERROR, False, ResultCode.RECOVERY_OPERATOR),
        ("MISSION", 4): (ResultCode.SEVERITY_ERROR, False, ResultCode.RECOVERY_RECONFIGURE),
        ("MISSION", 5): (ResultCode.SEVERITY_WARNING, False, ResultCode.RECOVERY_OPERATOR),
        ("MISSION", 6): (ResultCode.SEVERITY_ERROR, False, ResultCode.RECOVERY_OPERATOR),
        ("COMMON", 1): (ResultCode.SEVERITY_ERROR, False, ResultCode.RECOVERY_NONE),
        ("COMMON", 3): (ResultCode.SEVERITY_WARNING, True, ResultCode.RECOVERY_RETRY),
        ("COMMON", 4): (ResultCode.SEVERITY_ERROR, False, ResultCode.RECOVERY_OPERATOR),
        ("COMMON", 5): (ResultCode.SEVERITY_ERROR, False, ResultCode.RECOVERY_OPERATOR),
        ("COMMON", 6): (ResultCode.SEVERITY_ERROR, False, ResultCode.RECOVERY_RECONFIGURE),
        ("COMMON", 8): (ResultCode.SEVERITY_ERROR, True, ResultCode.RECOVERY_RESTART),
    }
    severity, retryable, recovery = catalog.get(
        (domain, code),
        (ResultCode.SEVERITY_WARNING, not success, ResultCode.RECOVERY_RETRY),
    )
    target.success = success
    target.code = ResultCode()
    target.code.domain = domain
    target.code.code = code
    target.code.severity = severity
    target.code.retryable = retryable
    target.code.recovery_policy = recovery
    target.detail = detail if len(detail) <= 256 else detail[:253] + "..."
