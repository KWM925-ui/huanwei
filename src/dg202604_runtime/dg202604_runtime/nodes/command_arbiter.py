"""P1-03 Lifecycle command arbiter.

The arbiter accepts only registered candidate sources, verifies the current
readiness and execution leases, applies deterministic priority/tie-breaking,
and publishes a short-lived selection.  It never sends a backend command and
it never interprets safety-state snapshots as motion permission.
"""

from __future__ import annotations

import copy
import uuid

import rclpy
from dg202604_interfaces.msg import (
    ExecutionAuthorization,
    RejectedCandidateSummary,
    SelectedVehicleCommand,
    SystemReadiness,
    VehicleCommandCandidate,
)
from ..core.backend import SessionEpoch
from ..core.identity_clock import ZERO_UUID
from ..core.safety import CommandArbiter, SourceRule
from .common import set_context, set_freshness, set_result, spin_node_until_shutdown, uuid_to_msg
from .p1_03_base import P103LifecycleNode
from .safety_ros import (
    EXECUTION_AUTHORIZATION_QOS,
    SYSTEM_READINESS_QOS,
    VEHICLE_CANDIDATE_QOS,
    VEHICLE_SELECTED_QOS,
    ReceivedMessage,
    capture,
    execution_lease,
    fill_vehicle_command,
    readiness_lease,
    vehicle_candidate_values,
)


class CommandArbiterNode(P103LifecycleNode):
    """Select one admissible candidate without extending its original TTL."""

    def __init__(self) -> None:
        super().__init__("command_arbiter")
        self._publisher = None
        # 领域订阅不能复用 rclpy.Node 的内部 ``_subscriptions`` 列表。
        # Node 依靠该列表把 DDS 实体交给 executor 调度。
        self._domain_subscriptions = []
        self._arbiter: CommandArbiter | None = None
        self._readiness: ReceivedMessage | None = None
        self._execution: ReceivedMessage | None = None
        self._pending_candidates: dict[str, ReceivedMessage] = {}
        self._sequence = 0

    def _configure_component(self) -> None:
        self._arbiter = CommandArbiter(
            (
                SourceRule("trajectory_controller", (10,)),
                SourceRule("controlled_teleop", (20,)),
                SourceRule("test_source", (30,), enabled=False, test_id_required=True),
            )
        )
        self._publisher = self.create_lifecycle_publisher(
            SelectedVehicleCommand,
            "vehicle/command_selected",
            VEHICLE_SELECTED_QOS,
        )
        self._domain_subscriptions = [
            self.create_subscription(
                SystemReadiness,
                "system/readiness",
                self._on_readiness,
                SYSTEM_READINESS_QOS,
            ),
            self.create_subscription(
                ExecutionAuthorization,
                "mission/execution_authorization",
                self._on_execution,
                EXECUTION_AUTHORIZATION_QOS,
            ),
            self.create_subscription(
                VehicleCommandCandidate,
                "vehicle/command_candidate",
                self._on_candidate,
                VEHICLE_CANDIDATE_QOS,
            ),
        ]

    def _cleanup_component(self) -> None:
        for subscription in self._domain_subscriptions:
            self.destroy_subscription(subscription)
        self._domain_subscriptions = []
        if self._publisher is not None:
            self.destroy_publisher(self._publisher)
            self._publisher = None
        self._arbiter = None
        self._clear_inputs()

    def _before_activate(self) -> None:
        self._sequence = 0
        self._clear_inputs()

    def _session_changed(self, epoch: SessionEpoch | None) -> None:
        self._clear_inputs()
        if self._arbiter is not None and epoch is not None:
            self._arbiter.bind_session(epoch)

    def _clear_inputs(self) -> None:
        self._readiness = None
        self._execution = None
        self._pending_candidates.clear()

    def _capture(self, message) -> ReceivedMessage:
        return capture(
            message,
            received_ros_ns=self.ros_now_ns,
            received_steady_ns=self.steady_now_ns,
        )

    def _on_readiness(self, message: SystemReadiness) -> None:
        self._readiness = self._capture(message)

    def _on_execution(self, message: ExecutionAuthorization) -> None:
        self._execution = self._capture(message)

    def _on_candidate(self, message: VehicleCommandCandidate) -> None:
        if not self._active or self.epoch is None or self._arbiter is None:
            return
        received = self._capture(message)
        self._pending_candidates[message.metadata.context.source] = received
        try:
            candidates = tuple(
                vehicle_candidate_values(item)
                for item in self._pending_candidates.values()
            )
        except (TypeError, ValueError, OverflowError) as exc:
            # A malformed DDS sample is never allowed to escape the callback or
            # become a partially trusted command.  The next valid sample can
            # still rebuild the per-source pending set.
            self.get_logger().warning(f"candidate conversion rejected: {exc}")
            self._pending_candidates.pop(message.metadata.context.source, None)
            return
        decision = self._arbiter.select(
            candidates,
            expected_epoch=self.epoch,
            readiness_lease=readiness_lease(self._readiness),
            execution_lease=execution_lease(self._execution),
            now_ros_ns=self.ros_now_ns,
            now_steady_ns=self.steady_now_ns,
        )
        if decision.selected is None:
            return
        source_received = self._pending_candidates[decision.selected.source]
        source_message = source_received.message
        self._pending_candidates.pop(decision.selected.source, None)
        self._publish_selection(source_message, decision)

    def _publish_selection(self, source: VehicleCommandCandidate, decision) -> None:
        if self._publisher is None or not self._publisher.is_activated:
            return
        if self.epoch is None or decision.status.expires_at_steady_ns is None:
            return
        remaining_ns = decision.status.expires_at_steady_ns - self.steady_now_ns
        if remaining_ns <= 0:
            return
        self._sequence += 1
        message = SelectedVehicleCommand()
        set_context(
            message.metadata.context,
            run_id=self.epoch.run_id,
            producer_boot_id=self.producer_boot_id,
            channel_session_id=self.epoch.channel_session_id,
            sequence=self._sequence,
            source="command_arbiter",
        )
        message.metadata.command_id = uuid_to_msg(uuid.uuid4())
        message.metadata.has_mission_id = source.metadata.has_mission_id
        message.metadata.mission_id = copy.deepcopy(source.metadata.mission_id)
        message.metadata.has_task_id = source.metadata.has_task_id
        message.metadata.task_id = copy.deepcopy(source.metadata.task_id)
        message.metadata.priority_class = source.metadata.priority_class
        # Preserve the original source timestamp and valid_for.  The next gate
        # recomputes the same non-extendable lifetime from that timestamp;
        # writing the already-remaining TTL here would subtract origin age a
        # second time and reject otherwise valid commands.
        message.freshness = copy.deepcopy(source.freshness)
        message.origin_command_id = copy.deepcopy(source.metadata.command_id)
        message.target_backend_session_id = copy.deepcopy(source.target_backend_session_id)
        message.execution_authorization_id = copy.deepcopy(source.execution_authorization_id)
        message.selected_source = source.metadata.context.source
        # ``selection_reason`` is a ResultCode, not ResultStatus.  Populate it
        # through a temporary status so catalog severity/recovery stay shared.
        from dg202604_interfaces.msg import ResultStatus

        status = ResultStatus()
        set_result(
            status,
            success=True,
            domain=decision.status.domain,
            code=decision.status.code,
            detail=decision.status.detail,
        )
        message.selection_reason = status.code
        message.rejected_candidates = [
            _rejection_message(item)
            for item in decision.rejected[:16]
        ]
        fill_vehicle_command(message.command, vehicle_candidate_values(
            capture(
                source,
                received_ros_ns=self.ros_now_ns,
                received_steady_ns=self.steady_now_ns,
            )
        ).payload)
        self._publisher.publish(message)


def _rejection_message(item) -> RejectedCandidateSummary:
    message = RejectedCandidateSummary()
    message.source = item.source
    message.command_id = uuid_to_msg(getattr(item, "command_id", ZERO_UUID))
    from dg202604_interfaces.msg import ResultStatus

    status = ResultStatus()
    set_result(
        status,
        success=False,
        domain=item.domain,
        code=item.code,
        detail=item.detail,
    )
    message.reason = status.code
    return message


def main(args=None) -> None:
    rclpy.init(args=args)
    spin_node_until_shutdown(CommandArbiterNode())


if __name__ == "__main__":
    main()
