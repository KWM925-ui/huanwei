"""ROS 2-independent-of-backend watchdogs for the P1 simulated executors.

The node is a normal ROS 2 process, not a Lifecycle child of either backend.
It observes the backend-owned state stream and mirrors a separate simulated
actuator state.  If that stream stops, the mirrored actuator is latched safe
using a local steady clock.  The ``sim/executor/*`` topics are evaluator/oracle
outputs; they are intentionally not the formal ``vehicle/state`` or
``work/state`` authorities from the topic manifest.
"""

from __future__ import annotations

import copy
import uuid

import rclpy
from dg202604_interfaces.msg import (
    CleaningCommand,
    ResultStatus,
    VehicleMotionCommand,
    VehicleState,
    WorkDeviceState,
)
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_msgs.msg import Bool, UInt64

from ..core.backend import ExecutorWatchdog
from ..core.identity_clock import ZERO_UUID
from .backend_nodes import _topic_qos
from .common import (
    set_context,
    set_freshness,
    set_result,
    spin_node_until_shutdown,
    time_to_msg,
    uuid_from_msg,
    uuid_to_msg,
)


VEHICLE_TIMEOUT_NS = 150_000_000
WORK_TIMEOUT_NS = 300_000_000


class SimExecutorWatchdogs(Node):
    """Own the final simulated actuator state outside both backend processes."""

    def __init__(self) -> None:
        super().__init__("sim_executor_watchdogs")
        # These values are deliberately fixed to the reviewed P1 budget.  A
        # later measured profile may replace them through a new locked config;
        # arbitrary runtime overrides would silently weaken the safety claim.
        self.declare_parameter("vehicle_timeout_ms", 150)
        self.declare_parameter("work_timeout_ms", 300)
        if self.get_parameter("vehicle_timeout_ms").value != 150:
            raise ValueError("P1 vehicle watchdog timeout is fixed at 150 ms")
        if self.get_parameter("work_timeout_ms").value != 300:
            raise ValueError("P1 work watchdog timeout is fixed at 300 ms")

        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._producer_boot_id = uuid.uuid4()
        self._vehicle_sequence = 0
        self._work_sequence = 0
        self._vehicle_watchdog = ExecutorWatchdog(VEHICLE_TIMEOUT_NS)
        self._work_watchdog = ExecutorWatchdog(WORK_TIMEOUT_NS)
        # No actuator is enabled before the first valid backend state.  The
        # watchdog windows start with that first heartbeat; otherwise normal
        # process startup latency would look like a backend failure and latch
        # the watchdog before the backend had a chance to publish.
        self._vehicle_message: VehicleState | None = None
        self._work_message: WorkDeviceState | None = None
        self._vehicle_backend_epoch: tuple[uuid.UUID, uuid.UUID] | None = None
        self._work_backend_epoch: tuple[uuid.UUID, uuid.UUID] | None = None
        self._vehicle_source_sequence = 0
        self._work_source_sequence = 0

        oracle_qos = _topic_qos(depth=5)
        self._vehicle_oracle_publisher = self.create_publisher(
            VehicleState, "sim/executor/vehicle_state", oracle_qos
        )
        self._work_oracle_publisher = self.create_publisher(
            WorkDeviceState, "sim/executor/work_state", oracle_qos
        )
        self._vehicle_active_publisher = self.create_publisher(
            Bool, "sim/executor/vehicle_active", _topic_qos(depth=1)
        )
        self._work_enabled_publisher = self.create_publisher(
            Bool, "sim/executor/work_enabled", _topic_qos(depth=1)
        )
        self._vehicle_trip_publisher = self.create_publisher(
            UInt64, "sim/executor/vehicle_watchdog_trips", _topic_qos(depth=1)
        )
        self._work_trip_publisher = self.create_publisher(
            UInt64, "sim/executor/work_watchdog_trips", _topic_qos(depth=1)
        )
        self.create_subscription(
            VehicleState,
            "vehicle/state",
            self._on_vehicle_state,
            _topic_qos(depth=5, deadline_ms=60, lifespan_ms=50),
        )
        self.create_subscription(
            WorkDeviceState,
            "work/state",
            self._on_work_state,
            _topic_qos(depth=5),
        )
        self.create_timer(0.02, self._tick_vehicle, clock=self._steady_clock)
        self.create_timer(0.05, self._tick_work, clock=self._steady_clock)

    def _on_vehicle_state(self, message: VehicleState) -> None:
        epoch = (
            uuid_from_msg(message.backend_instance_id),
            uuid_from_msg(message.backend_session_id),
        )
        if not all(value != ZERO_UUID for value in epoch):
            return
        if self._vehicle_backend_epoch is None:
            self._vehicle_backend_epoch = epoch
        elif epoch != self._vehicle_backend_epoch:
            # A new backend instance/session is not a recovery signal.  Latch
            # the external actuator until the watchdog process is restarted or
            # an explicit future reset protocol is added.
            self._vehicle_watchdog.invalidate()
            self._vehicle_backend_epoch = epoch
            return
        if message.context.sequence <= self._vehicle_source_sequence:
            return
        self._vehicle_source_sequence = message.context.sequence
        self._vehicle_message = copy.deepcopy(message)
        self._vehicle_watchdog.feed(
            self._steady_clock.now().nanoseconds,
            active=not message.stopped and message.motion_mode != VehicleState.MODE_DISABLED,
        )

    def _on_work_state(self, message: WorkDeviceState) -> None:
        epoch = (
            uuid_from_msg(message.backend_instance_id),
            uuid_from_msg(message.backend_session_id),
        )
        if not all(value != ZERO_UUID for value in epoch):
            return
        if self._work_backend_epoch is None:
            self._work_backend_epoch = epoch
        elif epoch != self._work_backend_epoch:
            self._work_watchdog.invalidate()
            self._work_backend_epoch = epoch
            return
        if message.context.sequence <= self._work_source_sequence:
            return
        self._work_source_sequence = message.context.sequence
        self._work_message = copy.deepcopy(message)
        self._work_watchdog.feed(
            self._steady_clock.now().nanoseconds,
            active=bool(message.enabled),
        )

    def _tick_vehicle(self) -> None:
        snapshot = self._vehicle_watchdog.tick(self._steady_clock.now().nanoseconds)
        self._publish_vehicle(snapshot.active, snapshot.tripped, snapshot.trip_count)

    def _tick_work(self) -> None:
        snapshot = self._work_watchdog.tick(self._steady_clock.now().nanoseconds)
        self._publish_work(snapshot.active, snapshot.tripped, snapshot.trip_count)

    def _publish_vehicle(self, active: bool, tripped: bool, trip_count: int) -> None:
        message = copy.deepcopy(self._vehicle_message) if self._vehicle_message is not None else VehicleState()
        if tripped:
            message.speed_mps = 0.0
            message.acceleration_mps2 = 0.0
            message.front_wheel_angle_rad = 0.0
            message.gear = VehicleMotionCommand.GEAR_NEUTRAL
            message.motion_mode = VehicleState.MODE_DISABLED
            message.stopped = True
            message.drive_available = False
            message.steering_available = False
            message.brake_available = False
            message.status = ResultStatus()
            set_result(
                message.status,
                success=False,
                domain="BACKEND",
                code=5,
                detail="external vehicle watchdog latched safe",
            )
        else:
            message.stopped = not active if message.motion_mode != VehicleState.MODE_DISABLED else True
            if not active:
                message.speed_mps = 0.0
                message.acceleration_mps2 = 0.0
        self._vehicle_sequence += 1
        self._rewrite_oracle_context(message.context, self._vehicle_sequence)
        stamp_ns = self.get_clock().now().nanoseconds
        message.header.stamp = time_to_msg(stamp_ns)
        message.header.frame_id = "base_link"
        set_freshness(message.freshness, stamp_ns=stamp_ns, max_age_ms=50, valid_for_ms=100, sim_time=True)
        self._vehicle_oracle_publisher.publish(message)
        active_message = Bool()
        active_message.data = bool(active and not tripped)
        self._vehicle_active_publisher.publish(active_message)
        trip_message = UInt64()
        trip_message.data = trip_count
        self._vehicle_trip_publisher.publish(trip_message)

    def _publish_work(self, enabled: bool, tripped: bool, trip_count: int) -> None:
        message = copy.deepcopy(self._work_message) if self._work_message is not None else WorkDeviceState()
        if tripped:
            message.enabled = False
            message.mode = CleaningCommand.MODE_OFF
            message.actual_brush_intensity = 0.0
            message.actual_suction_intensity = 0.0
            message.actual_spray_intensity = 0.0
            message.health = WorkDeviceState.HEALTH_FAULT
            message.status = ResultStatus()
            set_result(
                message.status,
                success=False,
                domain="BACKEND",
                code=5,
                detail="external work watchdog latched safe",
            )
        elif not enabled:
            message.enabled = False
            message.mode = CleaningCommand.MODE_OFF
            message.actual_brush_intensity = 0.0
            message.actual_suction_intensity = 0.0
            message.actual_spray_intensity = 0.0
        self._work_sequence += 1
        self._rewrite_oracle_context(message.context, self._work_sequence)
        stamp_ns = self.get_clock().now().nanoseconds
        message.header.stamp = time_to_msg(stamp_ns)
        message.header.frame_id = "base_link"
        set_freshness(message.freshness, stamp_ns=stamp_ns, max_age_ms=100, valid_for_ms=300, sim_time=True)
        self._work_oracle_publisher.publish(message)
        enabled_message = Bool()
        enabled_message.data = bool(enabled and not tripped)
        self._work_enabled_publisher.publish(enabled_message)
        trip_message = UInt64()
        trip_message.data = trip_count
        self._work_trip_publisher.publish(trip_message)

    def _rewrite_oracle_context(self, context, sequence: int) -> None:
        # Preserve the backend's run/channel correlation while making the
        # oracle publisher identity distinct from the backend process.
        run_id = uuid_from_msg(context.run_id)
        channel_session_id = uuid_from_msg(context.channel_session_id)
        set_context(
            context,
            run_id=run_id,
            producer_boot_id=self._producer_boot_id,
            channel_session_id=channel_session_id,
            sequence=sequence,
            source=self.get_name(),
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    spin_node_until_shutdown(SimExecutorWatchdogs())


if __name__ == "__main__":
    main()
