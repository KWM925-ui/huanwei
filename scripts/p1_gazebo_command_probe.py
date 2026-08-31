#!/usr/bin/env python3
"""Exercise the P1 Gazebo vehicle command path with real ROS 2 messages.

This probe deliberately publishes only ``AuthorizedVehicleCommand``.  It does
not publish ``vehicle/gazebo/cmd_vel`` itself, so a passing result demonstrates
that the backend remains the actuator authority rather than merely echoing a
test command.
"""

from __future__ import annotations

import sys
import time
import uuid

import rclpy
from dg202604_interfaces.msg import (
    AuthorizedVehicleCommand,
    MotionLimits,
    TransportSessionState,
    VehicleCommandAck,
    VehicleMotionCommand,
    VehicleState,
)
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock as RosClock
from rclpy.duration import Duration as RclpyDuration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy

from dg202604_runtime.nodes.common import (
    clock_qos,
    set_context,
    set_freshness,
    set_result,
    uuid_from_msg,
    uuid_to_msg,
)


COMMAND_QOS = QoSProfile(
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.VOLATILE,
    deadline=RclpyDuration(nanoseconds=40_000_000),
    lifespan=RclpyDuration(nanoseconds=50_000_000),
)
OBSERVE_QOS = QoSProfile(
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=20,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.VOLATILE,
)


def _id(value: int) -> uuid.UUID:
    return uuid.UUID(int=value)


def _stamp_ns(message) -> int:
    return int(message.sec) * 1_000_000_000 + int(message.nanosec)


class GazeboCommandProbe(Node):
    """Collect the command, actuator, odometry, ACK, and expiry evidence."""

    def __init__(self) -> None:
        # Commands must be stamped in Gazebo's ROS time domain, exactly like
        # the backend.  A system-time probe would create a false freshness
        # failure even though the transport itself is healthy.
        super().__init__(
            "p1_gazebo_command_probe",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.session: TransportSessionState | None = None
        self.state: VehicleState | None = None
        self.acks: list[VehicleCommandAck] = []
        self.cmd_vel: list[Twist] = []
        self.odometry: list[Odometry] = []
        self.sim_time_ns = 0
        self.publisher = self.create_publisher(
            AuthorizedVehicleCommand, "/vehicle/command_authorized", COMMAND_QOS
        )
        self.create_subscription(
            TransportSessionState, "/transport/session_state", self._on_session, OBSERVE_QOS
        )
        self.create_subscription(VehicleState, "/vehicle/state", self._on_state, OBSERVE_QOS)
        self.create_subscription(VehicleCommandAck, "/vehicle/command_ack", self._on_ack, OBSERVE_QOS)
        self.create_subscription(Twist, "/vehicle/gazebo/cmd_vel", self._on_cmd_vel, OBSERVE_QOS)
        self.create_subscription(Odometry, "/sensors/wheel/odometry", self._on_odometry, OBSERVE_QOS)
        # Gazebo publishes /clock best-effort. Reuse the runtime's frozen
        # clock QoS instead of the reliable state-stream profile; otherwise
        # the probe can miss simulated time and manufacture stale commands.
        self.create_subscription(RosClock, "/clock", self._on_clock, clock_qos())

    def _on_session(self, message: TransportSessionState) -> None:
        self.session = message

    def _on_state(self, message: VehicleState) -> None:
        self.state = message

    def _on_ack(self, message: VehicleCommandAck) -> None:
        self.acks.append(message)
        self.acks = self.acks[-64:]

    def _on_cmd_vel(self, message: Twist) -> None:
        self.cmd_vel.append(message)
        self.cmd_vel = self.cmd_vel[-64:]

    def _on_odometry(self, message: Odometry) -> None:
        self.odometry.append(message)
        self.odometry = self.odometry[-64:]

    def _on_clock(self, message: RosClock) -> None:
        self.sim_time_ns = _stamp_ns(message.clock)

    def spin_until(self, predicate, timeout_s: float) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            if predicate():
                return True
        return False


def _command(
    node: GazeboCommandProbe,
    *,
    command_id: uuid.UUID,
    backend_session_id: uuid.UUID,
    sequence: int,
    speed: float,
    steer: float,
    stop: bool = False,
) -> AuthorizedVehicleCommand:
    assert node.session is not None
    message = AuthorizedVehicleCommand()
    producer = _id(0xD6202601)
    set_context(
        message.metadata.context,
        run_id=uuid_from_msg(node.session.context.run_id),
        producer_boot_id=producer,
        channel_session_id=uuid_from_msg(node.session.context.channel_session_id),
        sequence=sequence,
        source="safety_gate",
    )
    message.metadata.command_id = uuid_to_msg(command_id)
    # All candidates are stamped by the same Gazebo /clock authority.  Use
    # the newest observation so executor scheduling cannot leave this probe's
    # local clock cache more than one state period behind the backend clock.
    stamp_candidates = [node.get_clock().now().nanoseconds, node.sim_time_ns]
    if node.state is not None:
        stamp_candidates.append(_stamp_ns(node.state.header.stamp))
    if node.odometry:
        stamp_candidates.append(_stamp_ns(node.odometry[-1].header.stamp))
    stamp_ns = max(1, *stamp_candidates)
    set_freshness(message.freshness, stamp_ns=stamp_ns, max_age_ms=120, valid_for_ms=100, sim_time=True)
    message.origin_command_id = uuid_to_msg(command_id)
    message.target_backend_session_id = uuid_to_msg(backend_session_id)
    message.execution_authorization_id = uuid_to_msg(_id(0x301))
    message.safety_permit_id = uuid_to_msg(_id(0x302))
    message.readiness_lease_id = uuid_to_msg(_id(0x303))
    if stop:
        message.command.valid_fields = (
            VehicleMotionCommand.VALID_LONGITUDINAL_MODE
            | VehicleMotionCommand.VALID_STOP_MODE
            | VehicleMotionCommand.VALID_GEAR
        )
        message.command.longitudinal_mode = VehicleMotionCommand.LONGITUDINAL_STOP
        message.command.stop_mode = VehicleMotionCommand.STOP_HOLD
        message.command.gear = VehicleMotionCommand.GEAR_NEUTRAL
    else:
        message.command.valid_fields = (
            VehicleMotionCommand.VALID_LONGITUDINAL_MODE
            | VehicleMotionCommand.VALID_TARGET_SPEED
            | VehicleMotionCommand.VALID_FRONT_WHEEL_ANGLE
            | VehicleMotionCommand.VALID_FRONT_WHEEL_ANGLE_RATE_LIMIT
            | VehicleMotionCommand.VALID_GEAR
        )
        message.command.longitudinal_mode = VehicleMotionCommand.LONGITUDINAL_SPEED
        message.command.target_speed_mps = speed
        message.command.front_wheel_angle_rad = steer
        message.command.front_wheel_angle_rate_limit_radps = 1.0
        message.command.gear = VehicleMotionCommand.GEAR_DRIVE
    message.applied_limits = MotionLimits(
        valid_fields=(
            MotionLimits.VALID_MAX_FORWARD_SPEED
            | MotionLimits.VALID_MAX_REVERSE_SPEED
            | MotionLimits.VALID_MAX_ACCELERATION
            | MotionLimits.VALID_MAX_DECELERATION
            | MotionLimits.VALID_MAX_FRONT_WHEEL_ANGLE
            | MotionLimits.VALID_MAX_FRONT_WHEEL_ANGLE_RATE
        ),
        max_forward_speed_mps=1.0,
        max_reverse_speed_mps=0.5,
        max_acceleration_mps2=0.8,
        max_deceleration_mps2=1.5,
        max_front_wheel_angle_rad=0.65,
        max_front_wheel_angle_rate_radps=1.0,
    )
    set_result(
        message.authorization_status,
        success=True,
        domain="COMMON",
        code=0,
        detail="P1 Gazebo command probe authorization fixture",
    )
    return message


def _has_ack(node: GazeboCommandProbe, command_id: uuid.UUID, status: int) -> bool:
    return any(
        uuid_from_msg(item.command_id) == command_id and item.ack_status == status
        for item in node.acks
    )


def _publish_until_applied(
    node: GazeboCommandProbe,
    *,
    command_id: uuid.UUID,
    backend_session: uuid.UUID,
    sequence: int,
    speed: float,
    steer: float,
    stop: bool = False,
) -> None:
    """Publish fresh copies briefly so DDS scheduling cannot fake expiry."""
    deadline = time.monotonic() + 0.08
    while time.monotonic() < deadline and not _has_ack(node, command_id, VehicleCommandAck.APPLIED):
        node.publisher.publish(
            _command(
                node,
                command_id=command_id,
                backend_session_id=backend_session,
                sequence=sequence,
                speed=speed,
                steer=steer,
                stop=stop,
            )
        )
        node.spin_until(lambda: _has_ack(node, command_id, VehicleCommandAck.APPLIED), 0.008)


def _publish_until_rejected(
    node: GazeboCommandProbe,
    *,
    command_id: uuid.UUID,
    backend_session: uuid.UUID,
    sequence: int,
) -> None:
    """Repeat a deliberately invalid-session command until its ACK is observed.

    The command is rejected before replay/sequence checks, so repeating it is
    semantically harmless.  The short retry window covers DDS discovery and
    executor scheduling without weakening the backend's session boundary.
    """
    deadline = time.monotonic() + 0.30
    while time.monotonic() < deadline and not _has_ack(
        node, command_id, VehicleCommandAck.REJECTED
    ):
        node.publisher.publish(
            _command(
                node,
                command_id=command_id,
                backend_session_id=backend_session,
                sequence=sequence,
                speed=0.35,
                steer=0.08,
            )
        )
        node.spin_until(lambda: _has_ack(node, command_id, VehicleCommandAck.REJECTED), 0.008)


def main() -> int:
    rclpy.init()
    node = GazeboCommandProbe()
    try:
        if not node.spin_until(
            lambda: node.session is not None
            and node.session.state == TransportSessionState.READY
            and node.state is not None
            and not node.state.faults,
            20.0,
        ):
            print("p1_gazebo_command_probe=FAIL startup_contract")
            return 10
        assert node.state is not None
        backend_session = uuid_from_msg(node.state.backend_session_id)
        if backend_session.int == 0:
            print("p1_gazebo_command_probe=FAIL backend_session_missing")
            return 11
        if not node.spin_until(lambda: bool(node.odometry), 8.0):
            print("p1_gazebo_command_probe=FAIL wheel_odometry_missing")
            return 12

        # A wrong session is rejected before any actuator output is changed.
        wrong_id = _id(0x7101)
        _publish_until_rejected(
            node,
            command_id=wrong_id,
            backend_session=_id(0x7102),
            sequence=1,
        )

        # Refresh a valid speed command at 20 Hz so Gazebo has time to move.
        # Do not sleep between publishes: with use_sim_time enabled, rclpy's
        # ROS clock is advanced by executor spins. Sleeping here would leave
        # the next command stamped with an old simulation timestamp and make
        # a healthy command look expired at the backend admission boundary.
        start_x = node.odometry[-1].pose.pose.position.x
        applied_ids: list[uuid.UUID] = []
        for sequence in range(2, 8):
            command_id = _id(0x7200 + sequence)
            applied_ids.append(command_id)
            _publish_until_applied(
                node,
                command_id=command_id,
                backend_session=backend_session,
                sequence=sequence,
                speed=0.35,
                steer=0.08,
            )
        applied_count = sum(_has_ack(node, item, VehicleCommandAck.APPLIED) for item in applied_ids)
        if applied_count < 3:
            for item in node.acks:
                if uuid_from_msg(item.command_id) in applied_ids:
                    print(
                        "authorized_ack="
                        f"id:{uuid_from_msg(item.command_id)},status:{item.ack_status},"
                        f"domain:{item.status.code.domain},code:{item.status.code.code},"
                        f"detail:{item.status.detail}"
                    )
            print("p1_gazebo_command_probe=FAIL authorized_command_not_applied")
            return 14
        # Check the deliberately wrong-session command after the valid stream
        # has been admitted.  Delaying this observation keeps the probe from
        # spending 300 ms of Gazebo time before the first fresh command.
        if not node.spin_until(lambda: _has_ack(node, wrong_id, VehicleCommandAck.REJECTED), 0.30):
            print("p1_gazebo_command_probe=FAIL wrong_session_not_rejected")
            return 13
        if not node.spin_until(
            lambda: any(abs(item.linear.x - 0.35) < 0.03 and abs(item.angular.z - 0.08) < 0.03 for item in node.cmd_vel),
            2.0,
        ):
            print("p1_gazebo_command_probe=FAIL gazebo_cmd_vel_not_driven_by_backend")
            return 15
        if not node.spin_until(lambda: node.odometry[-1].pose.pose.position.x > start_x + 0.005, 3.0):
            end_x = node.odometry[-1].pose.pose.position.x
            max_x = max(item.pose.pose.position.x for item in node.odometry)
            max_speed = max(abs(item.twist.twist.linear.x) for item in node.odometry)
            latest_cmd = node.cmd_vel[-1] if node.cmd_vel else Twist()
            print(
                "vehicle_motion_diagnostic="
                f"start_x:{start_x:.6f},end_x:{end_x:.6f},max_x:{max_x:.6f},"
                f"max_wheel_speed:{max_speed:.6f},"
                f"last_cmd_linear:{latest_cmd.linear.x:.6f},"
                f"last_cmd_steer:{latest_cmd.angular.z:.6f}"
            )
            print("p1_gazebo_command_probe=FAIL vehicle_did_not_advance")
            return 16

        stop_id = _id(0x7301)
        _publish_until_applied(
            node,
            command_id=stop_id,
            backend_session=backend_session,
            sequence=14,
            speed=0.0,
            steer=0.0,
            stop=True,
        )
        if not node.spin_until(lambda: _has_ack(node, stop_id, VehicleCommandAck.APPLIED), 2.0):
            for item in node.acks:
                if uuid_from_msg(item.command_id) == stop_id:
                    print(
                        "stop_ack="
                        f"status:{item.ack_status},domain:{item.status.code.domain},"
                        f"code:{item.status.code.code},detail:{item.status.detail}"
                    )
            print("p1_gazebo_command_probe=FAIL_stop_not_applied")
            return 17
        if not node.spin_until(lambda: any(abs(item.linear.x) < 0.01 and abs(item.angular.z) < 0.01 for item in node.cmd_vel[-10:]), 2.0):
            print("p1_gazebo_command_probe=FAIL_stop_zero_not_sent")
            return 18

        expiry_id = _id(0x7401)
        _publish_until_applied(
            node,
            command_id=expiry_id,
            backend_session=backend_session,
            sequence=15,
            speed=0.2,
            steer=0.0,
        )
        if not node.spin_until(lambda: _has_ack(node, expiry_id, VehicleCommandAck.APPLIED), 2.0):
            for item in node.acks:
                if uuid_from_msg(item.command_id) == expiry_id:
                    print(
                        "expiry_fixture_ack="
                        f"status:{item.ack_status},domain:{item.status.code.domain},"
                        f"code:{item.status.code.code},detail:{item.status.detail}"
                    )
            print("p1_gazebo_command_probe=FAIL_expiry_fixture_not_applied")
            return 19
        if not node.spin_until(lambda: _has_ack(node, expiry_id, VehicleCommandAck.EXPIRED), 2.0):
            print("p1_gazebo_command_probe=FAIL_expiry_ack_missing")
            return 20
        if not node.spin_until(lambda: any(abs(item.linear.x) < 0.01 and abs(item.angular.z) < 0.01 for item in node.cmd_vel[-10:]), 2.0):
            print("p1_gazebo_command_probe=FAIL_expiry_zero_not_continuous")
            return 21
        # Keep the final evidence check in this same ROS 2 node.  A separate
        # `ros2 topic echo` process can miss a short-lived lifecycle topic due
        # to discovery timing even though the subscriptions above already
        # observed the valid state and odometry streams.
        if not node.spin_until(
            lambda: node.state is not None
            and node.state.odometry_source == "gazebo_wheel_odometry"
            and not node.state.faults,
            1.0,
        ):
            source = node.state.odometry_source if node.state is not None else "missing"
            fault_ids = [item.fault_id for item in node.state.faults] if node.state is not None else []
            print(f"p1_gazebo_command_probe=FAIL final_state_evidence source={source} faults={fault_ids}")
            return 22

        print("p1_gazebo_command_probe=PASS")
        print("wrong_backend_session_rejected=True")
        print("authorized_command_ack_applied=True")
        print("backend_cmd_vel_forward_and_steering=True")
        print("wheel_odometry_vehicle_advance=True")
        print("explicit_stop_zero_command=True")
        print("ttl_expiry_ack_and_zero_command=True")
        print("vehicle_state_source=gazebo_wheel_odometry")
        print("backend_faults_at_end=0")
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
