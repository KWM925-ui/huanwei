"""Independent P1 Ackermann motion oracle.

The oracle observes three streams only: Gazebo truth for scoring, wheel odometry
for the business estimate, and the adapter Twist command for context. It never
publishes a command, TF, readiness, or mission state. Its output is diagnostic
evidence and must not be consumed by runtime control nodes.
"""

from __future__ import annotations

import json
import math
import os
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


def _yaw(orientation) -> float:
    siny = 2.0 * (orientation.w * orientation.z + orientation.x * orientation.y)
    cosy = 1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z)
    return math.atan2(siny, cosy)


def _stamp_ns(message: Odometry) -> int:
    return int(message.header.stamp.sec) * 1_000_000_000 + int(message.header.stamp.nanosec)


class KinematicOracle(Node):
    """Compare wheel odometry with Gazebo truth without entering the control graph."""

    def __init__(self) -> None:
        super().__init__("kinematic_oracle")
        self.declare_parameter(
            "output_path", "/tmp/dg202604_kinematic_oracle.json"
        )
        self.declare_parameter("sample_period_s", 0.1)
        self.declare_parameter("max_position_error_m", 0.25)
        self._output_path = Path(str(self.get_parameter("output_path").value))
        self._max_position_error_m = float(
            self.get_parameter("max_position_error_m").value
        )
        self._truth: Odometry | None = None
        self._wheel: Odometry | None = None
        self._command: Twist | None = None
        self._samples: list[dict[str, float | int]] = []
        self.create_subscription(
            Odometry,
            "/vehicle/gazebo/truth/odometry",
            self._on_truth,
            10,
        )
        self.create_subscription(
            Odometry,
            "/sensors/wheel/odometry",
            self._on_wheel,
            10,
        )
        self.create_subscription(
            Twist,
            "/vehicle/gazebo/cmd_vel",
            self._on_command,
            10,
        )
        self._timer = self.create_timer(
            float(self.get_parameter("sample_period_s").value), self._sample
        )
        self._write_result("RUNNING", "waiting for truth and wheel odometry")

    def _on_truth(self, message: Odometry) -> None:
        self._truth = message

    def _on_wheel(self, message: Odometry) -> None:
        self._wheel = message

    def _on_command(self, message: Twist) -> None:
        self._command = message

    def _sample(self) -> None:
        if self._truth is None or self._wheel is None:
            self._write_result("WAITING", "truth_or_wheel_odometry_missing")
            return
        truth_stamp = _stamp_ns(self._truth)
        wheel_stamp = _stamp_ns(self._wheel)
        if truth_stamp <= 0 or wheel_stamp <= 0:
            self._write_result("INVALID", "source_stamp_missing")
            return
        dx = self._truth.pose.pose.position.x - self._wheel.pose.pose.position.x
        dy = self._truth.pose.pose.position.y - self._wheel.pose.pose.position.y
        error = math.hypot(dx, dy)
        self._samples.append(
            {
                "truth_stamp_ns": truth_stamp,
                "wheel_stamp_ns": wheel_stamp,
                "position_error_m": error,
                "command_speed_mps": float(self._command.linear.x)
                if self._command is not None
                else 0.0,
                "command_steering_rad": float(self._command.angular.z)
                if self._command is not None
                else 0.0,
            }
        )
        self._samples = self._samples[-300:]
        max_error = max(item["position_error_m"] for item in self._samples)
        status = "PASS" if max_error <= self._max_position_error_m else "FAIL"
        self._write_result(status, "wheel_odometry_matches_gazebo_truth" if status == "PASS" else "wheel_odometry_error_exceeded_limit")

    def _write_result(self, status: str, detail: str) -> None:
        self._output_path.parent.mkdir(parents=True, exist_ok=True)
        max_error = max((item["position_error_m"] for item in self._samples), default=None)
        payload = {
            "schema_version": "1.0.0",
            "oracle": "kinematic_oracle",
            "status": status,
            "detail": detail,
            "truth_topic": "/vehicle/gazebo/truth/odometry",
            "business_odometry_topic": "/sensors/wheel/odometry",
            "command_context_topic": "/vehicle/gazebo/cmd_vel",
            "publishes_control": False,
            "publishes_tf": False,
            "publishes_readiness": False,
            "sample_count": len(self._samples),
            "max_position_error_m": max_error,
            "samples": self._samples,
            "updated_wall_time_ns": time.time_ns(),
        }
        temporary = self._output_path.with_suffix(self._output_path.suffix + ".tmp")
        temporary.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        os.replace(temporary, self._output_path)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = KinematicOracle()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node._write_result("CLOSED", "oracle_process_stopped")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
