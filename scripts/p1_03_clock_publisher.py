#!/usr/bin/env python3
"""Publish a deterministic simulated clock for the P1-03 runtime probe.

The real P1 launch receives ``/clock`` from Gazebo.  This tiny fixture only
provides the minimum monotonically advancing ROS time needed to exercise the
Lifecycle/safety chain without claiming Gazebo dynamics or sensor truth.
"""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock


class FixtureClock(Node):
    """Advance simulated time at 20 Hz from a wall-clock timer."""

    def __init__(self) -> None:
        super().__init__("p1_03_fixture_clock")
        self._stamp_ns = 1_000_000_000
        self._publisher = self.create_publisher(Clock, "/clock", 10)
        self._timer = self.create_timer(0.05, self._publish)

    def _publish(self) -> None:
        message = Clock()
        message.clock.sec = self._stamp_ns // 1_000_000_000
        message.clock.nanosec = self._stamp_ns % 1_000_000_000
        self._publisher.publish(message)
        self._stamp_ns += 50_000_000


def main() -> None:
    rclpy.init()
    node = FixtureClock()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
