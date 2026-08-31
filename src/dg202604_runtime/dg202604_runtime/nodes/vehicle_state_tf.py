"""P1 vehicle-state TF boundaries.

state_estimator_pc converts wheel odometry into odom -> base_link and never
reads Gazebo world pose. localization_boundary_pc publishes a provisional
map -> odom identity boundary until a real localization source is selected.
Neither node commands the vehicle or owns mission state.
"""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

from .common import spin_node_until_shutdown


class StateEstimatorPc(Node):
    """Publish odom -> base_link from wheel odometry only."""

    def __init__(self) -> None:
        super().__init__("state_estimator_pc")
        self._broadcaster = TransformBroadcaster(self)
        self._subscription = self.create_subscription(
            Odometry, "/sensors/wheel/odometry", self._on_odometry, 10
        )

    def _on_odometry(self, message: Odometry) -> None:
        """Forward measured pose as the sole odom-frame authority."""
        transform = TransformStamped()
        transform.header.stamp = message.header.stamp
        transform.header.frame_id = "odom"
        transform.child_frame_id = "base_link"
        transform.transform.translation.x = message.pose.pose.position.x
        transform.transform.translation.y = message.pose.pose.position.y
        transform.transform.translation.z = message.pose.pose.position.z
        transform.transform.rotation = message.pose.pose.orientation
        self._broadcaster.sendTransform(transform)


class LocalizationBoundaryPc(Node):
    """Publish the provisional map -> odom localization boundary.

    P1 has no localization algorithm yet. Identity keeps the TF tree connected
    while making this unresolved contract explicit. Replace this node when a
    real map/localization source is selected.
    """

    def __init__(self) -> None:
        super().__init__("localization_boundary_pc")
        self._broadcaster = TransformBroadcaster(self)
        self._timer = self.create_timer(0.1, self._publish_identity)

    def _publish_identity(self) -> None:
        """Publish identity only; no Gazebo pose or hidden global input."""
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = "map"
        transform.child_frame_id = "odom"
        transform.transform.rotation.w = 1.0
        self._broadcaster.sendTransform(transform)


def main_state_estimator(args=None) -> None:
    rclpy.init(args=args)
    spin_node_until_shutdown(StateEstimatorPc())


def main_localization_boundary(args=None) -> None:
    rclpy.init(args=args)
    spin_node_until_shutdown(LocalizationBoundaryPc())
