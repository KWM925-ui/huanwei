"""Start only the P1-01 infrastructure nodes.

P1-01 validates session identity, simulated-clock health, lifecycle
coordination, and fail-closed readiness. It intentionally does not start
vehicle/work backends or their watchdog, because those belong to P1-02 and
would make the infrastructure restart test depend on later-stage processes.
"""

from launch import LaunchDescription
from launch_ros.actions import LifecycleNode, Node


def generate_launch_description():
    # All three nodes share simulated time. This file starts processes only;
    # system_manager remains the sole lifecycle transition owner.
    common = [{"use_sim_time": True}]
    manager_only = [{"use_sim_time": True, "enable_backends": False}]
    return LaunchDescription(
        [
            # session_manager is the only run/channel-session authority.
            LifecycleNode(
                package="dg202604_runtime",
                executable="session_manager",
                name="session_manager",
                namespace="",
                parameters=common,
                output="screen",
            ),
            # clock_monitor validates /clock and publishes the health lease.
            LifecycleNode(
                package="dg202604_runtime",
                executable="clock_monitor",
                name="clock_monitor",
                namespace="",
                parameters=common,
                output="screen",
            ),
            # system_manager coordinates lifecycle and keeps readiness denied
            # until later backend and safety evidence exists.
            Node(
                package="dg202604_runtime",
                executable="system_manager",
                name="system_manager",
                namespace="",
                parameters=manager_only,
                output="screen",
            ),
        ]
    )
