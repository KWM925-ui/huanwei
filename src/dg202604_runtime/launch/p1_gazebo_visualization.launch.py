"""Start the P1 Gazebo scene with a desktop view and Foxglove observation.

The existing ``p1_gazebo_sil.launch.py`` remains the headless regression entry
point.  This file only adds the two observation surfaces needed by a human:
Gazebo's native SDF renderer and a localhost Foxglove bridge.  Foxglove does
not publish vehicle commands or invoke ROS services in this profile.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Compose the reusable SIL stack and its read-only visual observers."""

    share = Path(get_package_share_directory("dg202604_runtime"))
    sil_launch = share / "launch" / "p1_gazebo_sil.launch.py"
    visual_urdf = (
        share
        / "simulation/p1_ackermann/visualization"
        / "dg202604_ackermann.visual.urdf"
    )

    gazebo_gui = LaunchConfiguration("enable_gazebo_gui")
    gazebo_engine = LaunchConfiguration("gazebo_engine")
    classic_engine = LaunchConfigurationEquals("gazebo_engine", "classic")
    foxglove_enabled = LaunchConfiguration("enable_foxglove")
    foxglove_address = LaunchConfiguration("foxglove_address")
    foxglove_port = LaunchConfiguration("foxglove_port")

    # Pass the normal SIL arguments through unchanged.  This keeps one source
    # of truth for lifecycle, session, safety and backend composition.
    sil_arguments = {
        "enable_navigation_test_fixture": LaunchConfiguration(
            "enable_navigation_test_fixture"
        ),
        "readiness_fixture_topic": LaunchConfiguration("readiness_fixture_topic"),
        "physical_estop_known": LaunchConfiguration("physical_estop_known"),
        "enable_mission_supervisor": LaunchConfiguration("enable_mission_supervisor"),
        "gazebo_start_paused": LaunchConfiguration("gazebo_start_paused"),
        "clock_startup_grace_s": LaunchConfiguration("clock_startup_grace_s"),
        "gazebo_engine": gazebo_engine,
        "enable_gazebo_gui": gazebo_gui,
    }

    # The bridge advertises only observation capabilities.  In particular,
    # omitting ``clientPublish`` and ``services`` prevents a Foxglove client
    # from becoming a second command or service authority.  Parameters are
    # limited to the future robot-description name so a visualizer cannot
    # mutate runtime safety/backend parameters through this profile.
    foxglove_parameters = {
        "address": foxglove_address,
        "port": ParameterValue(foxglove_port, value_type=int),
        "use_sim_time": True,
        "topic_whitelist": [".*"],
        # Humble launch rejects an empty sequence; this regex matches no
        # service name while preserving the explicit deny-by-default policy.
        "service_whitelist": [r"a^"],
        "param_whitelist": [r"^/robot_state_publisher/robot_description$"],
        # The client-publish capability is absent as well.  Keep a non-empty
        # no-match list for launch's parameter type normalizer.
        "client_topic_whitelist": [r"a^"],
        "capabilities": [
            "parameters",
            "parametersSubscribe",
            "connectionGraph",
            "assets",
        ],
        "include_hidden": False,
        "remote_access": False,
        "sysinfo": True,
    }

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "gazebo_engine",
                default_value="sim",
                description="可视化默认使用 Gazebo Sim/Fortress；可改为 classic 回退",
            ),
            DeclareLaunchArgument(
                "enable_gazebo_gui",
                default_value="true",
                description="启动 Gazebo 桌面渲染窗口",
            ),
            DeclareLaunchArgument(
                "enable_foxglove",
                default_value="true",
                description="启动只读 Foxglove WebSocket bridge",
            ),
            DeclareLaunchArgument(
                "foxglove_address",
                default_value="127.0.0.1",
                description="Foxglove bridge 监听地址，仅允许本机连接",
            ),
            DeclareLaunchArgument(
                "foxglove_port",
                default_value="8765",
                description="Foxglove bridge WebSocket 端口",
            ),
            DeclareLaunchArgument(
                "enable_navigation_test_fixture",
                default_value="false",
                description="仅为隔离导航联调启动 synthetic 输入夹具",
            ),
            DeclareLaunchArgument(
                "readiness_fixture_topic",
                default_value="",
                description="system_manager 接收隔离夹具 readiness 的输入 topic",
            ),
            DeclareLaunchArgument(
                "physical_estop_known",
                default_value="false",
                description="P1 测试专用：是否已知物理急停状态",
            ),
            DeclareLaunchArgument(
                "enable_mission_supervisor",
                default_value="true",
                description="是否启动正式 mission_supervisor 权威节点",
            ),
            DeclareLaunchArgument(
                "gazebo_start_paused",
                default_value="false",
                description="是否先暂停 Gazebo",
            ),
            DeclareLaunchArgument(
                "clock_startup_grace_s",
                default_value="5.0",
                description="仿真时钟启动宽限",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(sil_launch)),
                launch_arguments=sil_arguments.items(),
            ),
            # This publisher owns only fixed visualization frames below
            # base_link.  The business TF authorities remain map->odom and
            # odom->base_link; the URDF cannot command or move the vehicle.
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                parameters=[
                    {
                        "use_sim_time": True,
                        "robot_description": ParameterValue(
                            visual_urdf.read_text(encoding="utf-8"),
                            value_type=str,
                        ),
                    }
                ],
                output="screen",
            ),
            # Wait briefly for gzserver to create its transport endpoint.  The
            # delay is only for the GUI process and has no effect on SIL time
            # or on any lifecycle/safety transition.
            TimerAction(
                period=2.0,
                condition=classic_engine,
                actions=[
                    ExecuteProcess(
                        cmd=["gzclient", "--verbose"],
                        condition=IfCondition(gazebo_gui),
                        additional_env={"LIBGL_ALWAYS_SOFTWARE": "1"},
                        output="screen",
                    )
                ],
            ),
            Node(
                package="foxglove_bridge",
                executable="foxglove_bridge",
                name="foxglove_bridge",
                parameters=[foxglove_parameters],
                condition=IfCondition(foxglove_enabled),
                output="screen",
            ),
        ]
    )
