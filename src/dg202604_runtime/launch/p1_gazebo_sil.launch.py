"""Launch the first real Gazebo-SIL vehicle loop.

This file only composes processes. system_manager remains the lifecycle
coordinator; Gazebo owns simulated time, dynamics and raw joint states; and
sim_vehicle_backend remains the sole consumer of authorized vehicle commands.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, OpaqueFunction
from launch.conditions import IfCondition, LaunchConfigurationEquals, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.parameter_descriptions import ParameterValue


def _gazebo_sim_process(context, world: Path):
    """Create the one Fortress process after launch arguments are resolved.

    Using an opaque action keeps the engine, GUI and paused flags in one place
    and avoids four near-identical process definitions.  An invalid engine is
    rejected before the runtime nodes can present a misleading partial-ready
    state.
    """

    engine = LaunchConfiguration("gazebo_engine").perform(context).strip().lower()
    if engine == "classic":
        return []
    if engine != "sim":
        raise RuntimeError("gazebo_engine must be 'classic' or 'sim'")
    gui = LaunchConfiguration("enable_gazebo_gui").perform(context).strip().lower()
    paused = LaunchConfiguration("gazebo_start_paused").perform(context).strip().lower()
    if gui not in {"true", "false"} or paused not in {"true", "false"}:
        raise RuntimeError("enable_gazebo_gui and gazebo_start_paused must be boolean")
    command = ["ign", "gazebo", "-v", "2"]
    if gui != "true":
        command.append("-s")
    if paused != "true":
        command.append("-r")
    command.append(str(world))
    return [
        ExecuteProcess(
            cmd=command,
            additional_env={
                "LIBGL_ALWAYS_SOFTWARE": "1",
                "GZ_SIM_RESOURCE_PATH": str(world.parent),
                "IGN_GAZEBO_RESOURCE_PATH": str(world.parent),
            },
            output="screen",
        )
    ]


def generate_launch_description():
    share = Path(get_package_share_directory("dg202604_runtime"))
    world = share / "simulation/p1_ackermann/worlds/p1_ackermann.world"
    fortress_world = share / "simulation/p1_ackermann/worlds/p1_ackermann_fortress.sdf"
    model_path = share / "simulation/p1_ackermann/models"
    gazebo_ros_params = share / "simulation/p1_ackermann/gazebo_ros_init.yaml"
    common = [{"use_sim_time": True}]
    gazebo_engine = LaunchConfiguration("gazebo_engine")
    classic_condition = LaunchConfigurationEquals("gazebo_engine", "classic")
    sim_condition = LaunchConfigurationEquals("gazebo_engine", "sim")
    fixture_enabled = LaunchConfiguration("enable_navigation_test_fixture")
    readiness_fixture_topic = LaunchConfiguration("readiness_fixture_topic")
    physical_estop_known = LaunchConfiguration("physical_estop_known")
    enable_mission_supervisor = LaunchConfiguration("enable_mission_supervisor")
    enable_work_safety_interlock = LaunchConfiguration("enable_work_safety_interlock")
    enable_plan_store = LaunchConfiguration("enable_plan_store")
    enable_task_executor = LaunchConfiguration("enable_task_executor")
    enable_kinematic_oracle = LaunchConfiguration("enable_kinematic_oracle")
    gazebo_start_paused = LaunchConfiguration("gazebo_start_paused")
    clock_startup_grace_s = LaunchConfiguration("clock_startup_grace_s")
    vehicle = [
        {
            "use_sim_time": True,
            "gazebo_io_enabled": True,
            "gazebo_engine": gazebo_engine,
            # 只有 smoke 显式声明 Gazebo paused 时，backend 才将轮速源
            # 启动宽限从第一个推进的仿真时钟开始计算。
            "gazebo_start_paused": ParameterValue(
                gazebo_start_paused,
                value_type=bool,
            ),
            # Allow the Gazebo world/plugin to finish loading before the
            # backend's missing-joint-state watchdog becomes authoritative.
            "gazebo_joint_state_startup_grace_s": 10.0,
        }
    ]

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "gazebo_engine",
                default_value="classic",
                description="Gazebo 后端：classic 保留回归基线，sim 使用 Gazebo Sim/Fortress",
            ),
            DeclareLaunchArgument(
                "enable_gazebo_gui",
                default_value="false",
                description="Gazebo Sim 是否启动桌面渲染；Classic GUI 由可视化入口单独启动",
            ),
            DeclareLaunchArgument(
                "enable_navigation_test_fixture", default_value="false",
                description="仅为隔离导航 SIL 烟测启动 synthetic 输入夹具",
            ),
            DeclareLaunchArgument(
                "readiness_fixture_topic", default_value="",
                description="system_manager 接收隔离夹具 readiness 的输入 topic",
            ),
            DeclareLaunchArgument(
                "physical_estop_known", default_value="false",
                description="P1 测试专用：是否已知物理急停状态",
            ),
            DeclareLaunchArgument(
                "enable_mission_supervisor", default_value="true",
                description="是否启动正式 mission_supervisor 权威节点",
            ),
            DeclareLaunchArgument(
                "enable_work_safety_interlock", default_value="true",
                description="是否启动清扫装置安全互锁；导航 smoke 可关闭以减少无关调度负载",
            ),
            DeclareLaunchArgument(
                "enable_plan_store", default_value="true",
                description="是否启动只读任务计划存储；导航 smoke 可关闭",
            ),
            DeclareLaunchArgument(
                "enable_task_executor", default_value="true",
                description="是否启动任务执行器；导航 smoke 可关闭",
            ),
            DeclareLaunchArgument(
                "enable_kinematic_oracle", default_value="true",
                description="是否启动只读运动学诊断器",
            ),
            DeclareLaunchArgument(
                "gazebo_start_paused", default_value="false",
                description="是否先暂停 Gazebo，等待 SIL 编排器显式解除暂停",
            ),
            DeclareLaunchArgument(
                "clock_startup_grace_s", default_value="5.0",
                description="paused-SIL 启动宽限；期间时钟状态保持 WAITING_FOR_ADVANCE",
            ),
            # Classic is retained as the established regression baseline.
            # Sim mode is selected explicitly and starts one self-contained
            # Fortress world through the native ``ign gazebo`` executable.
            GroupAction(
                condition=classic_condition,
                actions=[
                    ExecuteProcess(
                        cmd=[
                            "gzserver",
                            "--verbose",
                            "--lockstep",
                            "-s",
                            "libgazebo_ros_init.so",
                            "-s",
                            "libgazebo_ros_factory.so",
                            "--seed",
                            "202604",
                            str(world),
                            "--ros-args",
                            "--params-file",
                            str(gazebo_ros_params),
                            "--",
                        ],
                        condition=UnlessCondition(gazebo_start_paused),
                        additional_env={
                            "GAZEBO_MODEL_PATH": str(model_path) + ":/usr/share/gazebo-11/models",
                            "LIBGL_ALWAYS_SOFTWARE": "1",
                        },
                        output="screen",
                    ),
                    ExecuteProcess(
                        cmd=[
                            "gzserver",
                            "--verbose",
                            "--pause",
                            "--lockstep",
                            "-s",
                            "libgazebo_ros_init.so",
                            "-s",
                            "libgazebo_ros_factory.so",
                            "--seed",
                            "202604",
                            str(world),
                            "--ros-args",
                            "--params-file",
                            str(gazebo_ros_params),
                            "--",
                        ],
                        condition=IfCondition(gazebo_start_paused),
                        additional_env={
                            "GAZEBO_MODEL_PATH": str(model_path) + ":/usr/share/gazebo-11/models",
                            "LIBGL_ALWAYS_SOFTWARE": "1",
                        },
                        output="screen",
                    ),
                ],
            ),
            OpaqueFunction(
                function=lambda context: _gazebo_sim_process(
                    context, fortress_world
                )
            ),
            # Session and clock infrastructure consume Gazebo simulated time.
            LifecycleNode(
                package="dg202604_runtime",
                executable="session_manager",
                name="session_manager",
                namespace="",
                parameters=common,
                output="screen",
            ),
            # Gazebo Sim uses a separate ROS/GZ transport bridge. It exposes
            # only clock, raw joint state, truth odometry and the converted
            # actuator stream; no business TF is imported from simulation.
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="gazebo_sim_bridge",
                arguments=[
                    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                    "/vehicle/gazebo/truth/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                    "/vehicle/gazebo/fortress/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
                    "/model/dg202604_ackermann/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                ],
                output="screen",
                condition=sim_condition,
            ),
            LifecycleNode(
                package="dg202604_runtime",
                executable="clock_monitor",
                name="clock_monitor",
                namespace="",
                parameters=[
                    *common,
                    {
                        "startup_grace_s": ParameterValue(
                            clock_startup_grace_s,
                            value_type=float,
                        )
                    },
                ],
                output="screen",
            ),
            # This is the only P1 vehicle actuator authority.
            LifecycleNode(
                package="dg202604_runtime",
                executable="sim_vehicle_backend",
                name="sim_vehicle_backend",
                namespace="",
                parameters=vehicle,
                output="screen",
            ),
            LifecycleNode(
                package="dg202604_runtime",
                executable="sim_work_backend",
                name="sim_work_backend",
                namespace="",
                parameters=common,
                output="screen",
            ),
            LifecycleNode(
                package="dg202604_runtime",
                executable="safety_monitor",
                name="safety_monitor",
                namespace="",
                parameters=[*common, {"physical_estop_known": physical_estop_known}],
                output="screen",
            ),
            LifecycleNode(
                package="dg202604_runtime",
                executable="command_arbiter",
                name="command_arbiter",
                namespace="",
                parameters=common,
                output="screen",
            ),
            LifecycleNode(
                package="dg202604_runtime",
                executable="safety_gate",
                name="safety_gate",
                namespace="",
                parameters=common,
                output="screen",
            ),
            LifecycleNode(
                package="dg202604_runtime",
                executable="work_safety_interlock",
                name="work_safety_interlock",
                namespace="",
                parameters=common,
                condition=IfCondition(enable_work_safety_interlock),
                output="screen",
            ),
            # Business TF starts only from wheel odometry and the explicit
            # localization boundary. Neither node reads Gazebo world truth.
            Node(
                package="dg202604_runtime",
                executable="state_estimator_pc",
                name="state_estimator_pc",
                parameters=common,
                output="screen",
            ),
            Node(
                package="dg202604_runtime",
                executable="localization_boundary_pc",
                name="localization_boundary_pc",
                parameters=common,
                output="screen",
            ),
            # This process is diagnostic-only. It observes truth and wheel
            # odometry, writes an evidence file, and never publishes control,
            # TF, readiness, or mission state.
            Node(
                package="dg202604_runtime",
                executable="kinematic_oracle",
                name="kinematic_oracle",
                parameters=[
                    *common,
                    {"output_path": "/tmp/dg202604_kinematic_oracle.json"},
                ],
                condition=IfCondition(enable_kinematic_oracle),
                output="screen",
            ),
            # The watchdog stays a normal process so it can stop a dead backend.
            Node(
                package="dg202604_runtime",
                executable="sim_executor_watchdogs",
                name="sim_executor_watchdogs",
                parameters=common,
                output="screen",
            ),
            Node(
                package="dg202604_runtime",
                executable="system_manager",
                name="system_manager",
                parameters=[
                    *common,
                    {"readiness_fixture_topic": readiness_fixture_topic},
                    {"enable_mission_supervisor": enable_mission_supervisor},
                    {"enable_work_safety_interlock": enable_work_safety_interlock},
                    {"enable_plan_store": enable_plan_store},
                    {"enable_task_executor": enable_task_executor},
                ],
                output="screen",
            ),
            # 该夹具只产生隔离测试输入，默认关闭且不拥有任何正式状态/命令权威。
            Node(
                package="dg202604_runtime",
                executable="navigation_test_fixture",
                name="navigation_test_fixture",
                parameters=common,
                condition=IfCondition(fixture_enabled),
                output="screen",
            ),
            # 计划存储只读提供 typed MissionPlan；它不接受写入，也不负责状态机。
            LifecycleNode(
                package="dg202604_runtime",
                executable="immutable_plan_store",
                name="immutable_plan_store",
                namespace="",
                parameters=common,
                condition=IfCondition(enable_plan_store),
                output="screen",
            ),
            # 轨迹控制器只发布 vehicle/command_candidate；Gazebo 仍只能消费
            # safety_gate 放行后的 vehicle/command_authorized。
            LifecycleNode(
                package="dg202604_runtime",
                executable="trajectory_controller",
                name="trajectory_controller",
                namespace="",
                parameters=common,
                output="screen",
            ),
            # task_executor 目前只做计划契约和步骤分派，不越过安全链直接控制 Gazebo。
            LifecycleNode(
                package="dg202604_runtime",
                executable="task_executor",
                name="task_executor",
                namespace="",
                parameters=common,
                condition=IfCondition(enable_task_executor),
                output="screen",
            ),
            # 导航 Action 通过内部 trajectory/follow 调用控制器；Gazebo
            # 不会因为存在 ActionServer 就被当作已经完成导航。
            LifecycleNode(
                package="dg202604_runtime",
                executable="navigation_executor",
                name="navigation_executor",
                namespace="",
                parameters=common,
                output="screen",
            ),
            # 任务监督器只接收高层意图并发布唯一任务状态；它不直接向车辆 backend
            # 发命令，后续 task_executor / safety_chain 仍保持独立边界。
            LifecycleNode(
                package="dg202604_runtime",
                executable="mission_supervisor",
                name="mission_supervisor",
                namespace="",
                parameters=common,
                condition=IfCondition(enable_mission_supervisor),
                output="screen",
            ),
        ]
    )
