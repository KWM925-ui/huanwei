"""Start the P1 processes and leave lifecycle transitions to ``system_manager``.

This launch description defines process composition only. It does not claim that
the system is ready to accept a mission, and it does not activate lifecycle
nodes itself. Those decisions belong to ``system_manager`` after it has checked
the session and clock evidence.
"""

from launch import LaunchDescription
from launch_ros.actions import LifecycleNode, Node


def generate_launch_description():
    # Every P1 process must use the same simulated ROS time domain. A mismatch
    # would make timestamps and freshness checks incomparable across nodes.
    common = [{"use_sim_time": True}]
    return LaunchDescription(
        [
            # session_manager is the sole authority that creates run_id and
            # channel_session_id. It is started first, but system_manager still
            # performs configure/activate transitions through lifecycle services.
            LifecycleNode(
                package="dg202604_runtime",
                executable="session_manager",
                name="session_manager",
                namespace="",
                parameters=common,
                output="screen",
            ),
            # clock_monitor validates /clock against the current session and
            # publishes a separate health lease. It must not mint session IDs.
            LifecycleNode(
                package="dg202604_runtime",
                executable="clock_monitor",
                name="clock_monitor",
                namespace="",
                parameters=common,
                output="screen",
            ),
            # These wrappers are activated only after the session and clock
            # are valid. They publish disabled state first and never become a
            # second command authority.
            LifecycleNode(
                package="dg202604_runtime",
                executable="sim_vehicle_backend",
                name="sim_vehicle_backend",
                namespace="",
                parameters=common,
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
            # P1-03 safety chain. Each node has one formal responsibility and
            # starts fail-closed; system_manager remains the lifecycle owner.
            LifecycleNode(
                package="dg202604_runtime",
                executable="safety_monitor",
                name="safety_monitor",
                namespace="",
                parameters=common,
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
                output="screen",
            ),
            # This process is deliberately a normal Node. Its steady-clock
            # watchdog must remain effective if either Lifecycle backend dies.
            Node(
                package="dg202604_runtime",
                executable="sim_executor_watchdogs",
                name="sim_executor_watchdogs",
                namespace="",
                parameters=common,
                output="screen",
            ),
            # system_manager is a normal node because it coordinates the two
            # lifecycle nodes; it is the only component allowed to advance the
            # startup/recovery phase machine in P1.
            Node(
                package="dg202604_runtime",
                executable="system_manager",
                name="system_manager",
                namespace="",
                parameters=common,
                output="screen",
            ),
            # 计划存储只读提供 typed MissionPlan；它不接受写入，也不负责状态机。
            LifecycleNode(
                package="dg202604_runtime",
                executable="immutable_plan_store",
                name="immutable_plan_store",
                namespace="",
                parameters=common,
                output="screen",
            ),
            # 轨迹控制器独立承接导航执行请求，并且是
            # vehicle/command_candidate 的唯一自动驾驶候选源。
            LifecycleNode(
                package="dg202604_runtime",
                executable="trajectory_controller",
                name="trajectory_controller",
                namespace="",
                parameters=common,
                output="screen",
            ),
            # task_executor 只读取已冻结计划并提供 ExecuteMission Action；未接入的
            # 导航/清扫/返航步骤会稳定拒绝，绝不直接生成车辆或作业命令。
            LifecycleNode(
                package="dg202604_runtime",
                executable="task_executor",
                name="task_executor",
                namespace="",
                parameters=common,
                output="screen",
            ),
            # 导航 ActionServer 只承载领域契约；它通过 trajectory/follow
            # 调用独立控制器，不直接向车辆命令链发布消息。
            LifecycleNode(
                package="dg202604_runtime",
                executable="navigation_executor",
                name="navigation_executor",
                namespace="",
                parameters=common,
                output="screen",
            ),
            # 任务状态唯一归属 mission_supervisor；上位机只能通过 MissionControl
            # 提交开始/暂停/恢复/返航等意图，不能在本地维护第二套状态机。
            LifecycleNode(
                package="dg202604_runtime",
                executable="mission_supervisor",
                name="mission_supervisor",
                namespace="",
                parameters=common,
                output="screen",
            ),
        ]
    )
