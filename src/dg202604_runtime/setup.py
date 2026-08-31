import os
from pathlib import Path

from setuptools import find_packages, setup


package_name = "dg202604_runtime"
package_root = Path(__file__).resolve().parent
project_root = package_root.parent.parent
manifest_files = sorted((project_root / "config" / "interfaces").glob("*.yaml"))
profile_files = sorted((project_root / "config" / "profiles").glob("*.json"))
gate_files = sorted((project_root / "config" / "profiles").glob("*.yaml"))
# 仿真资产必须由主仓库管理，不能依赖本机嵌套 Git 工作树；安装后的
# share 路径仍保持 simulation/p1_ackermann，避免改变 launch 的运行契约。
simulation_root = project_root / "simulation_assets" / "p1_ackermann"
simulation_parameter_files = sorted(simulation_root.glob("*.yaml"))
model_files = sorted((simulation_root / "models" / "dg202604_ackermann").glob("*"))
visualization_files = sorted((simulation_root / "visualization").glob("*"))
world_files = sorted((simulation_root / "worlds").glob("*"))
launch_files = sorted((package_root / "launch").glob("*.launch.py"))


def relative_sources(paths):
    return [os.path.relpath(path, package_root) for path in paths]

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/config/interfaces", relative_sources(manifest_files)),
        (f"share/{package_name}/config/profiles", relative_sources(profile_files)),
        (f"share/{package_name}/config/profiles", relative_sources(gate_files)),
        (
            f"share/{package_name}/simulation/p1_ackermann/models/dg202604_ackermann",
            relative_sources(model_files),
        ),
        (
            f"share/{package_name}/simulation/p1_ackermann/visualization",
            relative_sources(visualization_files),
        ),
        (
            f"share/{package_name}/simulation/p1_ackermann/worlds",
            relative_sources(world_files),
        ),
        (
            f"share/{package_name}/simulation/p1_ackermann",
            relative_sources(simulation_parameter_files),
        ),
        (f"share/{package_name}/launch", relative_sources(launch_files)),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="DG-202604 Team",
    maintainer_email="maintainer@example.com",
    description="P1 runtime infrastructure for DG-202604.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "session_manager = dg202604_runtime.nodes.session_manager:main",
            "p2_session_manager = dg202604_runtime.nodes.transport_session:main_manager",
            "p2_session_peer = dg202604_runtime.nodes.transport_session:main_peer",
            "clock_monitor = dg202604_runtime.nodes.clock_monitor:main",
            "system_manager = dg202604_runtime.nodes.system_manager:main",
            "sim_vehicle_backend = dg202604_runtime.nodes.backend_nodes:main_vehicle",
            "sim_work_backend = dg202604_runtime.nodes.backend_nodes:main_work",
            "sim_executor_watchdogs = dg202604_runtime.nodes.watchdog_nodes:main",
            "command_arbiter = dg202604_runtime.nodes.command_arbiter:main",
            "safety_monitor = dg202604_runtime.nodes.safety_monitor:main",
            "safety_gate = dg202604_runtime.nodes.safety_gate:main",
            "work_safety_interlock = dg202604_runtime.nodes.work_safety_interlock:main",
            "evidence_recorder = dg202604_runtime.nodes.evidence_recorder:main",
            "state_estimator_pc = dg202604_runtime.nodes.vehicle_state_tf:main_state_estimator",
            "localization_boundary_pc = dg202604_runtime.nodes.vehicle_state_tf:main_localization_boundary",
            "kinematic_oracle = dg202604_runtime.nodes.kinematic_oracle:main",
            "mission_supervisor = dg202604_runtime.nodes.mission_supervisor:main",
            "immutable_plan_store = dg202604_runtime.nodes.immutable_plan_store:main",
            "task_executor = dg202604_runtime.nodes.task_executor:main",
            "navigation_executor = dg202604_runtime.nodes.navigation_executor:main",
            "trajectory_controller = dg202604_runtime.nodes.trajectory_controller:main",
            "navigation_test_fixture = dg202604_runtime.nodes.navigation_test_fixture:main",
        ],
    },
)
