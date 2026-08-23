import os
from pathlib import Path

from setuptools import find_packages, setup


package_name = "dg202604_runtime"
package_root = Path(__file__).resolve().parent
project_root = package_root.parent.parent
manifest_files = sorted((project_root / "config" / "interfaces").glob("*.yaml"))
profile_files = sorted((project_root / "config" / "profiles").glob("*.json"))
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
            "clock_monitor = dg202604_runtime.nodes.clock_monitor:main",
            "system_manager = dg202604_runtime.nodes.system_manager:main",
            "sim_vehicle_backend = dg202604_runtime.nodes.backend_nodes:main_vehicle",
            "sim_work_backend = dg202604_runtime.nodes.backend_nodes:main_work",
            "sim_executor_watchdogs = dg202604_runtime.nodes.watchdog_nodes:main",
            "command_arbiter = dg202604_runtime.nodes.command_arbiter:main",
            "safety_monitor = dg202604_runtime.nodes.safety_monitor:main",
            "safety_gate = dg202604_runtime.nodes.safety_gate:main",
            "work_safety_interlock = dg202604_runtime.nodes.work_safety_interlock:main",
        ],
    },
)
