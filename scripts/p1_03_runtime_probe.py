#!/usr/bin/env python3
"""Bounded P1-03 runtime smoke probe.

This probe checks the safety-chain process boundary, not competition
functionality.  It starts from a clean ROS graph supplied by the launch
script, advances only simulated time, and asserts that missing independent
safety evidence keeps the permit at DENY and produces no authorized command.
"""

from __future__ import annotations

import argparse
import time

import rclpy
from dg202604_interfaces.msg import (
    AuthorizedCleaningCommand,
    AuthorizedVehicleCommand,
    SafetyPermit,
    SafetyState,
)
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rclpy.node import Node


class Probe(Node):
    """Collect lifecycle, permit, state, and final-command observations."""

    def __init__(self) -> None:
        super().__init__("p1_03_runtime_probe")
        self.permits: list[SafetyPermit] = []
        self.states: list[SafetyState] = []
        self.vehicle_authorized = 0
        self.work_authorized = 0
        self.create_subscription(SafetyPermit, "/safety/permit", self._permit, 10)
        self.create_subscription(SafetyState, "/safety/state", self._state, 10)
        self.create_subscription(
            AuthorizedVehicleCommand,
            "/vehicle/command_authorized",
            lambda _: setattr(self, "vehicle_authorized", self.vehicle_authorized + 1),
            10,
        )
        self.create_subscription(
            AuthorizedCleaningCommand,
            "/work/cleaning_command_authorized",
            lambda _: setattr(self, "work_authorized", self.work_authorized + 1),
            10,
        )

    def _permit(self, message: SafetyPermit) -> None:
        self.permits.append(message)
        self.permits = self.permits[-20:]

    def _state(self, message: SafetyState) -> None:
        self.states.append(message)
        self.states = self.states[-20:]


def spin_for(node: Probe, seconds: float) -> None:
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)


def lifecycle_state(node: Probe, name: str) -> int | None:
    client = node.create_client(GetState, f"/{name}/get_state")
    if not client.wait_for_service(timeout_sec=2.0):
        return None
    future = client.call_async(GetState.Request())
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline and not future.done():
        rclpy.spin_once(node, timeout_sec=0.05)
    if not future.done() or future.result() is None:
        return None
    return int(future.result().current_state.id)


def wait_for_all_active(node: Probe, names: tuple[str, ...], timeout_sec: float) -> dict[str, int | None]:
    """Poll lifecycle services until startup completes or the budget expires."""

    deadline = time.monotonic() + timeout_sec
    states: dict[str, int | None] = {name: None for name in names}
    while time.monotonic() < deadline:
        states = {name: lifecycle_state(node, name) for name in names}
        if all(state == State.PRIMARY_STATE_ACTIVE for state in states.values()):
            return states
        # Keep collecting permit/state samples while the coordinator advances
        # its serial transitions; a fixed sleep would create a cold-start race.
        spin_for(node, 0.25)
    return states


def run(expected_nodes: tuple[str, ...], settle_seconds: float) -> int:
    rclpy.init()
    node = Probe()
    try:
        states = wait_for_all_active(node, expected_nodes, settle_seconds)
        print(f"p1_03_observed_states={states}")
        missing = [name for name, state in states.items() if state is None]
        if missing:
            print(f"p1_03_lifecycle_services=FAIL missing={','.join(missing)}")
            return 2
        inactive = [
            name for name, state in states.items()
            if state != State.PRIMARY_STATE_ACTIVE
        ]
        if inactive:
            print(f"p1_03_lifecycle_active=FAIL inactive={','.join(inactive)} states={states}")
            return 3
        if not node.permits:
            print("p1_03_safety_permit=FAIL no permit observed")
            return 4
        if any(message.decision != SafetyPermit.DENY for message in node.permits):
            print("p1_03_safety_permit=FAIL permit became non-DENY without safety evidence")
            return 5
        if node.vehicle_authorized or node.work_authorized:
            print(
                "p1_03_fail_closed=FAIL "
                f"vehicle_authorized={node.vehicle_authorized} "
                f"work_authorized={node.work_authorized}"
            )
            return 6
        print(
            "p1_03_runtime_smoke=PASS "
            f"permits={len(node.permits)} states={len(node.states)} "
            f"vehicle_authorized={node.vehicle_authorized} "
            f"work_authorized={node.work_authorized}"
        )
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> int:
    parser = argparse.ArgumentParser()
    # The coordinator configures and activates each managed node serially; the
    # default leaves enough time for a cold WSL/DDS graph without hiding a
    # genuine stalled transition.
    parser.add_argument("--settle-seconds", type=float, default=12.0)
    args = parser.parse_args()
    return run(
        (
            "session_manager",
            "clock_monitor",
            "sim_vehicle_backend",
            "sim_work_backend",
            "safety_monitor",
            "command_arbiter",
            "safety_gate",
            "work_safety_interlock",
        ),
        args.settle_seconds,
    )


if __name__ == "__main__":
    raise SystemExit(main())
