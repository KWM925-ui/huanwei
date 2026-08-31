from __future__ import annotations

import math
import unittest

from dg202604_runtime.core.ackermann_navigation import (
    AckermannCommandController,
    AckermannLimits,
    AckermannNavigationProvider,
    AckermannPlanStatus,
    AckermannTrajectoryPlanner,
    PlanarPose,
    TrajectoryExecutionResult,
)
from dg202604_runtime.core.backend import (
    VEHICLE_GEAR_DRIVE,
    VEHICLE_MODE_SPEED,
    VEHICLE_MODE_STOP,
    VEHICLE_VALID_FRONT_WHEEL_ANGLE,
    VEHICLE_VALID_FRONT_WHEEL_ANGLE_RATE_LIMIT,
    VEHICLE_VALID_GEAR,
    VEHICLE_VALID_LONGITUDINAL_MODE,
    VEHICLE_VALID_STOP_MODE,
    VEHICLE_VALID_TARGET_SPEED,
    MotionLimitValues,
    VehicleValidationConfig,
    validate_vehicle_command,
)
from dg202604_runtime.core.navigation_adapter import (
    NavigationFeedback,
    NavigationPose,
    NavigationStepSpec,
)
from dg202604_runtime.core.trajectory_guard import (
    GuardScene,
    ObstacleMotion,
    ObstacleTrack,
    TrajectoryGuardStatus,
    TrajectorySafetyGuard,
)


class AckermannNavigationTests(unittest.TestCase):
    """验证 P1 阿克曼基线的几何、控制字段和 fail-closed 边界。"""

    def setUp(self) -> None:
        self.limits = AckermannLimits()
        self.planner = AckermannTrajectoryPlanner(self.limits)
        self.start = PlanarPose(0.0, 0.0, 0.0)

    def test_straight_goal_generates_bounded_trajectory(self) -> None:
        result = self.planner.plan(
            self.start,
            PlanarPose(2.0, 0.0, 0.0),
            position_tolerance_m=0.05,
            yaw_tolerance_rad=0.1,
        )
        self.assertEqual(result.status, AckermannPlanStatus.SUCCESS)
        self.assertIsNotNone(result.trajectory)
        trajectory = result.trajectory
        assert trajectory is not None
        self.assertGreater(trajectory.path_length_m, 1.9)
        self.assertLessEqual(
            max(abs(point.steering_angle_rad) for point in trajectory.points),
            self.limits.max_front_wheel_angle_rad,
        )
        self.assertAlmostEqual(trajectory.points[-1].pose.x_m, 2.0, places=6)
        self.assertAlmostEqual(trajectory.points[-1].pose.y_m, 0.0, places=6)

    def test_tight_reorientation_is_rejected_by_front_angle_limit(self) -> None:
        result = self.planner.plan(
            self.start,
            PlanarPose(0.2, 0.0, math.pi),
            position_tolerance_m=0.02,
            yaw_tolerance_rad=0.05,
        )
        self.assertEqual(result.status, AckermannPlanStatus.UNREACHABLE)
        self.assertTrue(any(marker in result.detail for marker in ("前轮转角", "切线退化")))

    def test_controller_maps_trajectory_point_to_speed_command(self) -> None:
        result = self.planner.plan(
            self.start,
            PlanarPose(1.0, 0.0, 0.0),
            position_tolerance_m=0.05,
            yaw_tolerance_rad=0.1,
        )
        self.assertIsNotNone(result.trajectory)
        point = result.trajectory.points[1]  # type: ignore[union-attr]
        command = AckermannCommandController(self.limits).command_for_point(point)
        self.assertEqual(command.longitudinal_mode, VEHICLE_MODE_SPEED)
        self.assertEqual(command.gear, VEHICLE_GEAR_DRIVE)
        self.assertTrue(command.valid_fields & VEHICLE_VALID_LONGITUDINAL_MODE)
        self.assertTrue(command.valid_fields & VEHICLE_VALID_TARGET_SPEED)
        self.assertTrue(command.valid_fields & VEHICLE_VALID_FRONT_WHEEL_ANGLE)
        self.assertTrue(command.valid_fields & VEHICLE_VALID_FRONT_WHEEL_ANGLE_RATE_LIMIT)
        self.assertTrue(command.valid_fields & VEHICLE_VALID_GEAR)
        validation = validate_vehicle_command(
            command,
            MotionLimitValues(63, 1.0, 0.5, 0.8, 1.5, 0.65, 1.0),
            VehicleValidationConfig(
                1.0,
                0.5,
                0.8,
                1.5,
                0.65,
                1.0,
                (2, 3, 4),
                (0, 1, 2, 3),
            ),
        )
        self.assertTrue(validation.valid, validation.detail)

    def test_stop_command_is_explicit_stop(self) -> None:
        command = AckermannCommandController.stop_command()
        self.assertEqual(command.longitudinal_mode, VEHICLE_MODE_STOP)
        self.assertEqual(command.valid_fields, VEHICLE_VALID_LONGITUDINAL_MODE | VEHICLE_VALID_STOP_MODE)
        self.assertEqual(command.target_speed_mps, 0.0)

    def _step(self) -> NavigationStepSpec:
        return NavigationStepSpec(
            target_pose=NavigationPose(
                frame_id="map",
                x_m=1.0,
                y_m=0.0,
                z_m=0.0,
                qx=0.0,
                qy=0.0,
                qz=0.0,
                qw=1.0,
            ),
            has_named_location=False,
            named_location="",
            position_tolerance_m=0.05,
            yaw_tolerance_rad=0.1,
            unreachable_policy=1,
            strategy_id="p1_ackermann_baseline",
        )

    def test_provider_refuses_success_without_guard_or_executor(self) -> None:
        provider = AckermannNavigationProvider(
            planner=self.planner,
            pose_source=lambda: self.start,
            trajectory_guard=None,
            trajectory_executor=None,
        )
        result = provider.execute(
            self._step(),
            feedback=lambda _item: None,
            stop_requested=lambda: None,
        )
        self.assertEqual(result.outcome, 7)
        self.assertEqual((result.domain, result.code), ("NAVIGATION", 6))
        self.assertIn("安全检查器", result.detail)

    def test_provider_requires_executor_after_guard(self) -> None:
        provider = AckermannNavigationProvider(
            planner=self.planner,
            pose_source=lambda: self.start,
            trajectory_guard=lambda _trajectory: True,
            trajectory_executor=None,
        )
        result = provider.execute(
            self._step(),
            feedback=lambda _item: None,
            stop_requested=lambda: None,
        )
        self.assertEqual((result.domain, result.code), ("NAVIGATION", 6))
        self.assertIn("执行器", result.detail)

    def test_provider_success_requires_guard_and_executor_result(self) -> None:
        feedback: list[NavigationFeedback] = []

        def execute(trajectory, *, feedback, stop_requested):
            del trajectory
            self.assertIsNone(stop_requested())
            feedback(NavigationFeedback(2, 0.5, 0.4, detail="跟踪中"))
            return TrajectoryExecutionResult(True, "轨迹执行器完成")

        provider = AckermannNavigationProvider(
            planner=self.planner,
            pose_source=lambda: self.start,
            trajectory_guard=lambda _trajectory: True,
            trajectory_executor=execute,
        )
        result = provider.execute(
            self._step(), feedback=feedback.append, stop_requested=lambda: None
        )
        self.assertEqual(result.outcome, 1)
        self.assertEqual((result.domain, result.code), ("NAVIGATION", 0))
        self.assertEqual(len(feedback), 3)


class TrajectoryGuardTests(unittest.TestCase):
    """验证轨迹安全检查的边界、障碍和新鲜度语义。"""

    _FOOTPRINT = ((-0.35, -0.25), (-0.35, 0.25), (0.35, 0.25), (0.35, -0.25))
    _AREA = ((-5.0, -5.0), (-5.0, 5.0), (5.0, 5.0), (5.0, -5.0))

    def setUp(self) -> None:
        planner = AckermannTrajectoryPlanner(AckermannLimits())
        result = planner.plan(
            PlanarPose(0.0, 0.0, 0.0),
            PlanarPose(2.0, 0.0, 0.0),
            position_tolerance_m=0.05,
            yaw_tolerance_rad=0.1,
        )
        self.assertEqual(result.status, AckermannPlanStatus.SUCCESS)
        assert result.trajectory is not None
        self.trajectory = result.trajectory

    def _guard(self, scene: GuardScene) -> TrajectorySafetyGuard:
        return TrajectorySafetyGuard(
            footprint=self._FOOTPRINT,
            scene_source=lambda: scene,
            clearance_m=0.05,
        )

    def test_open_area_is_safe(self) -> None:
        result = self._guard(GuardScene(self._AREA)).evaluate(self.trajectory)
        self.assertEqual(result.status, TrajectoryGuardStatus.SAFE)
        self.assertTrue(result.allowed)

    def test_static_obstacle_blocks_vehicle_footprint(self) -> None:
        obstacle = ObstacleTrack(
            obstacle_id="bin-01",
            polygon=((0.9, -0.4), (0.9, 0.4), (1.1, 0.4), (1.1, -0.4)),
        )
        result = self._guard(
            GuardScene(self._AREA, obstacles=(obstacle,))
        ).evaluate(self.trajectory)
        self.assertEqual(result.status, TrajectoryGuardStatus.OBSTACLE_BLOCKED)
        self.assertEqual(result.obstacle_id, "bin-01")
        self.assertIsNotNone(result.point_index)

    def test_vehicle_leaving_allowed_area_is_rejected(self) -> None:
        area = ((-1.0, -1.0), (-1.0, 1.0), (0.8, 1.0), (0.8, -1.0))
        result = self._guard(GuardScene(area)).evaluate(self.trajectory)
        self.assertEqual(result.status, TrajectoryGuardStatus.BOUNDARY_BLOCKED)
        self.assertIsNotNone(result.point_index)

    def test_current_pose_respects_clearance_inside_and_outside_boundary(self) -> None:
        area = ((-1.0, -1.0), (-1.0, 1.0), (1.0, 1.0), (1.0, -1.0))
        guard = self._guard(GuardScene(area))
        inside = guard.evaluate_pose(PlanarPose(0.59, 0.0, 0.0))
        outside = guard.evaluate_pose(PlanarPose(0.61, 0.0, 0.0))
        self.assertEqual(inside.status, TrajectoryGuardStatus.SAFE)
        self.assertEqual(outside.status, TrajectoryGuardStatus.BOUNDARY_BLOCKED)

    def test_current_pose_uses_latest_scene_snapshot(self) -> None:
        scene = [GuardScene(self._AREA)]
        guard = TrajectorySafetyGuard(
            footprint=self._FOOTPRINT,
            scene_source=lambda: scene[0],
            clearance_m=0.05,
        )
        pose = PlanarPose(0.0, 0.0, 0.0)
        self.assertEqual(
            guard.evaluate_pose(pose).status,
            TrajectoryGuardStatus.SAFE,
        )
        scene[0] = GuardScene(
            self._AREA,
            obstacles=(
                ObstacleTrack(
                    obstacle_id="new-obstacle",
                    polygon=((0.30, -0.10), (0.30, 0.10), (0.50, 0.10), (0.50, -0.10)),
                ),
            ),
        )
        blocked = guard.evaluate_pose(pose)
        self.assertEqual(blocked.status, TrajectoryGuardStatus.OBSTACLE_BLOCKED)
        self.assertEqual(blocked.obstacle_id, "new-obstacle")

    def test_missing_allowed_area_is_fail_closed(self) -> None:
        result = self._guard(GuardScene(None)).evaluate(self.trajectory)
        self.assertEqual(result.status, TrajectoryGuardStatus.INVALID)
        self.assertIn("可通行区域", result.detail)

    def test_stale_obstacle_stream_is_rejected(self) -> None:
        result = self._guard(
            GuardScene(self._AREA, obstacle_stream_valid=False)
        ).evaluate(self.trajectory)
        self.assertEqual(result.status, TrajectoryGuardStatus.STALE)

    def test_dynamic_prediction_coverage_must_cover_whole_trajectory(self) -> None:
        obstacle = ObstacleTrack(
            obstacle_id="person-01",
            polygon=((3.0, -0.3), (3.0, 0.3), (3.2, 0.3), (3.2, -0.3)),
            motion_class=int(ObstacleMotion.DYNAMIC),
            velocity_mps=(0.0, 0.0),
            prediction_valid_for_s=0.2,
        )
        result = self._guard(
            GuardScene(self._AREA, obstacles=(obstacle,))
        ).evaluate(self.trajectory)
        self.assertEqual(result.status, TrajectoryGuardStatus.STALE)
        self.assertEqual(result.obstacle_id, "person-01")


if __name__ == "__main__":
    unittest.main()
