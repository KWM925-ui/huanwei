"""确定性阿克曼导航基线。

本模块只实现可复现的局部轨迹几何、车辆运动学约束和 provider 适配。
它不读取 Gazebo 真值、不发布 ROS 2 消息，也不替代地图、障碍物感知或
安全门。只有在位姿来源、轨迹安全检查器和轨迹执行器都明确接入后，
``AckermannNavigationProvider`` 才会返回导航成功。

基线使用带起终姿态的三次 Hermite 曲线生成一条前进轨迹。它的用途是
先把“目标必须绑定可执行阿克曼轨迹”这条工程原则落地，并提供统一的
曲率、转角、转角速度、速度和制动检查入口；它不是最终的全局规划器，
也不包含 FIRI、SLAM 或真实垃圾感知。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import IntEnum
from typing import Callable, Protocol

from .backend import (
    VEHICLE_GEAR_DRIVE,
    VEHICLE_GEAR_NEUTRAL,
    VEHICLE_GEAR_REVERSE,
    VEHICLE_MODE_SPEED,
    VEHICLE_MODE_STOP,
    VEHICLE_VALID_FRONT_WHEEL_ANGLE,
    VEHICLE_VALID_FRONT_WHEEL_ANGLE_RATE_LIMIT,
    VEHICLE_VALID_GEAR,
    VEHICLE_VALID_LONGITUDINAL_MODE,
    VEHICLE_VALID_STOP_MODE,
    VEHICLE_VALID_TARGET_SPEED,
    VehicleCommandValues,
)
from .navigation_adapter import (
    NavigationFeedback,
    NavigationOutcome,
    NavigationProviderResult,
    NavigationStepSpec,
)


def normalize_angle(angle_rad: float) -> float:
    """把角度收敛到 [-pi, pi)，避免跨越边界时产生假大误差。"""

    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


@dataclass(frozen=True)
class PlanarPose:
    """不依赖 ROS 的二维车辆位姿。"""

    x_m: float
    y_m: float
    yaw_rad: float

    @property
    def valid(self) -> bool:
        return all(
            math.isfinite(value) for value in (self.x_m, self.y_m, self.yaw_rad)
        )

    @classmethod
    def from_navigation_pose(cls, pose: object) -> "PlanarPose":
        """从 ``NavigationPose`` 兼容对象提取平面位姿并校验四元数。"""

        try:
            x_m = float(pose.x_m)
            y_m = float(pose.y_m)
            qx = float(pose.qx)
            qy = float(pose.qy)
            qz = float(pose.qz)
            qw = float(pose.qw)
        except (AttributeError, TypeError, ValueError) as exc:
            raise ValueError("导航目标缺少有效的平面位姿字段") from exc
        values = (x_m, y_m, qx, qy, qz, qw)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("导航目标位姿包含非有限数值")
        norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        if norm <= 1e-6:
            raise ValueError("导航目标四元数不能为零")
        qx, qy, qz, qw = (value / norm for value in (qx, qy, qz, qw))
        yaw = math.atan2(
            2.0 * (qw * qz + qx * qy),
            1.0 - 2.0 * (qy * qy + qz * qz),
        )
        return cls(x_m, y_m, normalize_angle(yaw))


@dataclass(frozen=True)
class AckermannLimits:
    """P1 车辆夹具使用的运动学和离散控制限制。"""

    wheelbase_m: float = 0.60
    max_front_wheel_angle_rad: float = 0.65
    max_front_wheel_angle_rate_radps: float = 1.0
    max_forward_speed_mps: float = 1.0
    max_reverse_speed_mps: float = 0.5
    max_acceleration_mps2: float = 0.8
    max_deceleration_mps2: float = 1.5
    sample_period_s: float = 0.05

    def __post_init__(self) -> None:
        positive = (
            ("wheelbase_m", self.wheelbase_m),
            (
                "max_front_wheel_angle_rate_radps",
                self.max_front_wheel_angle_rate_radps,
            ),
            ("max_forward_speed_mps", self.max_forward_speed_mps),
            ("max_reverse_speed_mps", self.max_reverse_speed_mps),
            ("max_acceleration_mps2", self.max_acceleration_mps2),
            ("max_deceleration_mps2", self.max_deceleration_mps2),
            ("sample_period_s", self.sample_period_s),
        )
        for label, value in positive:
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{label} 必须为正且有限")
        if (
            not math.isfinite(self.max_front_wheel_angle_rad)
            or self.max_front_wheel_angle_rad <= 0.0
            or self.max_front_wheel_angle_rad >= math.pi / 2.0
        ):
            raise ValueError("max_front_wheel_angle_rad 必须位于 (0, pi/2)")


@dataclass(frozen=True)
class AckermannTrajectoryPoint:
    """轨迹控制器在一个时间点需要的完整阿克曼状态。"""

    time_from_start_s: float
    pose: PlanarPose
    speed_mps: float
    steering_angle_rad: float
    curvature_1pm: float

    @property
    def valid(self) -> bool:
        return (
            self.pose.valid
            and all(
                math.isfinite(value)
                for value in (
                    self.time_from_start_s,
                    self.speed_mps,
                    self.steering_angle_rad,
                    self.curvature_1pm,
                )
            )
            and self.time_from_start_s >= 0.0
        )


@dataclass(frozen=True)
class AckermannTrajectory:
    """已经通过几何和运动学检查的可执行轨迹。"""

    points: tuple[AckermannTrajectoryPoint, ...]
    path_length_m: float
    duration_s: float
    max_abs_curvature_1pm: float
    requires_stop: bool = True
    position_tolerance_m: float = 0.05
    yaw_tolerance_rad: float = 0.1

    @property
    def valid(self) -> bool:
        if not self.points or any(not point.valid for point in self.points):
            return False
        if not all(
            math.isfinite(value) and value >= 0.0
            for value in (self.path_length_m, self.duration_s, self.max_abs_curvature_1pm)
        ):
            return False
        if (
            not math.isfinite(self.position_tolerance_m)
            or self.position_tolerance_m <= 0.0
            or not math.isfinite(self.yaw_tolerance_rad)
            or self.yaw_tolerance_rad <= 0.0
        ):
            return False
        return all(
            current.time_from_start_s >= previous.time_from_start_s
            for previous, current in zip(self.points, self.points[1:])
        )


class AckermannPlanStatus(IntEnum):
    """轨迹规划的内部结果；不直接暴露为 ROS Action outcome。"""

    SUCCESS = 1
    INVALID = 2
    UNREACHABLE = 3


@dataclass(frozen=True)
class AckermannPlanResult:
    """轨迹规划结果及可追踪的几何误差。"""

    status: AckermannPlanStatus
    detail: str
    trajectory: AckermannTrajectory | None = None
    position_error_m: float | None = None
    yaw_error_rad: float | None = None


class AckermannTrajectoryPlanner:
    """生成并检查一条确定性的前进阿克曼轨迹。

    该规划器只处理局部无障碍几何段。障碍物、地图边界和车体包络必须
    由外部 ``trajectory_guard`` 再次检查，不能因为曲线本身可计算就默认
    环境可通行。
    """

    def __init__(self, limits: AckermannLimits | None = None) -> None:
        self.limits = limits or AckermannLimits()

    def plan(
        self,
        start: PlanarPose,
        goal: PlanarPose,
        *,
        position_tolerance_m: float,
        yaw_tolerance_rad: float,
    ) -> AckermannPlanResult:
        """按固定采样规则生成目标轨迹，任何约束失败都明确返回不可达。"""

        if not start.valid or not goal.valid:
            return AckermannPlanResult(AckermannPlanStatus.INVALID, "起点或终点位姿无效")
        if (
            not math.isfinite(position_tolerance_m)
            or position_tolerance_m <= 0.0
            or not math.isfinite(yaw_tolerance_rad)
            or yaw_tolerance_rad <= 0.0
        ):
            return AckermannPlanResult(AckermannPlanStatus.INVALID, "导航容差必须为正且有限")

        position_error = math.hypot(goal.x_m - start.x_m, goal.y_m - start.y_m)
        yaw_error = abs(normalize_angle(goal.yaw_rad - start.yaw_rad))
        if position_error <= position_tolerance_m and yaw_error <= yaw_tolerance_rad:
            point = AckermannTrajectoryPoint(0.0, goal, 0.0, 0.0, 0.0)
            return AckermannPlanResult(
                AckermannPlanStatus.SUCCESS,
                "车辆已经位于导航容差内",
                AckermannTrajectory(
                    (point,),
                    0.0,
                    0.0,
                    0.0,
                    True,
                    position_tolerance_m,
                    yaw_tolerance_rad,
                ),
                position_error,
                yaw_error,
            )

        distance = max(position_error, position_tolerance_m)
        tangent_scale = max(distance / 3.0, 0.15)
        start_tangent = (math.cos(start.yaw_rad), math.sin(start.yaw_rad))
        goal_tangent = (math.cos(goal.yaw_rad), math.sin(goal.yaw_rad))
        p0 = (start.x_m, start.y_m)
        p1 = (
            p0[0] + tangent_scale * start_tangent[0],
            p0[1] + tangent_scale * start_tangent[1],
        )
        p3 = (goal.x_m, goal.y_m)
        p2 = (
            p3[0] - tangent_scale * goal_tangent[0],
            p3[1] - tangent_scale * goal_tangent[1],
        )

        sample_count = max(
            20,
            min(
                400,
                int(
                    math.ceil(
                        distance
                        / (
                            self.limits.max_forward_speed_mps
                            * self.limits.sample_period_s
                        )
                    )
                ),
            ),
        )
        geometry: list[tuple[PlanarPose, float, float]] = []
        for index in range(sample_count + 1):
            u = index / sample_count
            pose, curvature = self._sample_hermite(p0, p1, p2, p3, u)
            if pose is None or not math.isfinite(curvature):
                return AckermannPlanResult(
                    AckermannPlanStatus.UNREACHABLE,
                    "阿克曼轨迹切线退化，无法保持车辆朝向",
                    position_error_m=position_error,
                    yaw_error_rad=yaw_error,
                )
            steering = math.atan(self.limits.wheelbase_m * curvature)
            if abs(steering) > self.limits.max_front_wheel_angle_rad + 1e-9:
                return AckermannPlanResult(
                    AckermannPlanStatus.UNREACHABLE,
                    "目标需要超过车辆最大前轮转角",
                    position_error_m=position_error,
                    yaw_error_rad=yaw_error,
                )
            geometry.append((pose, curvature, steering))

        distances = [0.0]
        for previous, current in zip(geometry, geometry[1:]):
            distances.append(
                distances[-1]
                + math.hypot(
                    current[0].x_m - previous[0].x_m,
                    current[0].y_m - previous[0].y_m,
                )
            )
        path_length = distances[-1]
        if path_length <= 1e-6:
            return AckermannPlanResult(
                AckermannPlanStatus.UNREACHABLE,
                "生成的轨迹长度为零",
                position_error_m=position_error,
                yaw_error_rad=yaw_error,
            )

        cruise_speed = min(
            self.limits.max_forward_speed_mps,
            max(0.1, math.sqrt(2.0 * self.limits.max_acceleration_mps2 * path_length)),
        )
        points: list[AckermannTrajectoryPoint] = []
        elapsed = 0.0
        for index, (pose, curvature, steering) in enumerate(geometry):
            distance_from_start = distances[index]
            remaining = path_length - distance_from_start
            speed = min(
                cruise_speed,
                math.sqrt(max(0.0, 2.0 * self.limits.max_acceleration_mps2 * distance_from_start)),
                math.sqrt(max(0.0, 2.0 * self.limits.max_deceleration_mps2 * remaining)),
            )
            if index > 0:
                previous = points[-1]
                segment_distance = distances[index] - distances[index - 1]
                average_speed = max((previous.speed_mps + speed) / 2.0, 0.05)
                delta_speed = speed - previous.speed_mps
                speed_limit = (
                    self.limits.max_acceleration_mps2
                    if delta_speed >= 0.0
                    else self.limits.max_deceleration_mps2
                )
                delta_steering = abs(steering - previous.steering_angle_rad)
                elapsed += max(
                    segment_distance / average_speed,
                    abs(delta_speed) / speed_limit,
                    delta_steering / self.limits.max_front_wheel_angle_rate_radps,
                    1e-4,
                )
            points.append(
                AckermannTrajectoryPoint(elapsed, pose, speed, steering, curvature)
            )

        trajectory = AckermannTrajectory(
            tuple(points),
            path_length,
            elapsed,
            max(abs(item[1]) for item in geometry),
            True,
            position_tolerance_m,
            yaw_tolerance_rad,
        )
        if not trajectory.valid:
            return AckermannPlanResult(
                AckermannPlanStatus.UNREACHABLE,
                "生成的轨迹不满足基本时间单调性",
                position_error_m=position_error,
                yaw_error_rad=yaw_error,
            )
        return AckermannPlanResult(
            AckermannPlanStatus.SUCCESS,
            "已生成确定性阿克曼轨迹",
            trajectory,
            position_error,
            yaw_error,
        )

    @staticmethod
    def _sample_hermite(
        p0: tuple[float, float],
        p1: tuple[float, float],
        p2: tuple[float, float],
        p3: tuple[float, float],
        u: float,
    ) -> tuple[PlanarPose | None, float]:
        """采样三次 Hermite 曲线并计算几何曲率。"""

        h00 = 2.0 * u**3 - 3.0 * u**2 + 1.0
        h10 = u**3 - 2.0 * u**2 + u
        h01 = -2.0 * u**3 + 3.0 * u**2
        h11 = u**3 - u**2
        # 这里的 p1/p2 已经是按切向量缩放后的控制点，因此先转换为
        # 曲线导数，再使用解析二阶导数计算曲率，避免有限差分噪声。
        tangent0 = (3.0 * (p1[0] - p0[0]), 3.0 * (p1[1] - p0[1]))
        tangent1 = (3.0 * (p3[0] - p2[0]), 3.0 * (p3[1] - p2[1]))
        x = h00 * p0[0] + h10 * tangent0[0] + h01 * p3[0] + h11 * tangent1[0]
        y = h00 * p0[1] + h10 * tangent0[1] + h01 * p3[1] + h11 * tangent1[1]
        dx = (
            (6.0 * u**2 - 6.0 * u) * p0[0]
            + (3.0 * u**2 - 4.0 * u + 1.0) * tangent0[0]
            + (-6.0 * u**2 + 6.0 * u) * p3[0]
            + (3.0 * u**2 - 2.0 * u) * tangent1[0]
        )
        dy = (
            (6.0 * u**2 - 6.0 * u) * p0[1]
            + (3.0 * u**2 - 4.0 * u + 1.0) * tangent0[1]
            + (-6.0 * u**2 + 6.0 * u) * p3[1]
            + (3.0 * u**2 - 2.0 * u) * tangent1[1]
        )
        ddx = (
            (12.0 * u - 6.0) * p0[0]
            + (6.0 * u - 4.0) * tangent0[0]
            + (-12.0 * u + 6.0) * p3[0]
            + (6.0 * u - 2.0) * tangent1[0]
        )
        ddy = (
            (12.0 * u - 6.0) * p0[1]
            + (6.0 * u - 4.0) * tangent0[1]
            + (-12.0 * u + 6.0) * p3[1]
            + (6.0 * u - 2.0) * tangent1[1]
        )
        speed_sq = dx * dx + dy * dy
        if speed_sq <= 1e-12:
            return None, float("nan")
        curvature = (dx * ddy - dy * ddx) / (speed_sq * math.sqrt(speed_sq))
        return PlanarPose(x, y, math.atan2(dy, dx)), curvature


class TrajectoryExecutor(Protocol):
    """轨迹执行器的最小纯逻辑接口。"""

    def __call__(
        self,
        trajectory: AckermannTrajectory,
        *,
        feedback: Callable[[NavigationFeedback], None],
        stop_requested: Callable[[], str | None],
    ) -> "TrajectoryExecutionResult":
        """执行轨迹并返回独立于 ROS 的终态。"""


@dataclass(frozen=True)
class TrajectoryExecutionResult:
    """轨迹控制器返回的终态和跟踪度量。"""

    completed: bool
    detail: str
    position_error_m: float | None = None
    yaw_error_rad: float | None = None
    replan_count: int = 0


class AckermannNavigationProvider:
    """把轨迹规划、外部安全检查和轨迹执行收敛为导航 provider。"""

    def __init__(
        self,
        *,
        planner: AckermannTrajectoryPlanner,
        pose_source: Callable[[], PlanarPose | None],
        trajectory_guard: Callable[[AckermannTrajectory], bool] | None,
        trajectory_executor: TrajectoryExecutor | None,
    ) -> None:
        self._planner = planner
        self._pose_source = pose_source
        self._trajectory_guard = trajectory_guard
        self._trajectory_executor = trajectory_executor

    def execute(
        self,
        step: NavigationStepSpec,
        *,
        feedback: Callable[[NavigationFeedback], None],
        stop_requested: Callable[[], str | None],
    ) -> NavigationProviderResult:
        """执行一条目标轨迹；缺少任何安全边界都不会报告成功。"""

        stop = stop_requested()
        if stop is not None:
            return self._stop_result(stop)
        try:
            start = self._pose_source()
            goal = PlanarPose.from_navigation_pose(step.target_pose)
        except Exception as exc:  # noqa: BLE001 - provider 边界统一收敛错误
            return NavigationProviderResult(
                NavigationOutcome.FAILED,
                "NAVIGATION",
                1,
                f"导航位姿读取失败: {exc}",
            )
        if start is None or not start.valid:
            return NavigationProviderResult(
                NavigationOutcome.FAILED,
                "NAVIGATION",
                2,
                "当前定位不可用，不能生成导航轨迹",
            )
        plan = self._planner.plan(
            start,
            goal,
            position_tolerance_m=step.position_tolerance_m,
            yaw_tolerance_rad=step.yaw_tolerance_rad,
        )
        if plan.status is AckermannPlanStatus.INVALID:
            return NavigationProviderResult(
                NavigationOutcome.FAILED,
                "NAVIGATION",
                1,
                plan.detail,
                position_error_m=plan.position_error_m,
                yaw_error_rad=plan.yaw_error_rad,
            )
        if plan.status is AckermannPlanStatus.UNREACHABLE or plan.trajectory is None:
            return NavigationProviderResult(
                NavigationOutcome.UNREACHABLE,
                "NAVIGATION",
                3,
                plan.detail,
                position_error_m=plan.position_error_m,
                yaw_error_rad=plan.yaw_error_rad,
            )
        if self._trajectory_guard is None:
            return NavigationProviderResult(
                NavigationOutcome.FAILED,
                "NAVIGATION",
                6,
                "轨迹安全检查器尚未配置，拒绝盲行",
            )
        try:
            if not self._trajectory_guard(plan.trajectory):
                return NavigationProviderResult(
                    NavigationOutcome.UNREACHABLE,
                    "NAVIGATION",
                    4,
                    "轨迹与当前障碍或通行性约束冲突",
                    position_error_m=plan.position_error_m,
                    yaw_error_rad=plan.yaw_error_rad,
                    path_length_m=plan.trajectory.path_length_m,
                )
        except Exception as exc:  # noqa: BLE001 - 安全检查异常必须拒绝
            return NavigationProviderResult(
                NavigationOutcome.FAILED,
                "NAVIGATION",
                7,
                f"轨迹安全检查异常: {exc}",
            )
        feedback(
            NavigationFeedback(
                phase=1,
                progress=0.0,
                distance_remaining_m=plan.trajectory.path_length_m,
                detail="已生成并通过阿克曼轨迹安全检查",
            )
        )
        stop = stop_requested()
        if stop is not None:
            return self._stop_result(stop)
        if self._trajectory_executor is None:
            return NavigationProviderResult(
                NavigationOutcome.FAILED,
                "NAVIGATION",
                6,
                "轨迹执行器尚未配置，不能冒充导航完成",
                path_length_m=plan.trajectory.path_length_m,
            )
        try:
            execution = self._trajectory_executor(
                plan.trajectory,
                feedback=feedback,
                stop_requested=stop_requested,
            )
        except Exception as exc:  # noqa: BLE001 - 执行器故障必须收敛
            return NavigationProviderResult(
                NavigationOutcome.FAILED,
                "NAVIGATION",
                8,
                f"轨迹执行器异常: {exc}",
                path_length_m=plan.trajectory.path_length_m,
            )
        if not isinstance(execution, TrajectoryExecutionResult):
            return NavigationProviderResult(
                NavigationOutcome.FAILED,
                "NAVIGATION",
                8,
                "轨迹执行器返回类型无效",
                path_length_m=plan.trajectory.path_length_m,
            )
        stop = stop_requested()
        if stop is not None:
            return self._stop_result(stop)
        if not execution.completed:
            position_error = (
                execution.position_error_m
                if execution.position_error_m is not None
                else plan.position_error_m
            )
            yaw_error = (
                execution.yaw_error_rad
                if execution.yaw_error_rad is not None
                else plan.yaw_error_rad
            )
            return NavigationProviderResult(
                NavigationOutcome.FAILED,
                "NAVIGATION",
                9,
                execution.detail,
                final_pose=step.target_pose,
                position_error_m=position_error,
                yaw_error_rad=yaw_error,
                path_length_m=plan.trajectory.path_length_m,
                replan_count=execution.replan_count,
            )
        feedback(
            NavigationFeedback(
                phase=3,
                progress=1.0,
                distance_remaining_m=0.0,
                replan_count=execution.replan_count,
                detail=execution.detail or "阿克曼轨迹执行完成",
            )
        )
        position_error = (
            execution.position_error_m
            if execution.position_error_m is not None
            else plan.position_error_m
        )
        yaw_error = (
            execution.yaw_error_rad
            if execution.yaw_error_rad is not None
            else plan.yaw_error_rad
        )
        return NavigationProviderResult(
            NavigationOutcome.COMPLETED,
            "NAVIGATION",
            0,
            execution.detail or "阿克曼轨迹执行完成",
            final_pose=step.target_pose,
            position_error_m=position_error,
            yaw_error_rad=yaw_error,
            path_length_m=plan.trajectory.path_length_m,
            replan_count=execution.replan_count,
        )

    @staticmethod
    def _stop_result(reason: str) -> NavigationProviderResult:
        if reason == "CANCEL":
            return NavigationProviderResult(
                NavigationOutcome.CANCELED,
                "COMMON",
                9,
                "导航轨迹已取消",
            )
        return NavigationProviderResult(
            NavigationOutcome.SAFETY_STOPPED,
            "MISSION",
            6,
            "导航轨迹因 session 或安全许可失效而停止",
        )


class AckermannCommandController:
    """把轨迹点转换成统一 VehicleMotionCommand 的纯逻辑控制器。"""

    def __init__(self, limits: AckermannLimits | None = None) -> None:
        self.limits = limits or AckermannLimits()

    def command_for_point(self, point: AckermannTrajectoryPoint) -> VehicleCommandValues:
        """只产生 speed 模式命令；超限时抛错而不是静默裁剪。"""

        if not point.valid:
            raise ValueError("轨迹点无效")
        if (
            point.speed_mps > self.limits.max_forward_speed_mps + 1e-9
            or point.speed_mps < -self.limits.max_reverse_speed_mps - 1e-9
        ):
            raise ValueError("轨迹点速度超过车辆能力")
        if abs(point.steering_angle_rad) > self.limits.max_front_wheel_angle_rad + 1e-9:
            raise ValueError("轨迹点转角超过车辆能力")
        gear = (
            VEHICLE_GEAR_DRIVE
            if point.speed_mps > 0.0
            else VEHICLE_GEAR_REVERSE
            if point.speed_mps < 0.0
            else VEHICLE_GEAR_NEUTRAL
        )
        return VehicleCommandValues(
            valid_fields=(
                VEHICLE_VALID_LONGITUDINAL_MODE
                | VEHICLE_VALID_TARGET_SPEED
                | VEHICLE_VALID_FRONT_WHEEL_ANGLE
                | VEHICLE_VALID_FRONT_WHEEL_ANGLE_RATE_LIMIT
                | VEHICLE_VALID_GEAR
            ),
            longitudinal_mode=VEHICLE_MODE_SPEED,
            target_speed_mps=point.speed_mps,
            target_acceleration_mps2=0.0,
            acceleration_limit_mps2=0.0,
            deceleration_limit_mps2=0.0,
            front_wheel_angle_rad=point.steering_angle_rad,
            front_wheel_angle_rate_limit_radps=self.limits.max_front_wheel_angle_rate_radps,
            gear=gear,
            stop_mode=0,
        )

    @staticmethod
    def stop_command() -> VehicleCommandValues:
        """生成唯一的受控停车命令，不把停车伪装成零速巡航。"""

        return VehicleCommandValues(
            valid_fields=VEHICLE_VALID_LONGITUDINAL_MODE | VEHICLE_VALID_STOP_MODE,
            longitudinal_mode=VEHICLE_MODE_STOP,
            target_speed_mps=0.0,
            target_acceleration_mps2=0.0,
            acceleration_limit_mps2=0.0,
            deceleration_limit_mps2=0.0,
            front_wheel_angle_rad=0.0,
            front_wheel_angle_rate_limit_radps=0.0,
            gear=VEHICLE_GEAR_NEUTRAL,
            stop_mode=2,
        )
