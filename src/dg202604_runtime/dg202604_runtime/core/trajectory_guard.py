"""纯逻辑轨迹安全检查器。

本模块只处理已经生成的阿克曼轨迹和一份带时间语义的环境快照。
它不读取 ROS 2 消息、不发布车辆命令，也不使用 Gazebo 世界真值。
ROS 2 节点只需要把 ``environment/obstacles``、道路可通行区域和
车辆 footprint 转换成这里的值对象，即可复用同一套安全判定。

安全检查采用 fail-closed 规则：可通行区域缺失、障碍流无效/过期、
动态障碍预测覆盖不足或几何数据无效时，一律拒绝轨迹，而不是把未知
环境当成空旷道路。几何计算使用标准库，避免在 P1 引入额外依赖。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import IntEnum
from typing import Callable, TypeAlias

from .ackermann_navigation import AckermannTrajectory, PlanarPose


Point2D: TypeAlias = tuple[float, float]
Polygon2D: TypeAlias = tuple[Point2D, ...]

_EPSILON = 1e-9
TRACK_INVALID = 0
TRACK_VALID = 1
TRACK_DEGRADED = 2


class ObstacleMotion(IntEnum):
    """与 ObstacleTrack.msg 保持一致的运动类别。"""

    UNKNOWN = 0
    STATIC = 1
    DYNAMIC = 2


class TrajectoryGuardStatus(IntEnum):
    """轨迹安全检查的可追踪结果。"""

    SAFE = 1
    INVALID = 2
    STALE = 3
    BOUNDARY_BLOCKED = 4
    OBSTACLE_BLOCKED = 5


@dataclass(frozen=True)
class ObstacleTrack:
    """一条障碍物几何和运动预测。

    ``polygon`` 位于与轨迹相同的平面坐标系。动态障碍的速度从观测时间
    起算；安全检查会把 ``scene.obstacle_data_age_s`` 加入预测时间，避免
    用过期观测假装成当前状态。
    """

    obstacle_id: str
    polygon: Polygon2D
    motion_class: int = int(ObstacleMotion.STATIC)
    velocity_mps: Point2D = (0.0, 0.0)
    prediction_valid_for_s: float = 0.0
    validity: int = TRACK_VALID


@dataclass(frozen=True)
class GuardScene:
    """一次原子环境快照；不能把“没有数据”解释成“没有障碍”。"""

    allowed_area: Polygon2D | None
    obstacles: tuple[ObstacleTrack, ...] = ()
    obstacle_stream_valid: bool = True
    obstacle_data_age_s: float = 0.0
    obstacle_max_age_s: float = 0.25


@dataclass(frozen=True)
class TrajectoryGuardResult:
    """安全检查结果及失败位置，便于 Action/证据层给出明确原因。"""

    status: TrajectoryGuardStatus
    detail: str
    point_index: int | None = None
    obstacle_id: str = ""
    clearance_m: float | None = None

    @property
    def allowed(self) -> bool:
        return self.status is TrajectoryGuardStatus.SAFE

    def __bool__(self) -> bool:
        """允许结果对象直接作为现有 provider 的 bool guard 使用。"""

        return self.allowed


class TrajectorySafetyGuard:
    """检查整条轨迹的车体包络、边界、静态和动态障碍。

    ``scene_source`` 每次调用都应返回同一时刻的完整快照；如果来源在
    读取期间抛错或返回 ``None``，检查器会拒绝轨迹。调用对象本身返回
    bool，可直接传给 ``AckermannNavigationProvider``；需要失败原因时调用
    ``evaluate``。
    """

    def __init__(
        self,
        *,
        footprint: Polygon2D,
        scene_source: Callable[[], GuardScene | None],
        clearance_m: float = 0.05,
    ) -> None:
        _validate_polygon(footprint, "vehicle footprint")
        if not math.isfinite(clearance_m) or clearance_m < 0.0:
            raise ValueError("clearance_m 必须为非负有限数")
        if not callable(scene_source):
            raise TypeError("scene_source 必须是可调用对象")
        self._footprint = tuple((float(x), float(y)) for x, y in footprint)
        self._scene_source = scene_source
        self._clearance_m = float(clearance_m)

    @property
    def footprint(self) -> Polygon2D:
        """返回不可变的 base_link footprint。"""

        return self._footprint

    @property
    def clearance_m(self) -> float:
        """返回车体与边界/障碍物之间要求保留的最小距离。"""

        return self._clearance_m

    def __call__(self, trajectory: AckermannTrajectory) -> bool:
        """兼容现有 provider 的最小 bool guard 接口。"""

        return self.evaluate(trajectory).allowed

    def evaluate(self, trajectory: AckermannTrajectory) -> TrajectoryGuardResult:
        """对每个轨迹点进行 fail-closed 的时空碰撞检查。"""

        if not isinstance(trajectory, AckermannTrajectory) or not trajectory.valid:
            return TrajectoryGuardResult(
                TrajectoryGuardStatus.INVALID,
                "轨迹对象无效，拒绝安全检查",
            )
        scene, normalized_obstacles, snapshot_error = self._validated_scene_snapshot()
        if snapshot_error is not None:
            return snapshot_error
        assert scene is not None
        assert scene.allowed_area is not None
        obstacle_data_age_s = float(scene.obstacle_data_age_s)

        for point_index, point in enumerate(trajectory.points):
            prediction_time = obstacle_data_age_s + point.time_from_start_s
            pose_result = self._evaluate_pose_in_scene(
                point.pose,
                scene,
                normalized_obstacles,
                prediction_time_s=prediction_time,
                point_index=point_index,
            )
            if pose_result is not None:
                return pose_result

        return TrajectoryGuardResult(
            TrajectoryGuardStatus.SAFE,
            "轨迹所有采样点均满足边界、障碍和预测有效期约束",
        )

    def evaluate_pose(self, pose: PlanarPose) -> TrajectoryGuardResult:
        """使用最新环境快照检查车辆当前实际位姿。

        轨迹执行前的整轨检查不能覆盖执行期间新出现的障碍或车辆跟踪偏差。
        控制器应在每个准备输出运动候选的周期调用本方法；快照缺失、过期或
        车体包络小于 ``clearance_m`` 时返回拒绝，调用方必须发送 STOP。
        """

        if not isinstance(pose, PlanarPose) or not pose.valid:
            return TrajectoryGuardResult(
                TrajectoryGuardStatus.INVALID,
                "车辆当前位姿无效，拒绝实时安全检查",
            )
        scene, normalized_obstacles, snapshot_error = self._validated_scene_snapshot()
        if snapshot_error is not None:
            return snapshot_error
        assert scene is not None
        pose_result = self._evaluate_pose_in_scene(
            pose,
            scene,
            normalized_obstacles,
            prediction_time_s=float(scene.obstacle_data_age_s),
            point_index=None,
        )
        if pose_result is not None:
            return pose_result
        return TrajectoryGuardResult(
            TrajectoryGuardStatus.SAFE,
            "车辆当前 footprint 满足最新边界、障碍和预测有效期约束",
        )

    def _validated_scene_snapshot(
        self,
    ) -> tuple[
        GuardScene | None,
        tuple[tuple[ObstacleTrack, Point2D], ...],
        TrajectoryGuardResult | None,
    ]:
        """原子读取并完整校验一份场景，供整轨和实时位姿检查复用。"""

        try:
            scene = self._scene_source()
        except Exception as exc:  # noqa: BLE001 - 安全边界统一拒绝
            return None, (), TrajectoryGuardResult(
                TrajectoryGuardStatus.INVALID,
                f"环境快照读取异常: {exc}",
            )
        scene_result = _validate_scene(scene)
        if scene_result is not None:
            return scene, (), scene_result
        assert scene is not None

        # 先完整校验快照，防止执行到中途才发现障碍数据损坏。
        try:
            obstacles = tuple(scene.obstacles)
        except TypeError:
            return scene, (), TrajectoryGuardResult(
                TrajectoryGuardStatus.INVALID,
                "障碍物快照不是可迭代序列",
            )
        for obstacle in obstacles:
            track_result = _validate_track(obstacle)
            if track_result is not None:
                return scene, (), track_result
        normalized_obstacles = tuple(
            (obstacle, _validated_velocity(obstacle)) for obstacle in obstacles
        )
        return scene, normalized_obstacles, None

    def _evaluate_pose_in_scene(
        self,
        pose: PlanarPose,
        scene: GuardScene,
        normalized_obstacles: tuple[tuple[ObstacleTrack, Point2D], ...],
        *,
        prediction_time_s: float,
        point_index: int | None,
    ) -> TrajectoryGuardResult | None:
        """检查一个车体位姿；安全时返回 ``None``，否则返回明确拒绝原因。"""

        assert scene.allowed_area is not None
        if not math.isfinite(prediction_time_s) or prediction_time_s < 0.0:
            return TrajectoryGuardResult(
                TrajectoryGuardStatus.INVALID,
                "障碍预测时间无效，拒绝继续行驶",
                point_index=point_index,
            )
        vehicle_polygon = _transform_polygon(self._footprint, pose)
        if not _polygon_inside_with_clearance(
            vehicle_polygon,
            scene.allowed_area,
            self._clearance_m,
        ):
            return TrajectoryGuardResult(
                TrajectoryGuardStatus.BOUNDARY_BLOCKED,
                "车辆 footprint 超出可通行区域或安全边界裕量不足",
                point_index=point_index,
            )

        for obstacle, velocity in normalized_obstacles:
            if obstacle.motion_class == int(ObstacleMotion.DYNAMIC):
                if prediction_time_s > obstacle.prediction_valid_for_s + _EPSILON:
                    return TrajectoryGuardResult(
                        TrajectoryGuardStatus.STALE,
                        "动态障碍预测覆盖不足，拒绝继续行驶",
                        point_index=point_index,
                        obstacle_id=obstacle.obstacle_id,
                    )
                obstacle_polygon = _translate_polygon(
                    obstacle.polygon,
                    velocity[0] * prediction_time_s,
                    velocity[1] * prediction_time_s,
                )
            else:
                obstacle_polygon = obstacle.polygon
            distance = _polygon_distance(vehicle_polygon, obstacle_polygon)
            if distance <= self._clearance_m + _EPSILON:
                return TrajectoryGuardResult(
                    TrajectoryGuardStatus.OBSTACLE_BLOCKED,
                    "车辆 footprint 与障碍物发生碰撞或小于安全距离",
                    point_index=point_index,
                    obstacle_id=obstacle.obstacle_id,
                    clearance_m=distance,
                )
        return None


def _validate_scene(scene: GuardScene | None) -> TrajectoryGuardResult | None:
    if scene is None:
        return TrajectoryGuardResult(
            TrajectoryGuardStatus.STALE,
            "环境快照缺失，不能把未知区域当作无障碍",
        )
    if scene.allowed_area is None:
        return TrajectoryGuardResult(
            TrajectoryGuardStatus.INVALID,
            "可通行区域边界缺失，拒绝盲行",
        )
    try:
        _validate_polygon(scene.allowed_area, "allowed area")
    except (TypeError, ValueError) as exc:
        return TrajectoryGuardResult(TrajectoryGuardStatus.INVALID, str(exc))
    try:
        values = (float(scene.obstacle_data_age_s), float(scene.obstacle_max_age_s))
    except (TypeError, ValueError):
        values = (float("nan"), float("nan"))
    if (
        not all(math.isfinite(value) for value in values)
        or values[0] < 0.0
        or values[1] <= 0.0
    ):
        return TrajectoryGuardResult(
            TrajectoryGuardStatus.INVALID,
            "障碍流新鲜度参数无效",
        )
    if not scene.obstacle_stream_valid or values[0] > values[1]:
        return TrajectoryGuardResult(
            TrajectoryGuardStatus.STALE,
            "障碍流无效或已过期，拒绝继续行驶",
        )
    return None


def _validate_track(track: ObstacleTrack) -> TrajectoryGuardResult | None:
    if not isinstance(track.obstacle_id, str) or not track.obstacle_id.strip():
        return TrajectoryGuardResult(
            TrajectoryGuardStatus.INVALID,
            "障碍物缺少稳定 ID",
        )
    try:
        _validate_polygon(track.polygon, f"obstacle {track.obstacle_id}")
    except (TypeError, ValueError) as exc:
        return TrajectoryGuardResult(TrajectoryGuardStatus.INVALID, str(exc))
    if track.validity != TRACK_VALID:
        return TrajectoryGuardResult(
            TrajectoryGuardStatus.STALE,
            f"障碍物 {track.obstacle_id} 观测不是 VALID",
            obstacle_id=track.obstacle_id,
        )
    if track.motion_class not in (
        int(ObstacleMotion.STATIC),
        int(ObstacleMotion.DYNAMIC),
    ):
        return TrajectoryGuardResult(
            TrajectoryGuardStatus.INVALID,
            f"障碍物 {track.obstacle_id} 运动类别未知",
            obstacle_id=track.obstacle_id,
        )
    try:
        velocity = tuple(float(value) for value in track.velocity_mps)
    except (TypeError, ValueError):
        velocity = (float("nan"), float("nan"))
    if len(velocity) != 2 or not all(math.isfinite(value) for value in velocity):
        return TrajectoryGuardResult(
            TrajectoryGuardStatus.INVALID,
            f"障碍物 {track.obstacle_id} 速度无效",
            obstacle_id=track.obstacle_id,
        )
    try:
        prediction_valid_for_s = float(track.prediction_valid_for_s)
    except (TypeError, ValueError):
        prediction_valid_for_s = float("nan")
    if not math.isfinite(prediction_valid_for_s) or prediction_valid_for_s < 0.0:
        return TrajectoryGuardResult(
            TrajectoryGuardStatus.INVALID,
            f"障碍物 {track.obstacle_id} 预测有效期无效",
            obstacle_id=track.obstacle_id,
        )
    return None


def _validated_velocity(track: ObstacleTrack) -> tuple[float, float]:
    """返回已在 ``_validate_track`` 中验证过的平面速度。"""

    values = tuple(float(value) for value in track.velocity_mps)
    if len(values) != 2 or not all(math.isfinite(value) for value in values):
        # 该分支只应在调用方遗漏校验时触发；仍用明确异常阻止盲行。
        raise ValueError(f"障碍物 {track.obstacle_id} 速度无效")
    return values[0], values[1]


def _validate_polygon(polygon: Polygon2D, label: str) -> None:
    if len(polygon) < 3:
        raise ValueError(f"{label} 至少需要三个点")
    for point in polygon:
        try:
            if len(point) != 2 or not all(math.isfinite(float(value)) for value in point):
                raise ValueError(f"{label} 包含无效坐标")
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{label} 包含无效坐标") from exc
    area_twice = sum(
        polygon[index][0] * polygon[(index + 1) % len(polygon)][1]
        - polygon[(index + 1) % len(polygon)][0] * polygon[index][1]
        for index in range(len(polygon))
    )
    if abs(area_twice) <= _EPSILON:
        raise ValueError(f"{label} 面积不能为零")


def _transform_polygon(polygon: Polygon2D, pose: PlanarPose) -> Polygon2D:
    cosine = math.cos(pose.yaw_rad)
    sine = math.sin(pose.yaw_rad)
    return tuple(
        (
            pose.x_m + cosine * x - sine * y,
            pose.y_m + sine * x + cosine * y,
        )
        for x, y in polygon
    )


def _translate_polygon(polygon: Polygon2D, dx: float, dy: float) -> Polygon2D:
    return tuple((x + dx, y + dy) for x, y in polygon)


def _polygon_inside_with_clearance(
    polygon: Polygon2D,
    allowed_area: Polygon2D,
    clearance_m: float,
) -> bool:
    if not all(_point_in_polygon(point, allowed_area) for point in polygon):
        return False
    if any(
        _segments_intersect(
            polygon[index],
            polygon[(index + 1) % len(polygon)],
            allowed_area[edge],
            allowed_area[(edge + 1) % len(allowed_area)],
        )
        for index in range(len(polygon))
        for edge in range(len(allowed_area))
    ):
        return False
    if clearance_m <= _EPSILON:
        return True
    return _polygon_boundary_distance(polygon, allowed_area) > clearance_m + _EPSILON


def _point_in_polygon(point: Point2D, polygon: Polygon2D) -> bool:
    """射线法；边界点视为在区域内，安全裕量由调用方另行检查。"""

    x, y = point
    inside = False
    for index in range(len(polygon)):
        start = polygon[index]
        end = polygon[(index + 1) % len(polygon)]
        if _point_on_segment(point, start, end):
            return True
        if (start[1] > y) != (end[1] > y):
            crossing_x = (end[0] - start[0]) * (y - start[1]) / (end[1] - start[1]) + start[0]
            if x < crossing_x:
                inside = not inside
    return inside


def _segments_intersect(
    first_start: Point2D,
    first_end: Point2D,
    second_start: Point2D,
    second_end: Point2D,
) -> bool:
    first_orientation = _cross(first_start, first_end, second_start)
    second_orientation = _cross(first_start, first_end, second_end)
    third_orientation = _cross(second_start, second_end, first_start)
    fourth_orientation = _cross(second_start, second_end, first_end)
    if (
        ((first_orientation > _EPSILON and second_orientation < -_EPSILON)
         or (first_orientation < -_EPSILON and second_orientation > _EPSILON))
        and ((third_orientation > _EPSILON and fourth_orientation < -_EPSILON)
             or (third_orientation < -_EPSILON and fourth_orientation > _EPSILON))
    ):
        return True
    return (
        abs(first_orientation) <= _EPSILON and _point_on_segment(second_start, first_start, first_end)
    ) or (
        abs(second_orientation) <= _EPSILON and _point_on_segment(second_end, first_start, first_end)
    ) or (
        abs(third_orientation) <= _EPSILON and _point_on_segment(first_start, second_start, second_end)
    ) or (
        abs(fourth_orientation) <= _EPSILON and _point_on_segment(first_end, second_start, second_end)
    )


def _cross(origin: Point2D, first: Point2D, second: Point2D) -> float:
    return (first[0] - origin[0]) * (second[1] - origin[1]) - (
        first[1] - origin[1]
    ) * (second[0] - origin[0])


def _point_on_segment(point: Point2D, start: Point2D, end: Point2D) -> bool:
    if abs(_cross(start, end, point)) > _EPSILON:
        return False
    return (
        min(start[0], end[0]) - _EPSILON <= point[0] <= max(start[0], end[0]) + _EPSILON
        and min(start[1], end[1]) - _EPSILON <= point[1] <= max(start[1], end[1]) + _EPSILON
    )


def _polygon_distance(first: Polygon2D, second: Polygon2D) -> float:
    """返回两个多边形的最短边界距离，包含相交和包含关系。"""

    if _polygons_intersect(first, second):
        return 0.0
    distances = [
        _point_segment_distance_sq(point, second[index], second[(index + 1) % len(second)])
        for point in first
        for index in range(len(second))
    ]
    distances.extend(
        _point_segment_distance_sq(point, first[index], first[(index + 1) % len(first)])
        for point in second
        for index in range(len(first))
    )
    return math.sqrt(min(distances))


def _polygon_boundary_distance(polygon: Polygon2D, boundary: Polygon2D) -> float:
    distances = [
        _point_segment_distance_sq(point, boundary[index], boundary[(index + 1) % len(boundary)])
        for point in polygon
        for index in range(len(boundary))
    ]
    return math.sqrt(min(distances))


def _polygons_intersect(first: Polygon2D, second: Polygon2D) -> bool:
    if any(
        _segments_intersect(
            first[index],
            first[(index + 1) % len(first)],
            second[edge],
            second[(edge + 1) % len(second)],
        )
        for index in range(len(first))
        for edge in range(len(second))
    ):
        return True
    return _point_in_polygon(first[0], second) or _point_in_polygon(second[0], first)


def _point_segment_distance_sq(point: Point2D, start: Point2D, end: Point2D) -> float:
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    length_sq = dx * dx + dy * dy
    if length_sq <= _EPSILON:
        return (point[0] - start[0]) ** 2 + (point[1] - start[1]) ** 2
    projection = ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length_sq
    projection = max(0.0, min(1.0, projection))
    closest = (start[0] + projection * dx, start[1] + projection * dy)
    return (point[0] - closest[0]) ** 2 + (point[1] - closest[1]) ** 2
