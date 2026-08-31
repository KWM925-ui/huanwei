"""纯逻辑阿克曼轨迹控制器。

控制器只把轨迹点转换为 ``VehicleCommandValues``，并通过注入的
``command_sink`` 交给 ROS 适配层形成 ``vehicle/command_candidate``。
它不发布 ROS 消息、不访问 ``vehicle_backend``，也不持有授权或安全许可。
因此 Gazebo 和真实底盘仍然共享同一条上游控制语义。

控制循环使用可注入的时钟、睡眠函数和车辆反馈，测试时可以完全确定性地
推进时间。末端只有在实际位姿、航向和速度都满足轨迹随附容差时才报告完成；
时间走完但车辆没有停稳会继续发显式 STOP，直到超时后失败。
"""

from __future__ import annotations

import bisect
import math
import time
from dataclasses import dataclass, replace
from enum import IntEnum
from typing import Callable, Protocol

from .ackermann_navigation import (
    AckermannCommandController,
    AckermannLimits,
    AckermannTrajectory,
    PlanarPose,
    TrajectoryExecutionResult,
)
from .backend import VehicleCommandValues
from .navigation_adapter import NavigationFeedback


class TrajectoryControllerState(IntEnum):
    """轨迹控制器的内部状态；不替代 mission_supervisor 状态。"""

    IDLE = 0
    TRACKING = 1
    FINAL_STOPPING = 2
    COMPLETED = 3
    FAILED = 4


@dataclass(frozen=True)
class VehicleFeedback:
    """控制器需要的最小业务反馈。"""

    pose: PlanarPose | None
    speed_mps: float

    @property
    def valid(self) -> bool:
        return (
            self.pose is not None
            and self.pose.valid
            and math.isfinite(self.speed_mps)
        )


@dataclass(frozen=True)
class ControllerTick:
    """一次控制周期的候选命令和可观测状态。"""

    state: TrajectoryControllerState
    command: VehicleCommandValues | None
    point_index: int | None
    progress: float
    distance_remaining_m: float
    position_error_m: float | None
    yaw_error_rad: float | None
    detail: str

    @property
    def terminal(self) -> bool:
        return self.state in {
            TrajectoryControllerState.COMPLETED,
            TrajectoryControllerState.FAILED,
        }


class CommandSink(Protocol):
    """候选命令出口；实现层必须发布 candidate 而不是 authorized 命令。"""

    def __call__(self, command: VehicleCommandValues) -> None:
        """接收一个尚未经过 arbiter/safety_gate 的车辆候选。"""


class PoseSafetyEvaluation(Protocol):
    """实时车体安全检查的最小结构化结果。"""

    @property
    def allowed(self) -> bool:
        """当前车辆 footprint 是否仍满足最新场景安全约束。"""

    @property
    def detail(self) -> str:
        """拒绝或允许原因，供控制器形成可追踪 STOP 详情。"""


class PoseSafetyCheck(Protocol):
    """每个运动控制周期都必须重新执行的当前位姿安全检查。"""

    def __call__(self, pose: PlanarPose) -> PoseSafetyEvaluation:
        """检查最新场景中的实际车体包络；异常由控制器 fail-closed。"""


class AckermannTrajectoryController:
    """以固定周期推进一条轨迹，并在失效时 fail-closed 停车。"""

    def __init__(
        self,
        *,
        limits: AckermannLimits | None = None,
        command_sink: CommandSink | None = None,
        feedback_source: Callable[[], VehicleFeedback | None] | None = None,
        pose_safety_check: PoseSafetyCheck,
        tracking_error_limit_m: float,
        clock: Callable[[], float] | None = None,
        sleep: Callable[[float], None] | None = None,
        interruptible_sleep: (
            Callable[[float, Callable[[], str | None]], None] | None
        ) = None,
        control_period_s: float = 0.02,
        final_stop_timeout_s: float = 2.0,
        stopped_speed_epsilon_mps: float = 0.05,
    ) -> None:
        self._limits = limits or AckermannLimits()
        self._command_controller = AckermannCommandController(self._limits)
        self._command_sink = command_sink
        self._feedback_source = feedback_source
        if not callable(pose_safety_check):
            raise TypeError("pose_safety_check 必须是可调用对象")
        if not math.isfinite(tracking_error_limit_m) or tracking_error_limit_m <= 0.0:
            raise ValueError("tracking_error_limit_m 必须为正且有限")
        self._pose_safety_check = pose_safety_check
        self._tracking_error_limit_m = float(tracking_error_limit_m)
        self._clock = clock or time.monotonic
        self._sleep = sleep or time.sleep
        if interruptible_sleep is not None and not callable(interruptible_sleep):
            raise TypeError("interruptible_sleep 必须是可调用对象或 None")
        # ROS 适配层可在 Gazebo /clock 暂停时用这一入口等待安全事件；纯
        # 控制器仍只认识停止原因，不依赖 ROS、session 或 safety permit。
        self._interruptible_sleep = interruptible_sleep
        for name, value in (
            ("control_period_s", control_period_s),
            ("final_stop_timeout_s", final_stop_timeout_s),
            ("stopped_speed_epsilon_mps", stopped_speed_epsilon_mps),
        ):
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} 必须为正且有限")
        self._control_period_s = float(control_period_s)
        self._final_stop_timeout_s = float(final_stop_timeout_s)
        self._stopped_speed_epsilon_mps = float(stopped_speed_epsilon_mps)
        self._state = TrajectoryControllerState.IDLE
        self._trajectory: AckermannTrajectory | None = None
        self._started_s: float | None = None
        self._last_now_s: float | None = None
        self._final_stop_started_s: float | None = None
        self._terminal_deadline_s: float | None = None
        self._path_distances: tuple[float, ...] = ()
        self._last_progress_s = 0.0
        self._last_point_index: int | None = None
        self._last_command: VehicleCommandValues | None = None
        self._failure_detail = ""

    @property
    def state(self) -> TrajectoryControllerState:
        return self._state

    @property
    def last_command(self) -> VehicleCommandValues | None:
        """返回最近一次候选命令，供 ROS 适配层和测试取证。"""

        return self._last_command

    @property
    def tracking_error_limit_m(self) -> float:
        """返回与上游 trajectory guard 安全余量绑定的跟踪包络。"""

        return self._tracking_error_limit_m

    def reset(self) -> None:
        """清除已结束控制器；不会替代安全复位或重新授权。"""

        if self._state in {
            TrajectoryControllerState.TRACKING,
            TrajectoryControllerState.FINAL_STOPPING,
        }:
            raise RuntimeError("轨迹仍在执行，不能直接 reset")
        self._state = TrajectoryControllerState.IDLE
        self._trajectory = None
        self._started_s = None
        self._last_now_s = None
        self._final_stop_started_s = None
        self._terminal_deadline_s = None
        self._path_distances = ()
        self._last_progress_s = 0.0
        self._last_point_index = None
        self._last_command = None
        self._failure_detail = ""

    def start(self, trajectory: AckermannTrajectory, *, now_s: float) -> ControllerTick:
        """开始轨迹；重复启动或无效轨迹直接拒绝。"""

        if self._state is not TrajectoryControllerState.IDLE:
            raise RuntimeError("控制器不是 IDLE；必须先显式 reset")
        self._require_time(now_s)
        if not isinstance(trajectory, AckermannTrajectory) or not trajectory.valid:
            raise ValueError("不能启动无效阿克曼轨迹")
        path_distances = _trajectory_distances(trajectory)
        self._trajectory = trajectory
        self._started_s = float(now_s)
        self._last_now_s = float(now_s)
        self._final_stop_started_s = None
        self._terminal_deadline_s = (
            float(now_s) + trajectory.duration_s + self._final_stop_timeout_s
        )
        self._path_distances = path_distances
        self._last_progress_s = 0.0
        self._last_point_index = None
        self._last_command = None
        self._failure_detail = ""
        self._state = TrajectoryControllerState.TRACKING
        if trajectory.duration_s <= 1e-9:
            return self._enter_final_stopping(float(now_s), "轨迹无需行驶，等待车辆确认停车")
        return self._emit_tracking(
            elapsed_s=0.0,
            feedback=None,
            control_dt_s=self._control_period_s,
            progress_s=0.0,
        )

    def tick(
        self,
        *,
        now_s: float,
        feedback: VehicleFeedback | None = None,
        stop_reason: str | None = None,
    ) -> ControllerTick:
        """推进一个周期；调用方应在每次 tick 前重新提供安全/任务停止原因。"""

        self._require_time(now_s)
        previous_now_s = self._last_now_s
        if previous_now_s is not None and now_s < previous_now_s:
            return self._fail_with_stop(float(now_s), "控制时钟倒退，拒绝继续行驶")
        control_dt_s = self._control_period_s
        if previous_now_s is not None:
            control_dt_s = min(
                max(float(now_s) - previous_now_s, 1e-6),
                2.0 * self._control_period_s,
            )
        self._last_now_s = float(now_s)
        if self._state is TrajectoryControllerState.IDLE:
            return self._failure_tick("控制器尚未启动轨迹")
        if self._state is TrajectoryControllerState.COMPLETED:
            return self._terminal_tick("轨迹已完成")
        if stop_reason:
            return self._fail_with_stop(float(now_s), f"收到停止请求: {stop_reason}")
        if self._state is TrajectoryControllerState.FAILED:
            return self._stop_tick("轨迹控制器已失败")
        if feedback is None:
            return self._fail_with_stop(float(now_s), "车辆反馈缺失，拒绝继续行驶")
        if not feedback.valid:
            return self._fail_with_stop(float(now_s), "车辆位姿或速度反馈无效，拒绝继续行驶")
        assert self._trajectory is not None
        assert self._started_s is not None
        elapsed = max(0.0, now_s - self._started_s)
        position_error, yaw_error = _pose_errors(
            feedback.pose, self._trajectory.points[-1].pose
        )
        if self._state is TrajectoryControllerState.TRACKING:
            assert feedback.pose is not None
            pose_safety_failure = self._pose_safety_failure(feedback.pose)
            if pose_safety_failure is not None:
                return self._fail_with_stop(
                    now_s,
                    pose_safety_failure,
                    position_error_m=position_error,
                    yaw_error_rad=yaw_error,
                )
            # 终点外的纵向距离不是横向跟踪误差；先识别不可逆的目标越过，
            # 使 STOP 原因准确，也避免投影到末点后掩盖真实失败边界。
            if _goal_longitudinal_error(feedback.pose, self._trajectory.points[-1].pose) < (
                -self._trajectory.position_tolerance_m
            ):
                return self._fail_with_stop(
                    now_s,
                    "车辆已越过目标，当前前进轨迹不能安全恢复",
                    position_error_m=position_error,
                    yaw_error_rad=yaw_error,
                )
            progress_s, _nearest_index, cross_track_error_m = self._project_progress(
                feedback.pose
            )
            if cross_track_error_m > self._tracking_error_limit_m:
                return self._fail_with_stop(
                    now_s,
                    (
                        "车辆横向误差超出与 trajectory_guard 安全余量绑定的"
                        f"跟踪包络: error={cross_track_error_m:.3f} m, "
                        f"limit={self._tracking_error_limit_m:.3f} m"
                    ),
                    position_error_m=position_error,
                    yaw_error_rad=yaw_error,
                )
            if (
                position_error <= self._trajectory.position_tolerance_m
                and yaw_error <= self._trajectory.yaw_tolerance_rad
            ):
                return self._enter_final_stopping(
                    now_s,
                    "车辆已进入目标位姿容差，发送显式 STOP 等待停稳",
                    position_error_m=position_error,
                    yaw_error_rad=yaw_error,
                )
            assert self._terminal_deadline_s is not None
            if now_s > self._terminal_deadline_s:
                return self._fail_with_stop(
                    now_s,
                    "车辆未能在末端接近超时内达到目标容差",
                    position_error_m=position_error,
                    yaw_error_rad=yaw_error,
                )
            if (
                self._path_distances
                and progress_s >= self._path_distances[-1] - 1e-6
            ):
                return self._fail_with_stop(
                    now_s,
                    "车辆已到达轨迹终点但仍不满足目标位置容差",
                    position_error_m=position_error,
                    yaw_error_rad=yaw_error,
                )
            return self._emit_tracking(
                elapsed_s=elapsed,
                feedback=feedback,
                control_dt_s=control_dt_s,
                progress_s=progress_s,
                position_error_m=position_error,
                yaw_error_rad=yaw_error,
            )

        # FINAL_STOPPING 只在正常轨迹结束后进入；外部停止会转 FAILED。
        assert self._state is TrajectoryControllerState.FINAL_STOPPING
        tick = self._stop_tick(
            "等待车辆在目标位姿停稳",
            position_error_m=position_error,
            yaw_error_rad=yaw_error,
        )
        if (
            position_error <= self._trajectory.position_tolerance_m
            and yaw_error <= self._trajectory.yaw_tolerance_rad
            and abs(feedback.speed_mps) <= self._stopped_speed_epsilon_mps
        ):
            self._state = TrajectoryControllerState.COMPLETED
            return ControllerTick(
                TrajectoryControllerState.COMPLETED,
                tick.command,
                len(self._trajectory.points) - 1,
                1.0,
                0.0,
                position_error,
                yaw_error,
                "车辆已在目标容差内停稳",
            )
        assert self._final_stop_started_s is not None
        assert self._terminal_deadline_s is not None
        if now_s > self._terminal_deadline_s:
            self._state = TrajectoryControllerState.FAILED
            self._failure_detail = "车辆未能在末端收敛超时内达到目标容差并停稳"
            return ControllerTick(
                TrajectoryControllerState.FAILED,
                tick.command,
                len(self._trajectory.points) - 1,
                tick.progress,
                tick.distance_remaining_m,
                position_error,
                yaw_error,
                self._failure_detail,
            )
        return ControllerTick(
            TrajectoryControllerState.FINAL_STOPPING,
            tick.command,
            len(self._trajectory.points) - 1,
            tick.progress,
            tick.distance_remaining_m,
            position_error,
            yaw_error,
            tick.detail,
        )

    def execute(
        self,
        trajectory: AckermannTrajectory,
        *,
        feedback: Callable[[NavigationFeedback], None],
        stop_requested: Callable[[], str | None],
    ) -> TrajectoryExecutionResult:
        """实现 ``TrajectoryExecutor`` 协议，供 provider 注入使用。

        ``feedback_source`` 和 ``command_sink`` 必须由 ROS 适配层提供；缺少
        任一项时直接失败，不会把“没有实际执行”报告成成功。
        """

        if self._command_sink is None or self._feedback_source is None:
            return TrajectoryExecutionResult(False, "轨迹控制器缺少命令出口或车辆反馈源")
        try:
            now_s = float(self._clock())
            initial_stop = stop_requested()
            if initial_stop:
                self._fail_with_stop(now_s, f"收到启动前停止请求: {initial_stop}")
                return TrajectoryExecutionResult(False, f"轨迹启动被停止请求拒绝: {initial_stop}")
            tick = self.start(trajectory, now_s=now_s)
            while True:
                feedback(_navigation_feedback(tick))
                if tick.terminal:
                    return TrajectoryExecutionResult(
                        tick.state is TrajectoryControllerState.COMPLETED,
                        tick.detail,
                        tick.position_error_m,
                        tick.yaw_error_rad,
                    )
                if self._interruptible_sleep is None:
                    self._sleep(self._control_period_s)
                else:
                    # 等待函数不能自行生成控制 tick；它只可因取消、许可撤销
                    # 或 session 变化提前返回，随后仍由这里统一检查并发 STOP。
                    self._interruptible_sleep(
                        self._control_period_s,
                        stop_requested,
                    )
                now_s = float(self._clock())
                # 先读取停止原因，再读取车辆反馈。安全许可撤销或 session
                # 轮换时，即使反馈源同时已经失效，也必须由 tick 统一收口为
                # SAFETY STOP，而不能被“车辆反馈缺失”遮蔽。
                stop_reason = stop_requested()
                feedback_snapshot = (
                    None if stop_reason else self._feedback_source()
                )
                tick = self.tick(
                    now_s=now_s,
                    feedback=feedback_snapshot,
                    stop_reason=stop_reason,
                )
        except Exception as exc:  # noqa: BLE001 - 执行器边界必须收敛
            try:
                now_s = float(self._clock())
                self._fail_with_stop(now_s, f"轨迹控制器异常: {exc}")
            except Exception:
                pass
            return TrajectoryExecutionResult(False, f"轨迹控制器异常: {exc}")

    def _emit_tracking(
        self,
        *,
        elapsed_s: float,
        feedback: VehicleFeedback | None,
        control_dt_s: float,
        progress_s: float,
        position_error_m: float | None = None,
        yaw_error_rad: float | None = None,
    ) -> ControllerTick:
        assert self._trajectory is not None
        if feedback is None:
            index = 0
            point = self._trajectory.points[0]
        else:
            assert feedback.pose is not None
            path_length_m = self._path_distances[-1]
            min_lookahead_m = max(0.10, 0.5 * self._limits.wheelbase_m)
            max_lookahead_m = max(min_lookahead_m, self._limits.wheelbase_m)
            lookahead_m = min(
                max_lookahead_m,
                max(min_lookahead_m, abs(feedback.speed_mps) * 0.5),
            )
            index = self._index_at_distance(min(path_length_m, progress_s + lookahead_m))
            reference = self._trajectory.points[index]
            steering_angle_rad = self._pure_pursuit_steering(
                feedback.pose, reference.pose
            )

            # 速度剖面随车辆实际路径进度取样，而不是随墙钟时间跳到终点。
            # 剩余距离制动上限与最低接近速度共同避免执行器滞后导致提前停车。
            preview_m = max(
                0.05,
                self._limits.max_forward_speed_mps * self._limits.sample_period_s,
            )
            planned_speed_mps = self._speed_at_distance(
                min(path_length_m, progress_s + preview_m)
            )
            distance_to_tolerance_m = max(
                0.0,
                float(position_error_m or 0.0)
                - self._trajectory.position_tolerance_m,
            )
            braking_speed_mps = math.sqrt(
                2.0 * self._limits.max_deceleration_mps2 * distance_to_tolerance_m
            )
            minimum_approach_speed_mps = max(
                0.02,
                min(0.10, 0.10 * self._limits.max_forward_speed_mps),
            )
            desired_speed_mps = max(
                minimum_approach_speed_mps,
                min(planned_speed_mps, braking_speed_mps),
            )
            previous_speed_mps = max(
                0.0,
                float(self._last_command.target_speed_mps)
                if self._last_command is not None
                else max(0.0, feedback.speed_mps),
            )
            if desired_speed_mps >= previous_speed_mps:
                desired_speed_mps = min(
                    desired_speed_mps,
                    previous_speed_mps
                    + self._limits.max_acceleration_mps2 * control_dt_s,
                )
            else:
                desired_speed_mps = max(
                    desired_speed_mps,
                    previous_speed_mps
                    - self._limits.max_deceleration_mps2 * control_dt_s,
                )
            previous_steering_rad = (
                float(self._last_command.front_wheel_angle_rad)
                if self._last_command is not None
                else 0.0
            )
            max_steering_delta = (
                self._limits.max_front_wheel_angle_rate_radps * control_dt_s
            )
            steering_angle_rad = min(
                previous_steering_rad + max_steering_delta,
                max(
                    previous_steering_rad - max_steering_delta,
                    steering_angle_rad,
                ),
            )
            point = replace(
                reference,
                time_from_start_s=max(0.0, elapsed_s),
                speed_mps=min(
                    self._limits.max_forward_speed_mps, desired_speed_mps
                ),
                steering_angle_rad=steering_angle_rad,
                curvature_1pm=math.tan(steering_angle_rad)
                / self._limits.wheelbase_m,
            )
        command = self._emit(self._command_controller.command_for_point(point))
        self._last_point_index = index
        self._last_progress_s = max(self._last_progress_s, progress_s)
        progress = self._progress_ratio()
        detail = (
            "名义轨迹时间已到，按车辆实际进度继续受约束末端接近"
            if elapsed_s >= self._trajectory.duration_s
            else "阿克曼轨迹按车辆实际进度跟踪中"
        )
        return ControllerTick(
            TrajectoryControllerState.TRACKING,
            command,
            index,
            progress,
            max(0.0, self._path_distances[-1] - self._last_progress_s),
            position_error_m,
            yaw_error_rad,
            detail,
        )

    def _enter_final_stopping(
        self,
        now_s: float,
        detail: str,
        *,
        position_error_m: float | None = None,
        yaw_error_rad: float | None = None,
    ) -> ControllerTick:
        self._state = TrajectoryControllerState.FINAL_STOPPING
        self._final_stop_started_s = now_s
        stop_deadline_s = now_s + self._final_stop_timeout_s
        self._terminal_deadline_s = (
            stop_deadline_s
            if self._terminal_deadline_s is None
            else min(self._terminal_deadline_s, stop_deadline_s)
        )
        return self._stop_tick(
            detail,
            position_error_m=position_error_m,
            yaw_error_rad=yaw_error_rad,
        )

    def _stop_tick(
        self,
        detail: str,
        *,
        position_error_m: float | None = None,
        yaw_error_rad: float | None = None,
    ) -> ControllerTick:
        command = self._emit(self._command_controller.stop_command())
        index = len(self._trajectory.points) - 1 if self._trajectory is not None else None
        distance_remaining_m = 0.0
        if position_error_m is not None and self._trajectory is not None:
            distance_remaining_m = max(
                0.0,
                position_error_m - self._trajectory.position_tolerance_m,
            )
        return ControllerTick(
            self._state,
            command,
            index,
            self._progress_ratio(),
            distance_remaining_m,
            position_error_m,
            yaw_error_rad,
            detail,
        )

    def _fail_with_stop(
        self,
        now_s: float,
        detail: str,
        *,
        position_error_m: float | None = None,
        yaw_error_rad: float | None = None,
    ) -> ControllerTick:
        del now_s
        self._state = TrajectoryControllerState.FAILED
        self._failure_detail = detail
        return self._stop_tick(
            detail,
            position_error_m=position_error_m,
            yaw_error_rad=yaw_error_rad,
        )

    def _project_progress(self, pose: PlanarPose) -> tuple[float, int, float]:
        """把实际位姿投影到轨迹折线，返回单调路径进度和横向误差。"""

        assert self._trajectory is not None
        points = self._trajectory.points
        if len(points) == 1:
            error = math.hypot(
                pose.x_m - points[0].pose.x_m,
                pose.y_m - points[0].pose.y_m,
            )
            return 0.0, 0, error
        best_distance_sq = float("inf")
        best_progress_s = 0.0
        best_index = 0
        for index, (start, end) in enumerate(zip(points, points[1:])):
            dx = end.pose.x_m - start.pose.x_m
            dy = end.pose.y_m - start.pose.y_m
            segment_length_sq = dx * dx + dy * dy
            if segment_length_sq <= 1e-12:
                continue
            projection = (
                (pose.x_m - start.pose.x_m) * dx
                + (pose.y_m - start.pose.y_m) * dy
            ) / segment_length_sq
            projection = min(1.0, max(0.0, projection))
            projected_x = start.pose.x_m + projection * dx
            projected_y = start.pose.y_m + projection * dy
            distance_sq = (
                (pose.x_m - projected_x) ** 2
                + (pose.y_m - projected_y) ** 2
            )
            if distance_sq < best_distance_sq:
                best_distance_sq = distance_sq
                segment_length = self._path_distances[index + 1] - self._path_distances[index]
                best_progress_s = self._path_distances[index] + projection * segment_length
                best_index = index + (1 if projection >= 0.5 else 0)
        progress_s = max(self._last_progress_s, best_progress_s)
        return progress_s, best_index, math.sqrt(best_distance_sq)

    def _pose_safety_failure(self, pose: PlanarPose) -> str | None:
        """运行最新场景检查；异常或无效返回值一律转换为 STOP 原因。"""

        try:
            result = self._pose_safety_check(pose)
            allowed = bool(result.allowed)
            detail = str(result.detail).strip()
        except Exception as exc:  # noqa: BLE001 - 运动安全边界必须 fail-closed
            return f"车辆当前位姿安全检查异常，拒绝继续行驶: {exc}"
        if not allowed:
            return (
                "车辆当前位姿不满足最新场景安全边界，拒绝继续行驶"
                + (f": {detail}" if detail else "")
            )
        return None

    def _index_at_distance(self, distance_m: float) -> int:
        index = bisect.bisect_left(self._path_distances, distance_m)
        return min(len(self._path_distances) - 1, max(0, index))

    def _speed_at_distance(self, distance_m: float) -> float:
        """在线段弧长上插值规划速度，保留原规划器的加减速约束。"""

        assert self._trajectory is not None
        right = self._index_at_distance(distance_m)
        if right == 0:
            return max(0.0, self._trajectory.points[0].speed_mps)
        left = right - 1
        span = self._path_distances[right] - self._path_distances[left]
        if span <= 1e-12:
            return max(0.0, self._trajectory.points[right].speed_mps)
        ratio = min(
            1.0,
            max(0.0, (distance_m - self._path_distances[left]) / span),
        )
        return max(
            0.0,
            self._trajectory.points[left].speed_mps
            + ratio
            * (
                self._trajectory.points[right].speed_mps
                - self._trajectory.points[left].speed_mps
            ),
        )

    def _pure_pursuit_steering(
        self, current: PlanarPose, target: PlanarPose
    ) -> float:
        """按实际位姿和前视点计算阿克曼转角，并显式限制到车辆能力。"""

        dx = target.x_m - current.x_m
        dy = target.y_m - current.y_m
        cosine = math.cos(current.yaw_rad)
        sine = math.sin(current.yaw_rad)
        local_y = -sine * dx + cosine * dy
        distance_sq = dx * dx + dy * dy
        if distance_sq <= 1e-12:
            return 0.0
        curvature = 2.0 * local_y / distance_sq
        steering = math.atan(self._limits.wheelbase_m * curvature)
        return min(
            self._limits.max_front_wheel_angle_rad,
            max(-self._limits.max_front_wheel_angle_rad, steering),
        )

    def _progress_ratio(self) -> float:
        if not self._path_distances or self._path_distances[-1] <= 1e-12:
            return 1.0 if self._trajectory is not None else 0.0
        return min(1.0, max(0.0, self._last_progress_s / self._path_distances[-1]))

    def _failure_tick(self, detail: str) -> ControllerTick:
        self._state = TrajectoryControllerState.FAILED
        self._failure_detail = detail
        return ControllerTick(
            TrajectoryControllerState.FAILED,
            None,
            None,
            0.0,
            0.0,
            None,
            None,
            detail,
        )

    def _terminal_tick(self, detail: str) -> ControllerTick:
        return ControllerTick(
            self._state,
            self._last_command,
            self._last_point_index,
            1.0,
            0.0,
            None,
            None,
            detail,
        )

    def _emit(self, command: VehicleCommandValues) -> VehicleCommandValues:
        if self._command_sink is not None:
            self._command_sink(command)
        self._last_command = command
        return command

    @staticmethod
    def _require_time(now_s: float) -> None:
        if not math.isfinite(now_s):
            raise ValueError("控制时间必须为有限数")


def _pose_errors(current: PlanarPose | None, goal: PlanarPose) -> tuple[float, float]:
    if current is None or not current.valid:
        return float("inf"), float("inf")
    return (
        math.hypot(goal.x_m - current.x_m, goal.y_m - current.y_m),
        abs(_normalize_angle(goal.yaw_rad - current.yaw_rad)),
    )


def _trajectory_distances(trajectory: AckermannTrajectory) -> tuple[float, ...]:
    """计算轨迹点累计弧长，并拒绝与声明长度不一致的执行输入。"""

    distances = [0.0]
    for previous, current in zip(trajectory.points, trajectory.points[1:]):
        distances.append(
            distances[-1]
            + math.hypot(
                current.pose.x_m - previous.pose.x_m,
                current.pose.y_m - previous.pose.y_m,
            )
        )
    computed_length_m = distances[-1]
    tolerance_m = max(1e-6, 1e-3 * max(1.0, trajectory.path_length_m))
    if abs(computed_length_m - trajectory.path_length_m) > tolerance_m:
        raise ValueError("轨迹声明长度与轨迹点几何不一致")
    if len(trajectory.points) > 1 and computed_length_m <= 1e-9:
        raise ValueError("多点轨迹不能全部重合")
    return tuple(distances)


def _goal_longitudinal_error(current: PlanarPose, goal: PlanarPose) -> float:
    """返回目标朝向上的剩余前向距离；负值表示已经越过目标平面。"""

    return (
        (goal.x_m - current.x_m) * math.cos(goal.yaw_rad)
        + (goal.y_m - current.y_m) * math.sin(goal.yaw_rad)
    )


def _normalize_angle(angle_rad: float) -> float:
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def _navigation_feedback(tick: ControllerTick) -> NavigationFeedback:
    return NavigationFeedback(
        phase=3 if tick.state is TrajectoryControllerState.FINAL_STOPPING else 2,
        progress=tick.progress,
        distance_remaining_m=tick.distance_remaining_m,
        detail=tick.detail,
    )
