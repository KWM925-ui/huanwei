"""Pure vehicle-backend adapters.

This module contains no ROS imports.  It translates the already-authorized
vehicle command into the small control message understood by the P1 Gazebo
Ackermann plugin.  Keeping this conversion separate makes the mapping unit
testable and prevents Gazebo details from leaking into the safety contract.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .backend import (
    VEHICLE_GEAR_DRIVE,
    VEHICLE_GEAR_REVERSE,
    VEHICLE_MODE_SPEED,
    VEHICLE_MODE_STOP,
    VEHICLE_VALID_FRONT_WHEEL_ANGLE,
)


@dataclass(frozen=True)
class AckermannControlIntent:
    """The two control values accepted by ``gazebo_ros_ackermann_drive``.

    The Humble plugin subscribes to ``geometry_msgs/msg/Twist`` for historical
    compatibility.  In this plugin, ``angular.z`` is the requested front tyre
    steering angle in radians, not the vehicle yaw rate used by a differential
    drive plugin.  The ROS node performs the final message construction.
    """

    linear_speed_mps: float
    front_wheel_angle_rad: float


@dataclass(frozen=True)
class GazeboSimControlIntent:
    """控制 Gazebo Sim Ackermann 系统所需的速度和横摆角速度。

    Gazebo Classic 的项目适配器把 ``Twist.angular.z`` 定义为前轮转角，
    而 Gazebo Sim 的原生 Ackermann 系统把同一字段定义为 yaw rate。两者
    都只在这一层转换，安全链和上层车辆命令不感知模拟器差异。
    """

    linear_speed_mps: float
    yaw_rate_radps: float


@dataclass(frozen=True)
class GazeboJointStateLayout:
    """关节状态适配器使用的最小命名布局。

    Classic 的 stock 插件把前轮转向和滚动放在同一个 universal joint；
    Gazebo Sim 的原生 Ackermann 系统则使用独立的转向关节和滚动关节。
    后端只在输入边界选择布局，向上层仍提供同一轮速里程计契约。
    """

    front_left_steering_joint: str
    front_right_steering_joint: str
    rear_left_wheel_joint: str
    rear_right_wheel_joint: str

    @property
    def required_names(self) -> frozenset[str]:
        return frozenset(
            {
                self.front_left_steering_joint,
                self.front_right_steering_joint,
                self.rear_left_wheel_joint,
                self.rear_right_wheel_joint,
            }
        )


CLASSIC_GAZEBO_JOINT_STATE_LAYOUT = GazeboJointStateLayout(
    front_left_steering_joint="front_left_combined_joint",
    front_right_steering_joint="front_right_combined_joint",
    rear_left_wheel_joint="rear_left_wheel_joint",
    rear_right_wheel_joint="rear_right_wheel_joint",
)

GAZEBO_SIM_JOINT_STATE_LAYOUT = GazeboJointStateLayout(
    front_left_steering_joint="front_left_wheel_steering_joint",
    front_right_steering_joint="front_right_wheel_steering_joint",
    rear_left_wheel_joint="rear_left_wheel_joint",
    rear_right_wheel_joint="rear_right_wheel_joint",
)


@dataclass(frozen=True)
class WheelOdometryEstimate:
    """One wheel-derived planar estimate, independent of Gazebo world pose."""

    stamp_ns: int
    x_m: float
    y_m: float
    yaw_rad: float
    speed_mps: float
    yaw_rate_radps: float
    steering_angle_rad: float
    reset_detected: bool = False


class WheelOdometryIntegrator:
    """Integrate rear-wheel speed and front steering into local odometry.

    The input is deliberately limited to joint state samples. No model pose,
    world velocity, or simulator truth is accepted here. This is a P1 local
    odometry adapter; the later state estimator remains responsible for the
    authoritative ``odom -> base_link`` TF.
    """

    def __init__(self, *, wheel_radius_m: float, wheelbase_m: float) -> None:
        if not math.isfinite(wheel_radius_m) or wheel_radius_m <= 0.0:
            raise ValueError("wheel_radius_m must be positive and finite")
        if not math.isfinite(wheelbase_m) or wheelbase_m <= 0.0:
            raise ValueError("wheelbase_m must be positive and finite")
        self.wheel_radius_m = wheel_radius_m
        self.wheelbase_m = wheelbase_m
        self._x_m = 0.0
        self._y_m = 0.0
        self._yaw_rad = 0.0
        self._last_stamp_ns: int | None = None

    def reset(self) -> None:
        """Clear the integration epoch after a simulation clock reset."""
        self._x_m = 0.0
        self._y_m = 0.0
        self._yaw_rad = 0.0
        self._last_stamp_ns = None

    def update(
        self,
        *,
        stamp_ns: int,
        rear_left_velocity_radps: float,
        rear_right_velocity_radps: float,
        front_left_angle_rad: float,
        front_right_angle_rad: float,
    ) -> WheelOdometryEstimate:
        values = (
            rear_left_velocity_radps,
            rear_right_velocity_radps,
            front_left_angle_rad,
            front_right_angle_rad,
        )
        if type(stamp_ns) is not int or stamp_ns <= 0:
            raise ValueError("wheel sample stamp must be a positive integer")
        if not all(math.isfinite(value) for value in values):
            raise ValueError("wheel sample values must be finite")

        speed_mps = self.wheel_radius_m * (rear_left_velocity_radps + rear_right_velocity_radps) / 2.0
        steering_angle_rad = (front_left_angle_rad + front_right_angle_rad) / 2.0
        reset_detected = self._last_stamp_ns is not None and stamp_ns <= self._last_stamp_ns
        if reset_detected:
            self.reset()
        if self._last_stamp_ns is None:
            self._last_stamp_ns = stamp_ns
            return WheelOdometryEstimate(
                stamp_ns,
                self._x_m,
                self._y_m,
                self._yaw_rad,
                speed_mps,
                0.0,
                steering_angle_rad,
                reset_detected,
            )

        dt_s = (stamp_ns - self._last_stamp_ns) / 1_000_000_000.0
        yaw_rate_radps = speed_mps * math.tan(steering_angle_rad) / self.wheelbase_m
        self._x_m += speed_mps * math.cos(self._yaw_rad) * dt_s
        self._y_m += speed_mps * math.sin(self._yaw_rad) * dt_s
        self._yaw_rad = math.atan2(
            math.sin(self._yaw_rad + yaw_rate_radps * dt_s),
            math.cos(self._yaw_rad + yaw_rate_radps * dt_s),
        )
        self._last_stamp_ns = stamp_ns
        return WheelOdometryEstimate(
            stamp_ns,
            self._x_m,
            self._y_m,
            self._yaw_rad,
            speed_mps,
            yaw_rate_radps,
            steering_angle_rad,
            reset_detected,
        )


def to_gazebo_ackermann_intent(
    *,
    longitudinal_mode: int,
    target_speed_mps: float,
    front_wheel_angle_rad: float,
    valid_fields: int,
    gear: int,
) -> AckermannControlIntent:
    """Convert a validated vehicle command to the P1 Gazebo control intent.

    ``validate_vehicle_command`` has already checked enums, signs and limits.
    This function still checks finiteness because it is a public adapter
    boundary and must not manufacture a NaN/Inf actuator command when called
    by an isolated test or a future backend implementation.

    A stop command always straightens the requested steering angle.  That
    makes the safe command deterministic and avoids leaving a steering target
    latched in the simulator while the vehicle is stopped.
    """

    if longitudinal_mode == VEHICLE_MODE_STOP:
        return AckermannControlIntent(0.0, 0.0)
    if longitudinal_mode != VEHICLE_MODE_SPEED:
        raise ValueError("P1 Gazebo adapter only supports speed and stop modes")
    if not math.isfinite(target_speed_mps):
        raise ValueError("target_speed_mps must be finite")
    if not math.isfinite(front_wheel_angle_rad):
        raise ValueError("front_wheel_angle_rad must be finite")
    if target_speed_mps > 0.0 and gear != VEHICLE_GEAR_DRIVE:
        raise ValueError("positive speed requires DRIVE")
    if target_speed_mps < 0.0 and gear != VEHICLE_GEAR_REVERSE:
        raise ValueError("negative speed requires REVERSE")

    # A zero-speed command is a stop at the Gazebo boundary.  Do not preserve
    # an old steering angle when the caller omitted the angle field.
    if target_speed_mps == 0.0:
        return AckermannControlIntent(0.0, 0.0)
    steering = front_wheel_angle_rad if valid_fields & VEHICLE_VALID_FRONT_WHEEL_ANGLE else 0.0
    return AckermannControlIntent(target_speed_mps, steering)


def to_gazebo_sim_intent(
    *,
    linear_speed_mps: float,
    front_wheel_angle_rad: float,
    wheelbase_m: float,
) -> GazeboSimControlIntent:
    """把项目约定的前轮转角转换为 Gazebo Sim 的 yaw rate。

    输入来自已经通过 ``sim_vehicle_backend`` 校验的命令，但这里仍保留
    适配器边界校验。任何非有限值或非法轴距都直接拒绝，调用节点随后
    发布确定性的零输出，避免把坏值传入仿真执行器。
    """

    values = (linear_speed_mps, front_wheel_angle_rad, wheelbase_m)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("Gazebo Sim control values must be finite")
    if wheelbase_m <= 0.0:
        raise ValueError("wheelbase_m must be positive")
    if linear_speed_mps == 0.0:
        return GazeboSimControlIntent(0.0, 0.0)
    yaw_rate = linear_speed_mps * math.tan(front_wheel_angle_rad) / wheelbase_m
    if not math.isfinite(yaw_rate):
        raise ValueError("computed Gazebo Sim yaw rate is not finite")
    return GazeboSimControlIntent(linear_speed_mps, yaw_rate)
