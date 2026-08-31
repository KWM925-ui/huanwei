from __future__ import annotations

import math
import unittest

from dg202604_runtime.core.vehicle_adapter import (
    CLASSIC_GAZEBO_JOINT_STATE_LAYOUT,
    GAZEBO_SIM_JOINT_STATE_LAYOUT,
    to_gazebo_sim_intent,
)


class GazeboSimAdapterTests(unittest.TestCase):
    """验证 Fortress 的 Twist 语义转换和两套关节命名边界。"""

    def test_turning_angle_becomes_yaw_rate(self) -> None:
        intent = to_gazebo_sim_intent(
            linear_speed_mps=0.6,
            front_wheel_angle_rad=0.3,
            wheelbase_m=0.6,
        )
        self.assertAlmostEqual(intent.linear_speed_mps, 0.6)
        self.assertAlmostEqual(intent.yaw_rate_radps, math.tan(0.3), places=9)

    def test_reverse_preserves_kinematic_sign(self) -> None:
        intent = to_gazebo_sim_intent(
            linear_speed_mps=-0.4,
            front_wheel_angle_rad=0.2,
            wheelbase_m=0.6,
        )
        self.assertLess(intent.yaw_rate_radps, 0.0)

    def test_zero_speed_is_a_zero_output_stop(self) -> None:
        intent = to_gazebo_sim_intent(
            linear_speed_mps=0.0,
            front_wheel_angle_rad=0.5,
            wheelbase_m=0.6,
        )
        self.assertEqual((intent.linear_speed_mps, intent.yaw_rate_radps), (0.0, 0.0))

    def test_nonfinite_or_invalid_geometry_is_rejected(self) -> None:
        with self.assertRaises(ValueError):
            to_gazebo_sim_intent(
                linear_speed_mps=math.nan,
                front_wheel_angle_rad=0.0,
                wheelbase_m=0.6,
            )
        with self.assertRaises(ValueError):
            to_gazebo_sim_intent(
                linear_speed_mps=0.2,
                front_wheel_angle_rad=0.0,
                wheelbase_m=0.0,
            )

    def test_sim_layout_keeps_classic_layout_distinct(self) -> None:
        self.assertIn("front_left_combined_joint", CLASSIC_GAZEBO_JOINT_STATE_LAYOUT.required_names)
        self.assertIn("front_left_wheel_steering_joint", GAZEBO_SIM_JOINT_STATE_LAYOUT.required_names)
        self.assertNotEqual(
            CLASSIC_GAZEBO_JOINT_STATE_LAYOUT.front_left_steering_joint,
            GAZEBO_SIM_JOINT_STATE_LAYOUT.front_left_steering_joint,
        )


if __name__ == "__main__":
    unittest.main()
