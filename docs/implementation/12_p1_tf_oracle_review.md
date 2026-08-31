# P1-05 Business TF and independent motion oracle

## Scope

This increment adds only the Gazebo-SIL vehicle state boundaries and an independent validator. It does not add navigation, perception, or mission state logic.

## Frozen runtime relationships

- `sim_vehicle_backend` consumes only `/vehicle/command_authorized` and derives `/sensors/wheel/odometry` from `/vehicle/gazebo/joint_states`.
- `state_estimator_pc` consumes only `/sensors/wheel/odometry` and publishes the business edge `odom -> base_link`.
- `localization_boundary_pc` publishes a provisional identity `map -> odom` edge. It is a replacement boundary for a future localization implementation, not localization itself.
- Gazebo `libgazebo_ros_p3d.so` publishes `/vehicle/gazebo/truth/odometry` only for `kinematic_oracle`. No business node may subscribe to this truth stream.
- `kinematic_oracle` writes diagnostic JSON only. It publishes no control, TF, readiness, or mission state.

## Evidence

Graph audit, ROS domain 191:

- `/clock` has exactly one publisher: `gazebo`.
- `/tf` contains exactly `map -> odom` and `odom -> base_link`.
- `/tf_static` has no publisher.
- No duplicate child parent exists.
- No incompatible QoS pair exists.
- Truth odometry has exactly one subscriber: `kinematic_oracle`.

Vehicle closed loop, ROS domain 193:

- Authorized command, wrong backend session, explicit stop, and TTL expiry all pass.
- Wheel odometry shows vehicle advance.
- `VehicleState.odometry_source` is `gazebo_wheel_odometry`.
- Final backend fault count is zero.

Oracle artifact `/tmp/dg202604_kinematic_oracle.json`:

- 99 samples.
- Maximum position error: `0.02930085098832253 m`.
- Status: `PASS`.
- `publishes_control=false`, `publishes_tf=false`, `publishes_readiness=false`.

## Remaining boundaries

- `map -> odom` is still a provisional identity, not a localization algorithm.
- G-01/G-02 的 world、model、plugin 内容哈希和版本化 P1 参数登记已完成；这些值只
  证明仿真夹具可复现，不代表实体底盘能力。
- G-10 的独立 `mission_supervisor` 和 `MissionControl` 意图入口已闭合；其状态、幂等和
  readiness 边界证据见 `13_p1_05_mission_supervisor_boundary.md`。
- The total `P1_REVIEW_GATE` therefore remains `BLOCKED` because the remaining gates and
  full navigation/task evidence are not complete; this result is not a navigation or
  competition-task completion claim.
