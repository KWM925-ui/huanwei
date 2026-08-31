# P1-13 轨迹控制器 ROS 2 边界

## 目的

把导航任务执行和车辆候选命令分成两个独立节点：

```text
task_executor
    -> task/navigate_to_pose (NavigateToPose)
navigation_executor
    -> trajectory/follow (FollowTrajectory)
trajectory_controller
    -> vehicle/command_candidate (VehicleCommandCandidate)
command_arbiter -> safety_gate -> vehicle_backend
```

`navigation_executor` 只拥有任务级 Action 和 session/mission 授权检查；
`trajectory_controller` 才是登记在 `candidate_sources.yaml` 中的
`trajectory_controller` 候选源。这样替换 Gazebo 或真实底盘时，上游导航和
任务规划不需要知道当前后端是哪一种实现。

## 输入与 fail-closed 规则

- `localization/state` 必须属于目标地图、处于 TRACKING，且来源时间已同步；
- `map/state` 必须是当前计划的 map ID/revision/frame/hash，并可用于导航；
- `environment/obstacles` 必须有有效时间质量、有效轮廓和预测覆盖；动态障碍
  缺少速度时不允许继续运动；
- `vehicle/state` 和 `vehicle/capabilities` 必须属于同一个 backend session；
- `mission/state` 必须是当前 mission 的 RUNNING 快照，且
  `ExecutionAuthorization.allowed_sources` 包含 `trajectory_controller`；
- `SafetyPermit` 过期、撤销或 DENY 时停止当前轨迹；
- 整轨安全检查通过后，控制器仍须每周期用最新场景复核实际车辆 footprint；
  跟踪误差包络绑定 `trajectory_guard` 的 clearance，不能按轴距放宽；
- 任一快照缺失或过期都不会被解释成“没有障碍/车辆已到位”。

候选命令使用统一的 `VehicleCommandCandidate`，由节点填充 run/channel、
producer boot、mission/task、backend session、执行授权 ID、来源序号和 50 ms
有效期。节点只发布候选，不创建 `SelectedVehicleCommand` 或
`AuthorizedVehicleCommand`。

## 当前验证状态与边界

2026-08-29 的 P1 Gazebo synthetic fixture 已跑通全部消息源和车辆闭环。导航
探针不仅观察 Action 成功，还要求：candidate 来源为 `trajectory_controller`，
selected 与 authorized 的身份连续，运动命令和最终 STOP 的 APPLIED ACK 同时
匹配授权命令 ID、origin ID 和当前 backend session，Gazebo 收到正向 `cmd_vel`，
轮速里程计实际前进并在结束时归零。

历史同日两次启动尝试分别在 `sim_vehicle_backend`、`sim_work_backend` 出现
`rclpy service_send_response(timeout)`，当时 Goal 前的 lifecycle/readiness 尚未
完成；本轮同一脚本未复现并通过。因此仍需跟踪启动可靠性，但不能把该风险写成
当前导航控制失败，也不能通过放宽 lease、TTL 或安全许可来规避。

连续执行多套独立 Gazebo smoke 时还观察到一次 `/clock` 回零后授权 source
timestamp 超前当前 ROS time `1.82 s`。执行授权按原契约失效并使导航返回
`MISSION/6`；所有进程退出后隔离重跑通过。该失败证明时间质量门保持 fail-closed，
同时暴露测试编排需要隔离仿真时钟世代，不能把它解释成允许未来时间戳的理由。

当前仍未宣称动态障碍避让、真实定位/感知、制动硬件时延、J6 资源、真实 CAN、
实体车指标或赛事最终验收通过。现有地图、定位和空障碍输入均明确属于
`synthetic_fixture`。
