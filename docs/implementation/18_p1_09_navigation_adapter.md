# P1-09 导航领域 Action 适配器

## 本次完成

- 新增 `NavigateToPose` 的纯逻辑 `NavigationAdapterCore`：
  - 校验任务身份、计划引用、地图引用和目标坐标系；
  - 以 `(mission_id, step_id, task_id)` 作为稳定业务键，重复 Goal 只复用终态结果；
  - 同一业务键载荷变化返回 `COMMON/4`；
  - 同时只允许一个 provider 执行，第二个导航 Goal 返回 `COMMON/3`；
  - provider 异常、非法结果和取消/安全停止都收敛为稳定结果。
- 新增 `navigation_executor` LifecycleNode：
  - 通过 `task/navigate_to_pose` 暴露领域 Action；
  - 只消费当前 session、RUNNING 状态和短期 `ExecutionAuthorization`；
  - 不发布车辆命令；轨迹控制器产生的候选命令仍必须经过
    `command_arbiter -> safety_gate -> vehicle_backend`；
  - 纯逻辑默认 provider 明确返回 `MISSION/6：导航 provider 尚未配置，不能冒充完成`；
    ROS 节点已绑定内部 `trajectory/follow` provider，控制器未启动时返回
    `TRANSPORT/1`，不把传输不可用误报成业务未配置；
  - 下游任务 Goal 握手和 Result 等待都有有限时限，取消请求最多发送一次。
- `task_executor` 只把已冻结计划中的 `NavigateStep` 映射到领域 Action：
  - 正确填充嵌套 `RequestContext`，不把 `MessageContext` 错赋给完整请求；
  - 导航失败、取消和安全停止都会收口本地任务终态；
  - 父任务的取消/安全停止意图优先于迟到的下游 Result。
- `system_manager` 的生命周期顺序已纳入 `navigation_executor`：
  `immutable_plan_store -> mission_supervisor -> navigation_executor -> task_executor`。

## 验收结果

- `test_p1_09_navigation_adapter.py`：纯逻辑 7 项通过（身份/坐标系拒绝、默认 provider 失败、成功反馈、幂等、冲突、停止、单活动约束）。
- P1-07 回归：`run_p1_07_supervisor_executor_wire_smoke_wsl.sh` 通过。
- P1-09 原生 ROS2 wire smoke：`run_p1_09_navigation_wire_smoke_wsl.sh` 已验证
  Goal 接收、内部轨迹 provider 不可用时的 `TRANSPORT/1` 和车辆命令边界；纯逻辑
  默认 provider 的 `MISSION/6` 由单元测试覆盖。这只证明契约边界，不代表导航
  provider 已在 Gazebo 或实车上完成闭环。

## 明确未完成

本阶段已经建立导航 Action 到独立轨迹控制器的 ROS 2 边界，但还没有接入 Nav2、
SLAM、局部规划器、真实/仿真车辆 provider，也没有把 Gazebo 传感器和安全链跑成
闭环，因此不能宣称导航成功、车辆运动、J6 性能或赛事指标通过。下一阶段应在
保持本 Action 契约的前提下接入可测量的定位、地图、障碍和车辆反馈，并单独验证
路径、避障、运动学和安全链证据。

感知模型仍由其他成员交付；机械臂/抓取仍只保留未来接口位置，不属于本阶段。
