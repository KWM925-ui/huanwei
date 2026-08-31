# P1-10 确定性阿克曼导航基线

## 本次完成

- 新增纯逻辑模块 `dg202604_runtime.core.ackermann_navigation`，不导入 ROS 2，
  不读取 Gazebo 世界真值，也不直接发布车辆命令。
- 以轴距、最大前轮转角、转角速度、速度、加速度、减速度和采样周期组成
  `AckermannLimits`，与 P1 Gazebo 夹具参数保持同一组默认值。
- 以带起终姿态的三次 Hermite 曲线生成确定性的前进轨迹；每个轨迹点包含
  平面位姿、速度、前轮转角和曲率，并计算路径长度和执行时长。
- 轨迹生成阶段拒绝无效位姿、零长度曲线、切线退化和超过最大前轮转角的目标。
- 新增 `AckermannCommandController`，把轨迹点转换为统一的
  `VehicleMotionCommand` 领域值；停车使用显式 STOP 命令，不用零速伪装。
- 新增 `AckermannNavigationProvider`，明确要求以下三项都已接入才允许返回成功：
  1. 当前定位位姿来源；
  2. 轨迹与障碍/通行性约束的安全检查器；
  3. 轨迹执行器及其终态反馈。

## 验收结果

`test_p1_10_ackermann_navigation.py` 的 7 项纯逻辑测试通过，覆盖直线轨迹、
超转角拒绝、命令字段映射、显式停车、缺少安全检查器/执行器时拒绝成功、
以及完整 provider 成功路径。

已有纯逻辑回归除 `test_p1_07_authorization.py` 外通过。该测试依赖已生成的
ROS 2 `dg202604_interfaces` Python 类型；当前 Windows Python 环境没有 source
工作区生成物，因此该项必须在原生 ROS 2 Humble 构建后复跑，不能把环境缺失算作
功能通过或失败。

## 有意未完成

- 尚未把 provider 注入 `navigation_executor`：当前节点默认仍使用
  `UnavailableNavigationProvider`。原因是定位、局部障碍安全检查和轨迹控制器的
  ROS 2 实现尚未闭合，提前接入会把“有轨迹”误报成“车辆已安全执行”。
- 尚未实现 SLAM、全局覆盖规划、动态障碍预测、FIRI 安全走廊或真实垃圾识别。
- 尚未宣称 Gazebo 导航闭环、J6 性能或赛事指标通过。

## 下一接入点

1. 由 `vehicle_state_tf`/定位边界提供当前 `map` 坐标系下的 `PlanarPose`，并定义
   失效和时钟过期行为。
2. 用局部障碍/高度图实现 `trajectory_guard`，至少检查车体包络、曲率、道路边界
   和动态障碍预测；检查失败必须返回不可达或安全停止。
3. 用独立轨迹控制器实现 `TrajectoryExecutor`，其输出只形成
   `trajectory_controller` 候选，继续经过
   `command_arbiter -> safety_gate -> vehicle_backend`。
4. 在 Gazebo 中完成路径跟踪、避障、停车和故障注入证据后，才将 provider 绑定到
   ActionServer。

## 与外部研究采用记录的关系

本基线落实了 `docs/implementation/19_external_research_adoption.md` 中的共同原则：
每个导航目标都绑定可执行轨迹。FIRI 仍是后续安全走廊对照候选，EPIC 仍等待大地图
压力测试，Trajectory Waypoint 的扩散模型和 OccAnyScene 感知模型均未被引入。
