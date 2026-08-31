# P1 阶段复盘与 Gazebo-SIL 进入门禁

## 1. 这份文件解决什么问题

P1-00 至 P1-04 已经把接口合同、运行时基础设施、安全链和证据记录打好了基础，
但这些工作还不能证明车辆已经能在仿真世界中完成任务。本文件把“可以开始 Gazebo”
拆成一组可检查的条件，避免把节点启动成功误认为系统功能完成。

本文只描述进入下一阶段的门槛，不替代赛事验收，也不把 `LINTED` 或
`NOT_EXECUTED` 的 TestSpec 改成 `PASS`。

## 2. 当前复盘结论

### 已经可以确认

- P1 的 ROS 2 接口、Topic authority、QoS 类别、Lifecycle 责任和 fail-closed 安全链已有基线。
- 车辆命令唯一出口固定为：候选命令 -> `command_arbiter` -> `safety_gate` -> `vehicle_backend`。
- `perception_backend` 和 `vehicle_backend` 的替换边界成立；上层不读取 Gazebo、J6 或 CAN 细节。
- P1-04 能记录运行清单、事件、ROS graph/QoS/TF 快照、故障时间线和 artifact 哈希。
- 车辆 backend 进程故障注入已证明 watchdog 会撤销执行状态并留下证据。

### 还不能确认

- 正式 Gazebo world、阿克曼模型、关节状态、轮速里程计、车辆状态和最小业务 TF 已接入；
  仍没有完整传感器套件、真实定位算法、导航、感知或任务闭环。
- `map -> odom -> base_link` 的 authority 和 truth 隔离已通过图审计，但当前
  `map -> odom` 仍是临时 identity 定位边界，不能冒充定位精度或完整 `T-TF-01` 结论。
- 正式 Gazebo 图审计已确认 `/clock` 唯一发布者为 Gazebo，P1 节点统一
  `use_sim_time=true`；早期 `p1_03_fixture_clock` 证据只保留为历史基础设施烟测。
- `mission_supervisor` 已实现最小任务入口边界：`MissionControl`、唯一
  `MissionState` 发布、执行授权撤销/心跳、幂等键和状态 revision 检查。它仍不包含
  导航、感知或 task executor，因此不能把“入口边界通过”误报成完整任务完成。
- P1 夹具的版本化参数和 world/model/plugin 内容哈希已登记；这些设计值仍不能当成
  实体车最终参数。

当前第一版 Gazebo 夹具烟测已能稳定证明模型和插件加载，输出轮速里程计与关节状态；
它只检查 Gazebo 进程日志，明确输出 `ros_graph_audit=NOT_EXECUTED`，图级结论由独立 graph
audit 提供。2026-08-24 已增加版本化 P1 参数清单，并在每次模型 smoke 中记录 world、
SDF、model.config、参数清单和三个 Gazebo 插件的 SHA-256。因此 G-01 与 G-02 已具备
可定位证据；这些值只代表 P1 仿真夹具，不代表实体底盘能力。

2026-08-24 已在独立 ROS 2 domain `173`、`174` 各完成一次车辆基础闭环回归，且模型
结构烟测通过。两次回归均证明：`AuthorizedVehicleCommand -> vehicle_backend ->
Gazebo Ackermann -> joint states -> gazebo_wheel_odometry -> VehicleState` 链路可重复；
错误 backend session 被拒绝，合法命令、显式停止和 TTL 过期均得到预期 ACK/零命令，最终
无 backend fault。该结果把“车辆适配器基础闭环”从未验证提升为已验证。随后 G-10
边界实现和核心测试完成，证明任务入口确实经过独立 supervisor；但总门禁仍保持
`P1_REVIEW_GATE=BLOCKED`，因为 G-03/G-07 仍是定义或待补完整证据，且导航、感知、
task executor 尚未接入。不能因为 G-10 通过就提前宣称完整 Gazebo-SIL 任务闭环。

## 3. 进入 Gazebo-SIL 的硬门禁

以下任意一项不满足，结论只能是 `BLOCKED`，不能通过降低测试标准来“先跑起来”。

| 门禁 | 必须有的证据 | 不满足时的处理 |
| --- | --- | --- |
| G-01 场景可复现 | 固定 world、模型、插件、随机种子和内容哈希 | 不启动正式性能/功能验收 |
| G-02 阿克曼模型冻结 | 版本化 URDF/SDF、轴距、轮距、轮径、转角和限制参数 | 不宣称 `T-KIN-01` 可运行 |
| G-03 差速基线隔离 | 明确标记为 `software_chain_only`，不进入车辆动力学结论 | 只能做消息、安全链和任务接口烟测 |
| G-04 唯一时钟 | `/clock` 只有 `gazebo_sim_clock_pc` 一个生产 authority，节点统一 `use_sim_time=true` | 撤销 readiness 和运动租约 |
| G-05 业务 TF 闭环 | `map -> odom` 由定位边界发布，`odom -> base_link` 由状态估计发布；Gazebo truth 不进业务 TF | TF 测试保持 `NOT_EXECUTED` |
| G-06 真实车辆状态来源 | `vehicle_backend` 输出带 source stamp 的统一 `VehicleState` 和 wheel odometry | 不允许用 world pose 冒充轮速里程计 |
| G-07 安全链接线 | backend 只能订阅 `vehicle_command_authorized`，故障时 watchdog 停车 | 不允许导航直连 backend |
| G-08 独立 oracle | oracle 与被测规划/控制实现分离，能检查运动学、轨迹误差和 truth 隔离 | 结果只能作调试信息 |
| G-09 证据完整 | run manifest、原始记录、事件时间线、QoS/TF/clock 审计、指标和哈希齐全 | 运行记为 `INVALID` 或 `BLOCKED` |
| G-10 任务入口边界 | `MissionControl` 请求进入独立 `mission_supervisor`；上位机不改任务状态 | 只能测试基础设施，不能测试任务完成 |

## 4. 差速与阿克曼的兼容策略

项目最终车辆是阿克曼模型，因此正式模型、控制器和验收都必须以阿克曼约束为准。
差速模型只允许作为早期软件验证夹具，验证以下内容：

- Topic、Service、Action、session 和 lifecycle 是否正确连通；
- 命令仲裁、安全门、watchdog 和 evidence recorder 是否按预期工作；
- 任务状态与车辆 backend 的替换边界是否保持不变。

差速夹具不得用于证明以下内容：

- 最小转弯半径、阿克曼转角、倒车轨迹或轮胎/制动性能；
- `T-KIN-01`、覆盖路径可行性、实体车辆尺寸指标；
- J6 或真实底盘的控制性能。

进入正式运动学测试前，必须把 `VehicleCapabilities` 与版本化模型绑定，控制器以
曲率 `kappa` 和轴距 `L` 计算转角 `delta = atan(L * kappa)`，并对转角、转角速度、
速度、加速度和制动进行限幅。控制器内部可以保留差速适配器，但不能把差速命令字段
泄漏到上层接口。

## 5. Gazebo-SIL 的最小实施顺序

1. 固定并登记阿克曼车辆模型和 Gazebo world；先只发布 `/clock`、传感器原始数据、
   wheel odometry 和车辆状态。
2. 实现 `robot_state_publisher`、状态估计边界和最小 TF 审计；确认 truth 只给 oracle。
3. 让现有 `vehicle_backend` 接收唯一授权命令，并把仿真车辆状态反馈回统一接口。
4. 接入独立 oracle 和 evidence recorder，先完成运动学、时钟、TF、故障注入测试。
5. 在入口边界已闭合的基础上，再接入感知、定位、规划和 task executor，最后才测试覆盖清扫任务。

这意味着下一步不是马上写导航或大模型，而是先完成 Gazebo 的“车辆、时钟、TF、backend、
oracle”最小闭环。

## 6. 通过标准

当且仅当 G-01 至 G-10 都有可定位的证据，且基础回归测试通过，项目才从
`P1_REVIEW_GATE=BLOCKED` 变为 `P1_REVIEW_GATE=OPEN_FOR_GAZEBO_SIL`。
打开门禁只代表可以开始 Gazebo-SIL 基础闭环，不代表赛事要求已经完成。
