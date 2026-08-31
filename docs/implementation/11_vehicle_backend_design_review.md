# `vehicle_backend` 设计审核稿

状态：待共同确认。本文不是实现代码，也不把未验证的行为写成已完成。

## 1. 这一步的目标

`vehicle_backend` 是车辆执行层唯一适配器。上游只给它一条已经通过
`command_arbiter -> safety_gate` 的授权车辆命令；它把命令转换为 Gazebo
或真实底盘接口，并把执行状态反馈成统一的 ROS 2 消息。

本节点不负责任务状态机、路径规划、定位、业务 TF，也不接受第二套绕过安全链的命令。

## 2. 已经由现有合同锁定的内容

| 项目 | 已锁定决定 | 依据 |
|---|---|---|
| 正式输入 | `vehicle/command_authorized`，类型 `AuthorizedVehicleCommand` | topic manifest |
| 正式执行入口 | 只有 `safety_gate -> vehicle_backend` | 架构基线与 topic manifest |
| 正式状态 | `vehicle/state`，类型 `VehicleState` | topic manifest |
| 正式确认 | `vehicle/command_ack`，类型 `VehicleCommandAck` | topic manifest |
| 能力声明 | `vehicle/capabilities`，类型 `VehicleCapabilities` | topic manifest |
| 原始轮速里程计 | `sensors/wheel/odometry`，类型 `nav_msgs/msg/Odometry` | topic manifest |
| TF 权限 | 不发布 `map -> odom` 或 `odom -> base_link` | `tf_authority.yaml` |
| 仿真真值 | 只能给独立 oracle，不能伪装成业务里程计或业务 TF | P1 Gazebo 门禁 |
| 超时 | 使用 steady clock；命令过期后进入安全停车 | QoS 与后端合同 |
| 重启 | 新建 backend session；拒绝旧命令；不能自动恢复运动 | lifecycle profile |

## 3. 本轮建议采用的最小行为

### 3.1 输入与会话

1. 只订阅 `vehicle/command_authorized`。
2. 通过 `transport/session_state` 取得当前 `run_id`、`channel_session_id`。
3. 每个授权命令必须同时匹配：当前运行会话、当前 backend session、执行授权 ID、
   safety permit ID、readiness lease ID、生产者 boot ID、递增 sequence 和有效期。
4. 不订阅 `vehicle/command_selected`、候选命令或上位机意图；这些消息不能直接驱动车辆。
5. 命令重复、sequence 回退、session 不匹配、时间无效或 TTL 已耗尽时，只发布拒绝/过期 ACK，
   不向执行器发送运动命令。

### 3.2 状态机

| 状态 | 含义 | 是否允许发运动命令 |
|---|---|---:|
| `DISABLED` | 节点未激活、会话无效、外部 watchdog 未就绪或刚重启 | 否 |
| `READY` | 会话、能力、watchdog 和时钟均有效，但尚未收到有效运动命令 | 否 |
| `EXECUTING` | 最近一次授权命令已接收并正在执行 | 是 |
| `STOPPING` | 命令过期、收到停止命令或上游授权撤销，正在发送零运动命令 | 仅允许安全停车 |
| `FAULT` | 时钟回退、执行器异常、Gazebo 插件失联或 watchdog 触发 | 否，且锁存 |

从 `FAULT` 回到 `READY` 必须经过显式生命周期/复位流程，不能靠收到一条新命令自动恢复。

### 3.3 Gazebo P1 适配映射（建议方案）

P1 使用现有 Ackermann 插件的 `geometry_msgs/msg/Twist` 输入。Humble 插件
把 `angular.z` 解释为前轮转角，而不是差速底盘的偏航角速度：

- `LONGITUDINAL_SPEED`：`linear.x = target_speed_mps`；
- 有效前轮角 `delta`：`angular.z = delta`；
- `STOP` 或 `target_speed_mps == 0`：`linear.x = 0`、`angular.z = 0`；
- 不把 Gazebo world pose 读取后当作业务 `VehicleState` 或 `wheel_odometry`；
- 插件输出的轮速里程计只进入 `sensors/wheel/odometry`，随后由 `state_estimator` 负责业务
  `odom -> base_link`。

这里的 `Twist` 字段映射只是 P1 的 Gazebo 控制适配，不代表真实底盘最终 CAN 字段。真实底盘
仍需复用同一 `AuthorizedVehicleCommand`，在 `vehicle_backend` 的另一实现中完成 CAN 映射。

### 3.4 输出

- `vehicle/state`：报告当前实际速度、前轮角、档位、停止状态、能力可用性、backend session、
  最近接受/应用命令 ID、里程计来源、数据年龄和故障列表。
- `vehicle/command_ack`：至少覆盖 `ACCEPTED`、`APPLIED`、`EXPIRED`、`REJECTED`、`SUPERSEDED`。
- `vehicle/capabilities`：声明轴距、控制坐标系、速度/转角/制动边界和支持的档位/停止模式。
- `sensors/wheel/odometry`：只发布由四个关节状态积分得到的原始里程计，不发布业务 TF。

P1 特别关闭 Gazebo Ackermann 插件自己的 odometry 输出，因为 Humble 插件源码使用
`model_->WorldPose()` 和 `model_->WorldLinearVel()`，那是仿真真值，不是轮速传感器观测。

## 4. 必须由我们共同确认的 6 个选择

请逐项确认“同意”或提出修改。没有确认的项目不会写入实现：

1. **唯一输入是否确定为 `vehicle/command_authorized`？**
   建议：同意，禁止 backend 直接接收候选命令和上位机命令。
2. **P1 是否采用上面的 `Twist` 角速度换算？**
   建议：同意，公式只作为 Gazebo 适配，真实 CAN 映射另行实现。
3. **命令过期时是否进入 `STOPPING`，连续发送零命令直到 watchdog 接管？**
   建议：同意；零命令发送周期沿用 50 Hz，超时后由外部 watchdog 最终停车。
4. **Gazebo 插件的轮速里程计是否作为 `sensors/wheel/odometry` 唯一来源？**
   建议：同意；world pose 只给 oracle。
5. **`FAULT` 是否锁存，必须显式 Lifecycle reset 才能恢复？**
   建议：同意，防止节点重启后无意自动运动。
6. **`VehicleState` 的 `drive_available/steering_available/brake_available` 是否在 P1
   只表示 Gazebo 适配器和 watchdog 可用，不宣称真实底盘能力？**
   建议：同意；真实能力以 P3 的 `VehicleCapabilities` 和 CAN 自检为准。

## 5. 本节点明确不做的事情

- 不保存任务状态机；
- 不决定开始、暂停、恢复、返航是否允许；
- 不发布任何业务 TF；
- 不把 Gazebo 真值注入规划、定位或感知；
- 不绕过 `command_arbiter`、`safety_gate` 或外部 watchdog；
- 不把 P1 仿真结果写成实体车 40 L、600 mm、换滤网等指标已验证。

## 6. 确认后的实现顺序

1. 先补一个纯 Python 的命令到执行意图适配器，不依赖 ROS/Gazebo；
2. 为会话切换、TTL、重复序列、停止和故障锁存补单元测试；
3. 接入 `vehicle/command_authorized`、`vehicle/state`、ACK、能力和轮速里程计；
4. 接入 Gazebo `cmd_vel`，完成一次可重复的前进、转向、停止烟测；
5. 用独立 oracle 检查 Ackermann 运动学和真值隔离；
6. 把结果写入 evidence recorder，并重新评估 `P1_REVIEW_GATE`，不提前宣称闭环通过。
