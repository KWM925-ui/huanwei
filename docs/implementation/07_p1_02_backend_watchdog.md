# P1-02 后端与外侧 watchdog 实施记录

## 这一步到底完成了什么

P1-02 只完成执行边界的最小可运行版本：

```text
AuthorizedVehicleCommand  ->  sim_vehicle_backend  ->  vehicle/state + ACK + capabilities
AuthorizedCleaningCommand ->  sim_work_backend     ->  work/state + ACK + capabilities
                                      |
                                      v
                         sim_executor_watchdogs
                         (独立 steady-clock 安全状态)
```

它证明的是“命令进入执行端前会被拒绝，执行端进程失联后不会无限保持最后状态”。它不是 Gazebo 动力学、CAN 驱动、完整安全链、导航或清扫结果验证。

## 已实现的边界

| 部分 | 责任 | 明确不负责 |
| --- | --- | --- |
| `core/backend.py` | 会话、backend session、producer boot、序号、新鲜度、能力字段、ACK 决策和纯逻辑 watchdog | ROS 话题、Gazebo、CAN、任务状态机 |
| `sim_vehicle_backend` | 阿克曼语义的最小速度/停车命令校验；发布车辆状态、ACK、能力 | 加速度模式、动力学、定位、轨迹跟踪、真实制动 |
| `sim_work_backend` | 清扫 enable/mode/刷盘强度和 interlock revision 校验；发布装置状态、ACK、能力 | 清扫效果、容量测量、`CleaningVerification`、机械臂 |
| `sim_executor_watchdogs` | 在 backend 进程外用 steady clock 监视状态流；超时后锁存安全状态 | 替代硬件急停、MCU/VCU watchdog、自动复位 |

正式状态、ACK、能力话题仍分别只有 backend 一个发布者。`sim/executor/*` 只是独立仿真执行器 oracle，不是正式 `vehicle/state` 或 `work/state` 权威。

## 关键拒绝规则

- `run_id`、`channel_session_id` 或 `target_backend_session_id` 不匹配：拒绝。
- `producer_boot_id` 在同一 channel session 中变化：拒绝，不能用旧会话继续动作。
- 命令源时间无效、origin age 超限、`valid_for` 为零或过期：拒绝/过期。
- sequence 重复或回退：拒绝为 `SUPERSEDED`。
- 车辆正负速度与挡位不一致，或字段未在 `valid_fields` 声明：拒绝。
- 作业设备不支持某字段、模式、强度或 interlock revision 不匹配：拒绝。
- watchdog 触发后锁存；迟到状态或 backend 重启不会自动重新使能。

`APPLIED` 只表示 backend 接受并应用了命令，不表示车辆达到目标，也不表示清扫成功。清扫成功仍只能由未来的 `result_verifier` 发布 `CleaningVerification`。

## 当前能力声明

- 车辆最小执行器：`p1_minimal_executor=VERIFIED`；完整阿克曼动力学与实体能力仍是 `DESIGN_ONLY` 或后续 P3 证据。
- 清扫最小执行器：`p1_minimal_sweep_executor=VERIFIED`；`600 mm`、`40 L` 和真实清扫效果仍不能由 P1 仿真宣称通过。
- P1-02 不修改 P1 profile 的 readiness 结论。安全监视器、arbiter、gate、三类租约、传感器、定位、导航和 supervisor 尚未就绪，所以 `can_accept_start/motion_ready/work_ready` 继续为 `false`。

## 可重复入口

在 WSL 2 Ubuntu 22.04、ROS 2 Humble 中运行：

```bash
cd /home/环卫车
bash scripts/run_p1_02_gate_wsl.sh
```

门禁依次执行：契约校验、profile 锁校验、纯逻辑测试、两个 ROS 2 包联合构建、完整 P1 launch、错误 backend session 注入、车辆/作业命令注入、backend kill 和外侧 watchdog 观察。

最近一次结果：

- 纯逻辑测试：`28/28 PASS`；
- 契约校验：`errors=0`；
- 64 个 IDL 与 runtime 联合构建：通过；
- 车辆/作业 backend 生命周期：通过；
- 正式状态和能力唯一发布者检查：通过；
- 错 backend session：零 `APPLIED`；
- vehicle/work 外侧 watchdog：均在各自预算内锁存；
- readiness：仍为拒绝；
- TestSpec：仍为 `41 LINTED / 24 PLANNED / 0 RUNNABLE / 0 EXECUTED`，本门禁不把测试规范升级为赛事功能 PASS。

## 向后看和向前看

向后看：P1-02 依赖 P1-01 提供的唯一 run/session、时钟健康和 Lifecycle 启动顺序；没有这些身份和时间门，backend 不应独立解释命令。

向前看：P1-03 必须在这些正式命令入口之前补齐 command arbiter、safety monitor、safety gate、work interlock 和三条短租约；它们不能另造第二套 backend 写入口。之后 P1-04 再把本轮 ACK、状态、watchdog 触发和故障时间线纳入证据记录。
