# P1-04 证据记录实施记录

## 这一阶段做什么

P1-04 不负责让车运动，也不负责判断任务成功。它只把一次运行中“发生了什么”记录下来，方便回放、审计和故障定位。记录器是被动观察者，不发布命令、readiness、permit，也不参与 Lifecycle 控制。

当前实现为 `evidence_recorder`，记录：

- `run_manifest.json`：profile、配置版本、配置 hash、记录器 run ID、记录范围和关闭状态；
- `events.jsonl`：带 wall/steady/ROS 三种时间、topic、消息类型、ROS wire hash、大小和有界 JSON 摘要；
- `ros_graph_qos_snapshot.json`：节点、topic、publisher/subscriber、类型、GID 和 QoS 快照，同时单独列出 `/tf`、`/tf_static`；其中 `manifest_audit` 按当前 profile 的具体 publisher binding 审核端点，区分 `PASS`、`NOT_OBSERVED`、`TYPE_MISMATCH` 和 `AUTHORITY_MISMATCH`，`qos_compatibility` 汇总实际 publisher/subscriber 对；
- `fault_injection_timeline.json`：故障注入事件的预留文件；本次基础烟测只记录了 `planned` harness 入口，没有杀进程、断链或改变参数；这不是实际故障注入验证；
- 关闭时把上述非 manifest artifact 的 SHA-256 写回 `run_manifest.json`。

记录器只订阅 P1 已登记的低速状态、安全、授权、ACK、TF、clock、watchdog 和 raw diagnostics 流。大带宽原始传感器不在本轮记录器中，后续 P1-06/P2 需要使用 rosbag 或等价原始记录方案。

## 验证结果

执行：

```text
bash scripts/run_p1_04_evidence_smoke_wsl.sh
```

结果：

```text
p1_04_evidence_smoke=PASS
p1_04_event_count=3600
p1_04_graph_topics=40
p1_04_launch_errors=0
```

本次证据目录为 `/tmp/dg202604_p1_04_evidence/artifacts`。最终 manifest 为 `CLOSED`，`dropped_events=0`，4 个 artifact 均有 SHA-256。图审计覆盖冻结清单的 41 个 endpoint：当前已运行的 P1 节点链路按 active-profile publisher binding 通过；26 个端点为当前阶段尚未启动或尚未实现，明确记为 `NOT_OBSERVED`。烟测使用 `p1_03_fixture_clock` 发布 `/clock`，因此 `/clock` 的生产绑定 `gazebo_sim_clock_pc` 被记录为 `AUTHORITY_MISMATCH`，这是夹具身份差异，不代表 QoS 或时钟通信失败；正式 Gazebo 场景应使用生产绑定名重新验证。

QoS 汇总包含 68 个实际 publisher/subscriber 对，`incompatible_pair_count=0`；TF 记录为 `NO_TF_OBSERVED`，因为当前 P1 尚未启动 TF 发布者。

同时回归通过：

- Python/纯逻辑测试：`47 passed`；
- contract validator：`errors=0`；
- P1-02 runtime smoke：`PASS`；
- P1-03 runtime smoke：`PASS`，8 个 Lifecycle 节点为 `ACTIVE`，车辆/作业授权仍为 `0`。

## 证据边界

本阶段只能证明“记录器能生成可校验的运行证据”，不能证明：

- 正式 Gazebo 场景、导航、感知或任务闭环已经通过；
- 故障注入用例已经执行；
- TF authority、QoS 兼容性或安全停车指标已经通过正式 TestSpec；
- J6-HIL、CAN、实车和实体指标已经验证。

因此 `T-TRACE-01`、`T-TF-01` 仍保持原有 `PLANNED/LINTED` 和 `NOT_EXECUTED` 状态，不擅自升级为赛事 PASS。

## 下一步

下一项可重复验证是：

```text
bash scripts/run_p1_04_vehicle_fault_smoke_wsl.sh
```

它只杀掉本次测试启动的 `sim_vehicle_backend`，然后检查独立 watchdog 是否在证据中留下 trip 并将执行器置为 inactive；它不代表全部故障矩阵已经完成。后续仍需补充工作后端、时钟暂停、旧 session、TF duplicate、断链和清除/复位策略，并在正式 TestSpec、场景、oracle、样本量和独立审计条件齐备后，才执行并升级对应测试状态。

车辆后端故障烟测已执行并通过：

```text
p1_04_vehicle_fault_observed=PASS
p1_04_vehicle_watchdog_trip_count=1
p1_04_vehicle_executor_active=False
p1_04_vehicle_fault_timeline=PASS
```

该结果只证明“车辆后端丢失 -> 独立 watchdog 锁存安全态”这一条路径；它没有证明恢复、复位、工作后端或其他故障类型。

## P1 Gazebo-SIL 车辆闭环回归（2026-08-24）

在修复启动日志缓冲导致的误报、并将错误 backend session 的探针发送改为短窗口重试后，使用
独立 ROS 2 domain `173` 和 `174` 各执行一次完整回归，均通过：

```text
p1_gazebo_command_probe=PASS
wrong_backend_session_rejected=True
authorized_command_ack_applied=True
backend_cmd_vel_forward_and_steering=True
wheel_odometry_vehicle_advance=True
explicit_stop_zero_command=True
ttl_expiry_ack_and_zero_command=True
vehicle_state_source=gazebo_wheel_odometry
backend_faults_at_end=0
p1_gazebo_sil_probe=PASS
```

模型结构烟测同时通过：

```text
p1_gazebo_model_smoke=PASS
clock_authority_process=gazebo_ros_init
gazebo_truth_odometry=DISABLED
wheel_joint_source=/vehicle/gazebo/joint_states
truth_tf_publisher=disabled_by_model_plugin
```

这组证据证明的是 P1 Gazebo 车辆适配器的可重复基础闭环：授权命令经过 backend 到达
Ackermann 插件，车辆由关节状态驱动并产生轮速里程计，过期/停止进入零命令安全态。它不证明
导航、定位、感知、任务状态机、J6-CAN、实体车或赛事实体指标已经完成；正式 TF authority、
Gazebo graph/QoS 审计和任务入口仍需后续独立测试。
