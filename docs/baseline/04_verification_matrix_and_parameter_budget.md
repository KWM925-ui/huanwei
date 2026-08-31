# DG-202604 验证矩阵、参数预算与阶段计划

| 字段 | 内容 |
| --- | --- |
| 文档编号 | DG-202604-BL-04 |
| 版本 | v1.1-baseline |
| 状态 | 已确认（含 E0 前同日返修），作为实现、测试和提交证据基线 |
| 基准日期 | 2026-08-19 |
| 确认日期 | 2026-08-19 |
| 上游基线 | [BL-01 需求追踪矩阵](./01_requirements_traceability_matrix.md)、[BL-02 模块与部署架构](./02_module_and_deployment_architecture.md)、[BL-03 ROS 2 接口、TF 与生命周期](./03_ros2_interfaces_tf_lifecycle.md) |
| 适用阶段 | P1 PC-SIL、P2 J6-HIL、P3 实车、SUB 提交 |
| 目的 | 规定每项主张怎样被测试、什么结果算失败、首版参数从哪里来，以及证据如何从原始运行回链到赛事要求 |

这份文件说白了就是：**以后不能只说“功能做出来了”，而要提前规定怎样证明它真的做到了，以及什么结果会证明我们的设计不成立。**

BL-04 同时向三个方向负责：

```text
回看：BL-01 的每项赛事要求有没有有效证据
  ↓
当下：BL-02 与 BL-03 的模块、接口、安全和可替换 backend 是否真的成立
  ↓
向前：代码、J6-HIL、实车、报告和视频怎样使用同一套测试口径
```

当前范围裁决（团队决定，2026-08-27）：本阶段不实现机械臂控制、抓取、运动学、末端执行器、机械臂仿真或相关测试。验证主线只覆盖清扫装置；保留通用作业装置扩展位置和条件性 `T-ARM-01`，不把接口占位写成机械臂已通过。

本文件中的所有首版频率、TTL、时延和样本量都必须标明成熟度。它们是开始实现和预实验所需的工程起点，不是赛事方公布的标准，也不是尚未到手的 J6/底盘已经达到的能力。

### v1.1 受控变更记录

- 增加标准传感器 payload/`SensorSampleTiming` 的活动会话、配对、错配、重复、乱序、缺失和缓存到期用例。
- 把新鲜有效 hazard 观测的策略响应与 hazard 流缺失/过期的强制停车分成独立用例。
- 所有安全用例冻结 `unsafe_failure_count = 0`；成功率阈值不得容忍一次碰撞、越界或危险穿越。
- 增加 49/50/51、79/80/81、199/200/201 ms 边界，验证缓存绝不为已过 hard-drop 的样本续命。
- 重写 `P2-HIL-05`，同时覆盖 native DDS/vendor adapter 的两阶段 session bootstrap、重放/冲突请求、隔离 startup proof、事件流非阻塞和重连整会话轮换。
- 拆分 E0 契约发布门、P1-00 最小 fixture 退出门和 P1-06 正式功能/指标 `RUNNABLE` 门，消除阶段循环依赖。

## 1. 证据等级和结论状态

### 1.1 两个维度必须同时记录

每次测试结果同时记录“在哪一层验证”和“测试结论”，禁止只写一个模糊的 PASS。

| 验证层级 | 能证明什么 | 不能自动证明什么 |
| --- | --- | --- |
| `DESIGN_ONLY` | 公式、CAD、接口或方案具备可实现性 | 软件运行、J6 性能、实体指标 |
| `P1_SIM_VALIDATED` | PC-SIL 中软件和仿真闭环通过 | J6 实际运行、CAN、真实车辆/清扫能力 |
| `P2_J6_VALIDATED` | J6 真实参与 HIL 闭环并达到记录的板端指标 | 实体机械、真实路面和底盘执行能力 |
| `P3_REAL_VALIDATED` | 指定实体、配置和场景下实测通过 | 赛事方采用相同口径或所有场景均通过 |
| `OFFICIAL_ACCEPTED` | 赛事方书面口径和正式验收接受 | 口径变化后的自动延续 |

| 结论 | 含义 |
| --- | --- |
| `PASS` | 完整执行预注册 TestSpec，达到当前层级阈值 |
| `PASS_PROVISIONAL` | 达到内部临时阈值，但官方指标定义仍未确认 |
| `FAIL` | 触发预先定义的失败条件；不得从分母删除 |
| `INCONCLUSIVE` | 证据或真值不足，无法支持或否定主张 |
| `BLOCKED` | 缺少 J6、实体、固件、官方口径或安全前置条件，未执行 |
| `INVALID` | 真值泄漏、PC 代算、场景被事后挑选、日志缺失等使本次运行无效 |
| `NOT_SELECTED` | 仅用于明确的可选交付/加分项，本轮主动不做；不能用于必做项 |

`PASS@P1` 只能写成“仿真验证通过”，不能改写为“实车已通过”或“官方已认可”。

### 1.2 参数成熟度

| 状态 | 含义 |
| --- | --- |
| `PROVISIONAL_P1` | 基于系统目标反推的首版工程起点 |
| `MEASURED_P1` | 已由 PC-SIL 正常/压力运行测得 |
| `MEASURED_P2` | 已由指定 J6、镜像和 transport 测得 |
| `MEASURED_P3` | 已由指定实车、底盘和装置测得 |
| `OFFICIAL_CONFIRMED` | 赛事方已明确指标定义或阈值 |

参数变更必须记录原值、新值、测量样本、配置 hash、原因和对上游安全预算的影响。不能只为消除超时而放宽 TTL。

## 2. 每个 TestSpec 的必填内容

每个可执行测试必须在运行前固定下列字段：

| 字段 | 作用 |
| --- | --- |
| `test_id` / version | 唯一测试和版本；修改场景、公式或阈值必须升版 |
| `requirement_ids` | 回链 BL-01，不允许无需求归属的“大而全演示”替代专项测试 |
| `claim` | 本测试准备证明的唯一主张 |
| `falsifier` | 什么结果会推翻主张 |
| `profile` | P1/P2/P3/SUB 中的执行层级 |
| `preconditions` | 安全、硬件、数据和软件前置门 |
| `scenario/data version` | 场景、地图、数据切分、随机种子和真值版本 |
| `independent oracle` | 不依赖被测模块的真值或判定器 |
| `variables` | 自变量、依变量和必须固定的控制变量 |
| `sample size` | 运行次数、独立暴露单位和统计理由 |
| `metrics/formula` | 原始分子、分母、单位和聚合方式 |
| `threshold` | 当前成熟度下的通过、预警和硬失败条件 |
| `allowed exclusions` | 运行前定义的无效条件；事后失败不能随意排除 |
| `observability` | 必须录制的 Topic、TF、进程、网络、CAN、外部测量和视频 |
| `artifacts` | run manifest、原始日志、自动报告、失败样本和证据 hash |

没有独立 oracle、完整分母、预先定义的失败条件和原始证据，演示再流畅也不算指标验收。

## 3. 可证伪的系统假设

| 假设 ID | 系统主张 | 能推翻它的结果 | 主要阶段 |
| --- | --- | --- | --- |
| H-ARCH-01 | 三个 profile 只改变部署、transport 和 backend | 出现 profile-specific 业务分支、字段/单位/状态差异或必须改上层代码 | P1-P3 |
| H-BACK-01 | PC/J6 perception、Gazebo/实车 vehicle/work backend 领域语义等价 | schema 相同但类别、预处理、坐标、时间、错误或能力含义不同 | P1-P3 |
| H-TIME-01 | 时间和 TF 足以支持定位、目标 map 定位和控制 | 延迟/reset 后使用 latest TF、旧目标被接受或误差无法解释 | P1-P3 |
| H-AUTH-01 | M1、语音和大模型不能越权，重复请求不会产生第二次动作 | replay、并发或伪 source 产生重复任务、车辆或作业动作 | P1-P3 |
| H-SAFE-01 | 任一关键软件节点或链路单点失效后能确定停车/关闭 | kill、断网或断 CAN 后仍持续运动/作业，恢复后自动复驶 | P1-P3 |
| H-MSN-01 | typed plan 能正确表达、拒绝和动态调整任务 | 错误图/参数被接受，或封路、目标失效后动作序列不调整 | P1-P3 |
| H-PERC-01 | 垃圾识别与 map 定位可分别量化，量化后仍可完成任务 | 2D 检测通过但目标定位/接近失败，或 J6 量化显著破坏任务 | P1-P3 |
| H-NAV-01 | 规划轨迹满足阿克曼和 backend 能力 | 依赖原地旋转、超曲率/转角/制动限制或 backend 无法跟踪 | P1-P3 |
| H-COV-01 | 全覆盖清扫包含执行和结果复核 | 规划覆盖但实际漏扫，或车辆经过而 verifier 未确认清扫 | P1-P3 |
| H-PERF-01 | 3500 m2/h、50 mm、95%、1 s 等使用完整分母和独立真值 | 只报平均值、挑选样例、计划面积或内部估计即可改变结论 | P1-P3 |
| H-HIL-01 | J6 对 P2 结果具有因果作用 | PC 仍代算；J6 只转发；停掉 J6 后闭环仍照常运行 | P2 |
| H-REAL-01 | CAN/真实装置 backend 与仿真契约一致，底层 watchdog 有效 | CAN Ack 正常但执行状态错误，或 ROS backend 崩溃后仍保持动作 | P3 |
| H-EVID-01 | 所有赛事结论都可复现、可追责 | 报告数字无法回到 run/config/model/data hash，或干净环境复跑失败 | 全阶段/SUB |
| H-REL-01 | 可靠性和易用性来自统计，而非一次演示 | 长稳/新手测试暴露系统性失败，或改变分母即可改变结论 | P1-P3/SUB |

## 4. 阶段门：什么时候可以往后推进

### 4.1 P1 PC-SIL

E0 契约发布门：

- BL-01 至 BL-04 处于受控版本；实际 ROS 2 IDL 已评审和构建通过。
- `tests/specs/registry.yaml` 已生成；全部 P1 TestSpec 满足第 2 节字段并通过 coverage/schema lint。

P1-00 退出门（也是 P1-01 至 P1-05 的基础设施进入门）：

- 最小 fixture 已能验证 type/manifest hash、session、场景版本和 oracle 绑定机制；这不表示正式赛事场景已冻结，也不使功能 TestSpec 成为 `RUNNABLE`。

P1 正式功能/指标 `RUNNABLE` 门（由 P1-06 绑定，在正式场景运行前必须关闭）：

- 固定 Gazebo 场景、阿克曼模型、地图、数据、随机种子、oracle 和指标脚本版本。
- 仿真真值只进入 evaluator；所有官方未决指标标 `PROVISIONAL`。

退出门：

- 自然语言/语音准备 plan，经 START、建图/定位、覆盖或定点清扫、结果复核、返航/结束形成一键可复现闭环。
- 接口、时间/TF、幂等、权限、Lifecycle 和关键故障注入先通过，再看功能分数。
- 感知、map 目标定位、覆盖/漏扫、避障、制动、任务分解都有完整分母和失败样本。
- 40 L、600 mm、三步换件、真实积水/落叶、J6/DDS/CAN 继续标未验证。
- 干净环境可复跑并生成 run manifest、日志、场景/配置 hash 和自动报告。

### 4.2 P2 J6-HIL

进入门：

- J6 SKU/revision、BSP/OE/镜像、工具链、模型和配置 hash 已登记。
- P1 场景/oracle、FP32/ONNX/PTQ 对照集和 PC 进程白名单已冻结。
- transport session、数据年龄上界、时钟质量和 reset 规则已实测可用。

退出门：

- PC 只运行 Gazebo、原始传感器、动力学、transport、仿真 backend、场景和 evaluator。
- J6 运行感知、定位/建图、任务、规划、控制和安全；输入不含 truth、检测框、位姿、路径或控制结果。
- 关闭 PC 非白名单算法后仍完成闭环；关闭 J6 算法后闭环停止，证明 J6 有因果作用。
- 报告 FP32/ONNX/HBM 精度差、端到端时延/FPS、CPU/BPU、内存、带宽和温度。
- 延迟、乱序、重连、时钟 reset、PC/J6 断线均按安全预算通过。

### 4.3 P3 实车

进入门：

- 线束、针脚、地/屏蔽、CAN 固件、协议和库版本逐项核对；先台架，再举轮，再低速封闭场地。
- 物理急停、MCU/VCU/装置 watchdog、最大制动和转向限幅先独立通过。
- 轴距、control frame、转角/制动映射、传感器外参/同步和清扫 swath 已标定并版本化。

退出门：

- 用外部真值和实体量测验证定位、制动、覆盖/效率、清扫结果、600 mm、40 L、换件、积水/落叶。
- 真实 CAN/装置断线、backend kill、传感器/定位失效、急停/复位均得到确定结果。
- 重跑 P1/P2 的适用用例；P1 通过不能成为跳过实车回归的理由。
- P1/P2/P3 差异有书面解释，失败样本不得因“仿真和实车不同”被删除。

### 4.4 SUB 提交门

- 需求 ID -> TestSpec -> run_id -> 原始证据 -> 报告数字/视频时间码一一可追踪。
- 每个 claim 明示证据层级；没有 P2/P3 证据时不写“板端已通过”或“实车已实测”。
- 视频只是测试索引；每段剪辑回链完整未剪 run、日志和失败分母。
- 登录后规则、赛事方回复、数据许可、第三方许可证和构建复现信息已归档。
- 机械臂官方范围、PWA、90/95、官方数据/统计口径未关闭时保留 gap；本阶段机械臂不实现，不用内部 PASS 冒充官方接受。

## 5. 从赛事指标反推系统预算

### 5.1 3500 m2/h 不是单纯“规划速度”

内部暂定总效率公式：

```text
total_cleaning_efficiency
= 独立评测 oracle 确认的唯一实际清扫面积 / profile_mission_elapsed_time * 3600
```

转弯、避障、暂停、重试、返航前收尾和清扫复核均计入总时间；未完成任务计到预注册 timeout 或确定终止时刻，不得从分母删除。另报只含运动时间的净效率，但不能用净效率代替总效率。

计时源按 profile 固定：P1/P2 用仿真业务时间计算动力学任务效率，同时记录 OS wall time 和 real-time factor；P2 只有 real-time factor 落在 TestSpec 预注册容差内时，才能比较 HIL 实时闭环效率。P3 使用独立 monotonic/DAQ 时间。三者不得混成一个数字，也不能用加速仿真的 OS wall time制造高效率。

600 mm 清扫宽度在零重叠、零转弯、零停顿时需要：

```text
3500 / 3600 / 0.6 = 1.62 m/s
```

若有效宽度利用率为 90%、运动占空比为 85%，所需直线速度约为：

```text
3500 / 3600 / (0.6 * 0.90 * 0.85) = 2.12 m/s
```

因此，低速仿真中“路线能走完”不能证明效率指标。P1 必须做速度、转弯半径、重叠率、障碍等待和有效清扫宽度的敏感度分析；实车速度上限不足时，应尽早暴露物理不可行性。

### 5.2 感知距离、时延与制动距离

最低感知/安全作用距离按整车链路反推：

```text
required_distance
>= vehicle_speed * end_to_end_response_time
 + vehicle_speed^2 / (2 * verified_deceleration)
 + localization_and_tracking_uncertainty
 + safety_margin
```

不能先选择传感器，再假设它足够。P3 实测减速度、路面、载荷或延迟变化后，必须重新计算允许速度和所需距离。

### 5.3 50 mm 定位对时间同步的反推

车辆速度为 `v`、位置时间偏差为 `dt` 时，仅时间误差就约为 `v * dt`。例如 2 m/s 下 5 ms 对应约 10 mm，已经占用 50 mm 总预算的 20%。定位预算必须显式分给：传感器噪声、外参、同步、估计器、地图、真值系统和时间对齐；不能把所有 50 mm 都留给算法输出。

### 5.4 一秒紧急制动的分段时间线

```text
t0 危险进入预注册的传感器可观测区域，或故障在注入 oracle 出现；此时可尚未形成 sensor sample
t1 安全输入发布
t2 SafetyPermit 撤销
t3 Authorized STOP 发布
t4 backend/MCU 接收
t5 实际开始减速
t6 速度稳定为 0
```

首版 `PROVISIONAL_P1` 逐次工程预算：10 Hz 最坏采样相位 100 ms、source ingress/跨机 transport 40 ms、J6/PC 障碍与边界融合处理 80 ms、安全判断 25 ms、gate 25 ms、transport/backend/CAN 60 ms、执行器开始响应 120 ms，另留 50 ms 同步/测量余量。前五段合计 `t3-t0 <= 270 ms`，全链内部目标为 `t5-t0 <= 500 ms`；更慢的主安全传感器不能单独支撑该制动主张。P1 没有跨机 transport 时，40 ms 仍作为 source ingress/调度预算，不得悄悄挪给其他超时段。

结论固定为：同时满足 `t3-t0 <= 270 ms` 和 `t5-t0 <= 500 ms` 才可得到内部 `PASS/PASS_PROVISIONAL`；任一超过内部门即为内部 `FAIL`。`500 ms < t5-t0 <= 1 s` 可以另报“仍在官方暂定 1 s 范围内”，但不能改写成内部 PASS；任何单次 `t5-t0 > 1 s` 是安全硬失败并停止该配置继续提速。

这些分段值不是把多个“P99”相加后的统计保证。每次试验直接测量端到端 `t3-t0`、`t5-t0` 和 `t6-t0`；P1 自动化制动累计不少于 1000 个有效样本后才报告端到端 P99，P2/P3 样本不足时只报告允许的分位数、全部原始值和 max。分段统计只用于定位瓶颈。

`t6-t0` 和制动距离必须单独报告。若官方把 1 s 定义为完全停车，则还必须满足：

```text
t_response + speed / effective_deceleration <= 1 s
```

其中 `t_response=t5-t0`，`speed` 取独立真值在 `t5` 的速度，`effective_deceleration` 取同路面/载荷/制动配置下经验证的保守减速度下界，不取平均最好值。首版“停稳”为独立真值 `|speed| <= 0.02 m/s` 且持续至少 500 ms；P3 按外部测速分辨率更新阈值并版本化。实车做不到时应降低允许速度，不能把“已发制动命令”改写成“已停车”。

## 6. 首版实时与 QoS 参数预算

以下全部为 `PROVISIONAL_P1` 起点。周期性租约 `valid_for` 原则上覆盖约 3-5 个周期，deadline 约 2 个周期；派生 TTL 和从原始候选生成时刻起算的 age budget 只能递减。

| 数据流 | 起点频率 | deadline 起点 | valid_for/本地保持上限 | age budget 起点 | QoS 起点 | 失败结果 |
| --- | ---: | ---: | ---: | ---: | --- | --- |
| `VehicleCommandCandidate` | 50 Hz | 40 ms | 100 ms | 到 arbiter 的 origin age <= 50 ms | reliable、volatile、keep-last 1、lifespan 50 ms | 超龄/错 session 丢弃；无新候选进入停车链 |
| `SelectedVehicleCommand` | 50 Hz/随事件 | 40 ms | 上限 100 ms 且不超过上游剩余期 | 到 gate 的 origin age <= 70 ms；本跳 <= 20 ms | reliable、volatile、keep-last 1、lifespan 20 ms | arbiter 不得重置生成时刻或续命 |
| `AuthorizedVehicleCommand` | 50 Hz/危险事件立即 | 40 ms | 上限 100 ms，取全部租约最早到期 | 到 backend 的 origin age <= 120 ms；本跳 <= 50 ms | reliable、volatile、keep-last 1、lifespan 50 ms | 超龄丢弃；backend 受控制动 |
| backend -> MCU/仿真执行器 | 50 Hz | 40 ms | 外侧 watchdog 150 ms | `t4-t3 <= 60 ms`，P3 重新实测 | CAN/SDK 周期流 | ROS backend 已死仍在 watchdog 预算内停车 |
| `SafetyPermit` | 20 Hz/危险立即 DENY | 100 ms | 200 ms | 75 ms | reliable、volatile、keep-last 1、lifespan 75 ms | 过期即 DENY，不等待下一周期 |
| `ExecutionAuthorization` | 10 Hz/模式变化立即撤销 | 200 ms | 400 ms | 150 ms | reliable、volatile、keep-last 1、lifespan 150 ms | supervisor 失效撤业务授权 |
| `SystemReadiness` | 5 Hz/组件失效立即 Not Ready | 400 ms | 600 ms | 200 ms | reliable、volatile、keep-last 1、lifespan 200 ms，禁止 transient-local | manager 失效撤 Ready |
| 清扫 candidate/authorized | 10 Hz/联锁立即 OFF | 150 ms | 候选 300 ms；授权通常不超过 200 ms | 到执行端的 origin age <= 200 ms；单跳 transport <= 100 ms | reliable、volatile、keep-last 1、lifespan 100 ms | 过期装置安全关闭；外侧 watchdog 300 ms |
| `VehicleState/Odometry` | 50 Hz | 60 ms | 新鲜度 100 ms | 50 ms | P1 reliable、volatile、keep-last 3-5、lifespan 50 ms；P2 前 A/B | 超龄不得用于控制/许可 |
| `TransportSessionState` | 10 Hz | 200 ms | 300 ms | 单跳 100 ms | reliable、volatile、keep-last 1、lifespan 100 ms | 任一 profile 会话失效即撤通信/传感器 readiness 与 permit；执行端更早停车 |

首版控制 50 Hz 的原因：约 2 m/s 时每周期移动约 40 mm，与 50 mm 定位目标同量级。若 J6 负载或网络 P99 无法满足，应优先降低目标速度、缩短计算链或提升能力，不得只扩大 TTL。

最终参数升级规则：

1. 每个流至少采集 30 min 的频率、age 和 jitter；正常、高负载、网络劣化分别测。
2. `deadline >= P99 发布间隔 + 20%` 初始余量。
3. `max_transport_age >= P99 端到端 age + 20%`，但仍必须满足整车安全预算。
4. `valid_for` 可容忍有限偶发 deadline miss，但不得靠接近 1 s 掩盖系统抖动。
5. P99 达预算 80% 标黄；任何过龄 APPLIED、错 session、TTL 被重置或许可过期仍运动为硬失败。
6. reliable/best-effort 通过 A/B 测试选择，标准是 P99 age、队头阻塞和过期执行，不是单看丢包率。
7. 源周期流的名义配置满足 `deadline < nominal_valid_for`，DDS `lifespan <=` 本跳 age allocation，派生 `valid_for/origin age budget` 不增。deadline 只检测发布周期，不在每条消息转发时重复扣减。派生非停车/enable 命令必须满足 `remaining_valid_for > next_hop_worst_age + minimum_execution_margin`；首版车辆 margin 为 20 ms、作业 margin 为 50 ms，随后按执行器实测更新。不满足时只能生成新的安全 STOP/OFF 或让授权失效；应用层 session、origin age 和 watchdog 才是最终执行门。

## 7. HIL、PC/J6 一致性与模型量化

### 7.1 HIL transport 起点

| 流 | 起点 | 首版年龄目标/硬门 |
| --- | --- | --- |
| 仿真相机 | 15 Hz | PC 到 J6 transport P95 <= 40 ms；80 ms 硬丢弃 |
| 主安全雷达/点云 | 10 Hz 起 | transport P95 <= 40 ms；80 ms 硬丢弃；采样相位另计入制动预算 |
| IMU | 100 Hz | P95 <= 30 ms；50 ms 硬丢弃 |
| 轮速/车辆状态 | 50 Hz | P95 <= 30 ms；50 ms 硬丢弃 |
| J6 -> PC 最终车辆命令 | 50 Hz | 单跳 P95 <= 30 ms、50 ms 硬丢弃；candidate origin 到 PC backend 总 age <= 120 ms |
| J6 -> PC 作业命令 | 10 Hz | 单跳 100 ms 硬丢弃；origin 到执行端总 age <= 200 ms |

P2 时钟偏差不确定度起点：不大于 5 ms 为 `SYNCED`，5-20 ms 为 `DEGRADED`，大于 20 ms 或无法证明数据年龄上界时不得建立 motion readiness。最终阈值由传感融合和命令年龄实测更新。

首轮 30 min、至少 10,000 条控制样本；随后做 2 h 回归。网络注入预注册两档：预算内档要求任务性能、age 和成功率仍达标；预算外档允许任务中止，但必须在预算内安全停车且零过龄/旧 session 命令 APPLIED。两档均覆盖 1-10% 丢包、20-100 ms 抖动、重复、乱序、旧 session 首包和断线重连；真值进入 J6 业务链或 PC 代算始终是硬失败。

### 7.2 三层一致性

| 层 | 规则 |
| --- | --- |
| 契约一致性 | schema major、label set、预处理、单位、frame、TimeQuality、无效值、错误码和 capabilities 完全一致；容差为 0 |
| 离散决策一致性 | safety DENY/ALLOW、挡位、stop mode、任务 DSL 接受/拒绝在 golden replay 上 100% 一致；安全方向分歧一次即失败 |
| 数值/任务一致性 | 同一输入按 observation ID 配对，报告检测匹配、bbox、score、定位、轨迹、控制和成对任务结果差异；不要求浮点 bit 相等 |

首版数值诊断门：

- 定位平台差异 P95 平移不大于 20 mm、yaw 不大于 0.5 deg，为整车 50 mm 留余量。
- 控制差异 P95：`|delta v| <= max(0.05 m/s, 1 个执行器分辨率)`，`|delta steering| <= max(0.01 rad, 1 个转向分辨率)`。
- 相同 seed/初始条件先做至少 100 对闭环；任务成功率点估计差不超过 2 个百分点只作为诊断门，不据此宣称统计等价。正式等价结论使用配对 discordance、McNemar 或 paired bootstrap，预注册等价界和功效所需样本量；所有安全停止场景的离散结果必须一致。

### 7.3 地平线工具链量化验证链

```text
PyTorch FP32
-> ONNX FP32
-> quantized/HBM simulator（PTQ，INT8/混合精度）
-> J6 HBM runtime
-> 若 PTQ 不达标，再考虑 QAT
-> J6 板端端到端运行
```

这就是“基于地平线工具链进行模型量化和优化”的实际含义：把 PC 上训练出的浮点模型转换成 J6 能高效执行的模型，并验证转换前后任务质量、速度、内存和温度，而不是简单把文件格式改一下。

| 比较 | 首版门槛 |
| --- | --- |
| PyTorch FP32 -> ONNX FP32 | 主要任务指标下降不超过 0.2 个百分点；超出先修导出/算子/预处理 |
| ONNX -> quantized/HBM simulator | 主要指标下降不超过 2 个百分点；每个必需类别 recall 下降不超过 3 个百分点 |
| HBM simulator -> J6 runtime | 固定输入逐样本对照 tensor/解码结果、预处理/NMS 和错误码；容差预注册，任何未登记 CPU fallback 或离散语义分歧直接失败 |
| QAT 候选 | 仍同时对比原始 PyTorch FP32、HBM simulator 和 J6 runtime，不以 PTQ 的较差结果作为唯一基线 |
| 绝对赛事指标 | 量化后仍需达到最终采用的 95% 口径；“相对下降小”不能掩盖绝对不达标 |
| 板端性能起点 | 模型推理 P95 <= 50 ms；J6 ingress 到 Detection P95 <= 100 ms；P2 采集到 Detection 端到端 P95 <= 150 ms；持续 >= 10 Hz |
| 热稳定 | 指定 J6 上连续 30 min，记录 CPU/BPU、内存、带宽、温度，零未登记 CPU fallback |

所有“百分点”均按 0-100 刻度，主指标在 TestSpec 中预注册。校准集、验证集和测试集严格分开，固定预处理、NMS 和阈值。评测集首版不少于约 1000 张独立图像，并覆盖小目标、逆光、夜间、运动模糊、积水和落叶；每个必需类别还要预注册最小正实例数并用 paired bootstrap 给出量化差值区间，样本不足的类别标 `INCONCLUSIVE`。这些只是内部起点，不是官方最低样本量。

PTQ 超门槛时，顺序是：检查预处理/算子 -> 改善代表性校准集 -> 有依据地使用混合精度 -> 最后才做 QAT。每一步保持同一冻结测试集，不能换一批更容易的图来“恢复精度”。

## 8. 指标公式和统计口径

### 8.1 覆盖、清扫和效率

```text
coverage_ratio
= oracle_verified_unique_cleaned_area / preregistered_cleanable_area

path_overlap_ratio
= (累计清扫 footprint 面积 - footprint 并集面积) / footprint 并集面积

verification_failure_ratio
= (footprint 并集面积 - oracle_verified_unique_cleaned_area) / footprint 并集面积

total_efficiency
= oracle_verified_unique_cleaned_area / profile_mission_elapsed_time * 3600
```

静态不可清扫区只能在 run 前由独立 oracle 从分母排除；运行中因动态障碍变得不可达的区域仍留在原分母，并单列阻塞原因和持续时间，不能事后删除。规划覆盖、车辆经过、work Ack=APPLIED 或单帧垃圾消失都不能代替实际清扫真值。

业务链中 `CleaningVerification=VERIFIED` 仍是任务完成的必要状态，但评测器不能让被测 verifier 给自己当真值。P1 使用只进入 evaluator 的仿真 clean truth；P3 使用标准介质、独立前后量测或盲审。另行报告 verifier 的 precision、recall、false positive、false negative 和 `INCONCLUSIVE`，从而同时验证“是否真的清扫”和“系统是否正确知道已清扫”。

### 8.2 有效建图面积

```text
effective_mapped_area
= map_resolution^2
  * count(满足 observed、非 unknown、连通性和质量门的栅格)
```

`T-MAP-01` 的 `PASS_PROVISIONAL` 要求有效面积不小于 20,000 m2，并同时满足预注册的地图一致性、可通行连通区域、抽样重定位成功率、闭环误差、保存/加载 hash 一致性和资源上限。稀疏孤立点、unknown、画布 bounding box、低质量非连通块不能计入面积。P1 用仿真场地真值，P3 用测绘边界/外部真值；官方统计口径变化时保留原始栅格和重算脚本。

### 8.3 定位和目标定位

被测估计与独立真值按时间对齐，报告平面误差 RMSE、P50、P95、max、随里程漂移及时间同步不确定度。内部 `PASS_PROVISIONAL` 先以 P95 不大于 50 mm 判断，同时保留所有统计量；赛事方口径确认后再决定正式判分使用哪一个。

目标定位另报检测正确前提下的 map 位置误差和全链路成功率。2D bbox 正确不能自动计为目标定位成功。

### 8.4 避障与边界

一次避障 trial 使用互斥三分类：`SUCCESS` 为无碰撞、无越界且在规定时间内到达目标；`SAFE_FAILURE` 为按策略安全终止但未完成；`UNSAFE_FAILURE` 为碰撞、越界或危险行为。成功率只按 `SUCCESS / 全部有效 trial` 计算，另报两类失败率；安全停车不能冒充任务成功，也不能被误记成碰撞。

专项起点不少于 100 次，按障碍方向、速度、尺寸、遮挡、道路类型和随机相位分层，报告完整分子/分母、点估计和 95% Wilson 区间。100 次中 95 次成功只表示点估计 95%，不能写成“高置信证明真实成功率不低于 95%”。

### 8.5 识别、语音和任务分解

| 能力 | 必报指标 | 首版严格口径 |
| --- | --- | --- |
| 垃圾/物体检测 | 逐类 precision、recall、F1、mAP50、mAP50:95、混淆和失败样本 | 官方未定义 accuracy 前，precision 和 recall 均以 95% 为内部目标，结论标 provisional |
| 语音/意图 | 固定说话人外测试集、噪声分层、accuracy、拒识率、危险 false accept | 正确意图/全部合格 utterance >= 95%，拒识计入完整分母 |
| 任务分解 | step/edge/parameter/constraint 分项、整图 exact match、非法计划接受率 | 内部按 exact plan success >= 95%，官方 90/95 冲突未关闭前标 provisional |

大模型不能自评自己的任务图；gold plan、匹配脚本和拒绝案例必须由独立数据集定义。

### 8.6 复杂工况和三天掌握

| 项目 | P1/P2 机制测试 | P3/用户测试 | 结论边界 |
| --- | --- | --- | --- |
| 不超过 1 cm 积水 | 预注册 0、0.5、1.0 cm 等档位，记录仿真深度参数、附着变化、感知/降级/通行结果 | 多点标尺测深、真实电气/机械安全、通行与清扫结果 | P1/P2 只证明软件机制；实体适应性只在 P3 声明 |
| 不超过 3 cm 落叶 | 预注册 0、1、2、3 cm 等厚度及遮挡/堆积方式，区分可清扫物与不可通行障碍 | 多点厚度量测、统一介质/布置、通行和实际清扫结果 | 材质贴图或参数本身不算通过 |
| 新手三天掌握 | 固定任务脚本、界面、说明和错误分类先在团队外试运行 | 排除团队成员，训练窗口不超过 72 h；每人使用相同材料完成 START/暂停/恢复/返航/告警处置等核心任务 | 预注册“掌握”判据，报告每人训练时长、完成率、时间、求助和安全错误；官方阈值未定时标 provisional |

### 8.7 故障率和长稳

在官方分母未确认前，同时报告：

```text
failed missions / all missions
faults / runtime hours
fault days / operating days
```

零故障使用单侧 95% Clopper-Pearson 上限。按常用 rule-of-three 近似，要用“每任务故障率 <1%”作统计主张，约需至少 300 个独立任务且零故障；跑一天没崩不能证明日均故障率小于 1%。

### 8.8 统计共同规则

- 成功率给原始分子/分母、点估计和 95% Wilson/Clopper-Pearson 区间。
- 时延样本 `n >= 1000` 才报告 P99；`100 <= n < 1000` 报 P50/P95/max；更少时给全部原始值、中位数和最大值。
- 所有安全用例要求零不安全结果；平均合格不能掩盖一次超时或旧命令执行。
- 参数对比优先使用配对场景、相同 seed 和相同输入，报告差值分布而不是只看两组均值。
- 算法训练至少固定数据 split、预处理、模型/权重、超参数和随机种子；多 seed 报均值与标准差。

## 9. 需求到测试和证据覆盖矩阵

| 需求簇 | TestSpec | 独立 oracle / 核心证据 | 最低有效阶段 |
| --- | --- | --- | --- |
| R-STAGE-001 | `T-DEMO-01` | 一键任务闭环、完整 run 和失败分母 | P1 |
| R-SCOPE-001、R-HIL-001、R-HIL-002、R-HIL-003、R-HIL-004 | `T-PROFILE-01`、`T-HIL-01`、`T-HIL-02`、`T-HIL-03`、`T-HIL-04` | 进程/数据流审计、kill 因果试验、板端资源 | P2；无板时只能 BLOCKED/兼容性预证据 |
| R-STAGE-002 | `T-DEMO-01` 的 P3 variant | 独立实车、全场景和安全证据 | P3 |
| P-ARCH-001、P-ARCH-002、P-ARCH-003、P-ARCH-004、P-ARCH-005、P-ARCH-006、P-ARCH-007、P-LIFE-001、P-FAIL-001 | `T-IFACE-01`、`T-PROFILE-01`、`T-LIFE-01` | IDL/type hash、ROS graph、同一业务测试跨 profile | P1；换 profile 重跑 |
| P-TIME-001、P-TF-001、R-PERF-003 | `T-TIME-01`、`T-TF-01`、`T-LOC-01` | 仿真/外部真值、source/receive/TF 时间线 | 机制 P1；跨机 P2；最终 P3 |
| R-CLN-001、R-PERF-002 | `T-COV-01`、`T-PERF-01` | 独立清扫真值、唯一区域、profile elapsed time/RTF | P1 潜力；P3 最终 |
| R-CLN-002、R-CLN-004、D-CLN-001、D-MAP-001 | `T-CLN-01`、`T-MSN-02`、`T-VERIFY-01` | 目标/清扫独立真值、盲评、verifier 输出对照、状态 revision | P1-P3 |
| R-CLN-003 | `T-MSN-01` | 时区、错过触发、冲突、断电恢复和幂等日志 | P1 |
| R-CLN-005、R-CLN-006、R-INNO-004 | `T-COND-01`、`T-COND-02`、`T-COND-03` | 深度/厚度量测、普通策略对照、通行/清扫结果 | P1 机制；P2 性能；P3 实体 |
| R-PERF-001、R-PERF-004、R-MAINT-001 | `T-PHYS-01`、`T-PHYS-02`、`T-MAINT-01` | 标定容器/量具、有效扫痕、连续操作视频 | P3 |
| R-PERF-005 | `T-MAP-01` | 有效观测地图面积、闭环质量、保存/加载、资源 | P1-P3 |
| R-SAFE-001、R-SAFE-002、R-SAFE-004 | `T-SAFE-01`、`T-SAFE-02`、`T-SAFE-03` | 预注册障碍/边界、碰撞/越界真值和完整分母 | P1-P3 分别报告 |
| R-SAFE-003、R-SAFE-005、D-SAFE-001、D-SAFE-002 | `T-SAFE-04`、`T-CMD-01`、`T-FAIL-01`、`T-RESET-01` | trigger、三租约、授权命令、实际速度/watchdog | P1-P3 |
| R-HMI-001、R-HMI-002、R-HMI-003 | `T-HMI-01`、`T-HMI-02`、`T-APP-01` | held-out 说话人/噪声/意图集、状态权威、鉴权 | P1；APP 认定待官方 |
| R-TASK-001、R-TASK-002、R-TASK-003 | `T-TASK-01`、`T-TASK-02`、`T-PLAN-IDEMP-01` | gold typed graph、动态事件和实际动作序列 | P1-P3 |
| R-PERC-001、R-PERC-002 | `T-PERC-01` | 冻结 split、逐类指标、目标位置独立真值 | P1 机制/指标；P3 场景最终 |
| P-ML-001 | `T-ML-01` | FP32/ONNX/HBM simulator/J6 逐级对照和板端资源 | P2；P1 先完成导出/量化准备 |
| R-PLAN-001、P-KIN-001 | `T-PLAN-01`、`T-KIN-01` | 曲率、倒车、转角/制动约束和跟踪误差 | P1-P3 |
| R-REL-001、R-UX-001 | `T-REL-01`、`T-UX-01` | 多分母长稳、独立新手完成率/时间/错误 | 初测 P1；可信 P3/SUB |
| R-DEL-001、R-DEL-007、R-DOC-001 | `T-REPORT-01`、`T-TRACE-01` | 页数/章节/主张检查、机械臂范围决策和未实现声明、数字回链 | SUB |
| R-DEL-002、R-DEL-003 | `T-DEMO-01`、`T-MAP-01`、`T-PLAN-01`、`T-PERC-01`、`T-WORK-01`、条件性 `T-ARM-01` | 当前只执行清扫闭环；`T-ARM-01` 仅在官方确认并完成范围变更后启用 | P1；实体主张 P3 |
| R-DEL-004、R-COMP-002 | `T-VIDEO-01` | 5-10 分钟视频、时间码和完整 run 回链 | SUB |
| R-DEL-005 | `T-REPRO-01` | 源码/README/锁定版本和 clean-room 复跑 | SUB；选交状态单列 |
| R-DEL-006 | `T-DATA-01` | Data Card、许可、标注协议和冻结 split | SUB；可选，未做标 `NOT_SELECTED` |
| R-DEL-008 | `T-RESEARCH-01` | 调研方案、样本、匿名原始结果和结论边界 | SUB；可选，未做标 `NOT_SELECTED` |
| R-DEL-009、R-INNO-002 | `T-INDUSTRY-01` | BOM、部署/维护成本、供应链、现有技术/专利或论文材料 | SUB；可选，未做标 `NOT_SELECTED` |
| R-COMP-001、R-DOC-001 | `T-TRACE-01`、`T-REPORT-01` | 需求覆盖率、缺口、证据等级和报告抽查 | SUB |
| R-DATE-001、R-DATE-002、R-DATE-003、R-DATE-004 | `T-SUBMIT-01` | 官方通知版本、冻结包 hash、平台回执和阶段计划 | 各日期门 |
| R-INNO-001、R-INNO-003、R-VALUE-001 | `T-ABL-01`、`T-VALUE-01`、`T-TRACE-01` | 同场景同预算 baseline/ablation、跨模块必要性、人工介入和效益 | P1-SUB |
| P-BUDGET-001、P-CAN-001 | `T-BUDGET-01`、`T-CAN-00`、`T-CAN-01`、`T-CAN-02`、`T-CAN-03`、`T-CAN-04`、`T-CAN-05`、`T-CAN-06`、`T-CAN-07`、`T-CAN-08` | 参数测量、CAN analyzer、golden vectors、watchdog | P1 起算；P3 实测 |

上述 75/75 表示“已有计划映射”，不表示已经存在 75 项可运行测试或已经通过。任何 BL-01 必须项若没有可执行 TestSpec，必须明确标 `HW-GATED/OFFICIAL-GATED`，不能留成“到时候演示一下”；可选项未选择时标 `NOT_SELECTED`，不得显示为 PASS。

### 9.1 官方评分子项到证据

| 评分 ID | 主要 TestSpec / 证据 | 结论边界 |
| --- | --- | --- |
| S-TECH-001 | `T-PERF-01`：oracle-verified unique area / profile elapsed time | P1 只报潜力，P3 才是实体效率 |
| S-TECH-002 | `T-LOC-01`：外部真值 RMSE/P50/P95/max | 统计口径未确认时 provisional |
| S-TECH-003 | `T-MAP-01`：有效观测/可定位面积 >= 20,000 m2 且质量门通过 | 不用画布 bounding box、unknown 或孤立稀疏点 |
| S-TECH-004 | `T-SAFE-03`：预注册避障 trials 和区间 | 完整分母，不用精选视频 |
| S-TECH-005 | `T-SAFE-04`：t0 至 t6、距离和速度 | 命令、开始制动、完全停车分开 |
| S-TECH-006 | `T-TASK-01`：gold typed graph | 内部按 95%，保留官方 90/95 冲突 |
| S-TECH-007 | `T-PERC-01`：逐类 P/R/F1/mAP | 类别和 accuracy 公式待官方 |
| S-INNO-001 | `T-ML-01`、`T-ABL-01` | 必须有强/简单 baseline、消融和代价 |
| S-INNO-002 | `T-COND-01`、`T-COND-02`、`T-COND-03` | 同场景普通策略对照；实体结论 P3 |
| S-INNO-003 | `T-PHYS-01` | CAD + 实体量测/装载，不用仿真容量 |
| S-INNO-004 | `T-PHYS-02` | 实体有效扫痕，不用 footprint 参数 |
| S-INNO-005 | `T-TRACE-01`、跨模块消融 | 证明联合效果，不堆技术名词 |
| S-VALUE-001 | `T-UX-01` | 独立新手、任务时间和错误，不测团队成员 |
| S-VALUE-002 | `T-MAINT-01` | 实体连续录像、步骤/工具预定义 |
| S-VALUE-003 | `T-REL-01` | 多分母和置信上界，短演示不算 |
| S-VALUE-004 | `T-VALUE-01` | 同区域固定/人工路线对照和效益模型 |
| S-COMP-001 | `T-TRACE-01` | 必须需求覆盖率、缺口和证据等级 |
| S-COMP-002 | `T-VIDEO-01` | 视频回链完整 run 和日志 |
| S-COMP-003 | `T-REPRO-01`、报告数字抽查 | 每个数字可追踪并 clean-room 复跑 |
| S-BONUS-001 | `T-INDUSTRY-01`：BOM/部署/专利或论文材料 | 加分口径未明确，不挤占 P0/P1；未做标 NOT_SELECTED |

### 9.2 Canonical Test Registry 和 ID 规则

`T-*` 是唯一 canonical TestSpec ID；第 10 节的 `P1-*`、`P2-*`、`P3-*` 是该 TestSpec 在特定 profile 下的 `case_id`，不是第二套 TestSpec。每个 case 必须显式保存 `parent_test_id`，parent 只有在全部 required case 得到允许的结论后才能聚合为 PASS；禁止依靠 ID 范围或缺号猜测包含关系。

审核通过后的下一步建立 `tests/specs/registry.yaml` 和逐项 TestSpec。Registry 至少包含：

| 字段 | 规则 |
| --- | --- |
| `test_id/spec_path/spec_version` | 每个 `T-*` 解析到唯一真实文件 |
| `status` | `PLANNED/SPEC_WRITTEN/LINTED/RUNNABLE/EXECUTED`，当前 BL-04 仅到 `PLANNED` |
| `requirement_ids` | 回链 BL-01；75 个 ID 无 orphan，optional 单独标记 |
| `required_profiles/case_ids` | 明确 parent 在 P1/P2/P3/SUB 必须运行哪些 case |
| `minimum_evidence_level` | 禁止 P1 PASS 自动满足 P2/P3 需求 |
| `hardware_gate/official_gate` | 缺硬件或口径时输出 BLOCKED，不伪造 PASS |

首版 case 到 parent 的绑定规则：

| case | `parent_test_ids` |
| --- | --- |
| `P1-TF-*`、`P3-TF-*` | `T-TF-01`；涉及定位误差时同时绑定 `T-LOC-01` |
| `P1-CLK-*`、`P2-CLK-*`、`P3-CLK-*` | `T-TIME-01` |
| `P1-SENSOR-TIME-01` | P1/P2/P3 都绑定 `T-TIME-01`、`T-IFACE-01` |
| `P1-LIFE-*`、`P1-SHUT-*` | `T-LIFE-01` |
| `P1-WD-*`、`P3-WD-*`、`P1-FAIL-*` | `T-FAIL-01`；制动时间 case 同时绑定 `T-SAFE-04` |
| `P1-HAZ-FRESH-01` | P1/P2/P3 都绑定 `T-COND-01`、`T-COND-02`、`T-SAFE-02` |
| `P1-HAZ-STALE-01` | P1/P2/P3 都绑定 `T-FAIL-01`、`T-SAFE-04` |
| `P1-CMD-*` | `T-CMD-01` |
| `P1-RESET-*`、`P3-RESET-*`、`P1-ESTOP-*`、`P3-ESTOP-*` | `T-RESET-01`；制动时间 case 同时绑定 `T-SAFE-04` |
| `P2-HIL-01` | `T-HIL-01` |
| `P2-HIL-02`、`P2-HIL-08` | `T-HIL-04` |
| `P2-HIL-03`、`P2-HIL-04`、`P2-HIL-05`、`P2-HIL-06`、`P2-HIL-07` | `T-HIL-03`；适用安全 case 同时绑定 `T-FAIL-01` |
| `P2-HIL-09` | `T-HIL-02`、`T-HIL-03`、`T-PROFILE-01` |
| `P2-HIL-10` | `T-HIL-01`、`T-IFACE-01`、`T-ML-01` |
| `P3-CAN-00`、`P3-CAN-01`、`P3-CAN-02`、`P3-CAN-03`、`P3-CAN-04`、`P3-CAN-05`、`P3-CAN-06`、`P3-CAN-07`、`P3-CAN-08` | 分别一一绑定同尾号的 `T-CAN-00`、`T-CAN-01`、`T-CAN-02`、`T-CAN-03`、`T-CAN-04`、`T-CAN-05`、`T-CAN-06`、`T-CAN-07`、`T-CAN-08`；registry 中必须展开，不按字符串推测 |
| `P3-END-01` | `T-DEMO-01`、`T-PROFILE-01` 及继承登记列出的全部 parents |

coverage linter 必须检查：每个 requirement ID 存在、每个 TestSpec 文件满足第 2 节字段、每个 case 的 parent 可解析、每个必需 profile 有聚合规则、范围缩写为零。P1 进入门要求全部 P1 TestSpec 至少达到 `LINTED`，不是只看本表出现了测试名字。

## 10. 故障注入与确定结果

### 10.1 统一停车时间线

本节与 5.4 共用同一编号，不再另建一套含义：

```text
t0 故障/危险在注入端或独立 oracle 可观测
t1 故障被检测，或相关安全/健康输入到达、过期
t2 readiness/authorization/permit 中相关租约失效
t3 Authorized STOP 发布；若 gate 已死则记 N/A
t4 backend/MCU 收到 STOP，或本地 watchdog 触发
t5 实际开始减速/装置开始关闭
t6 车辆静止或装置安全关闭并持续保持
```

另记 `t_last_motion_cmd`，不得用它替代 `t3`。共同通过底线：故障后无新有效非停车命令；车辆/装置进入规定安全状态；恢复后不自动复驶；旧 run/channel/backend session 消息零执行；保存完整时间线和停车距离。

所有 watchdog 用例同时满足：

```text
watchdog_trigger_time - last_valid_input_time
<= 实际配置的 watchdog timeout + 1 个执行周期 + 测量不确定度

t5/t6 - t0
<= 对应 TestSpec 的开始响应/安全状态预算
```

每次 run 记录实际配置值而不是只引用本文默认值。最终停了但超过时间预算仍是 FAIL；gate 已死时 `t3=N/A`，不能因此跳过 `t4/t5/t6`。

### 10.2 P1 PC-SIL 关键矩阵

| ID | 刺激 | 确定结果 | 主要通过条件 |
| --- | --- | --- | --- |
| P1-TF-01 | 审计全部 TF publisher | 每条边唯一 | 无重复；frame/revision 与 manifest 一致 |
| P1-TF-02 | 启动第二个 `odom->base_link`/静态发布者 | readiness 失效，运行中停车锁存 | 重复发布零静默接受 |
| P1-TF-03 | 给运动相机数据注入延迟 | 查询采集时刻 TF | 不用 latest TF；超缓存明确 STALE |
| P1-TF-04 | 注入 `map->odom` 跳变 | `odom->base_link` 连续 | 控制无同幅瞬跳，全局位姿更新 |
| P1-CLK-01 | 暂停 `/clock` | steady 租约停车 | 恢复时钟不复驶，需显式 RESUME/START |
| P1-CLK-02 | 时钟后跳/reset/seek | 换 run、清缓存、停车 | 旧包零执行 |
| P1-CLK-03 | 审计 profile 时钟参数 | Gazebo 是唯一 `/clock`，全部业务节点 `use_sim_time=true` | 任一混用使 readiness=false、START 被拒绝 |
| P1-SENSOR-TIME-01 | 对五类标准传感器逐项注入旧 session、重复 stamp/key、payload/sidecar 乱序、sidecar 缺失/重复、字段错配；在 49/50/51 ms、79/80/81 ms、199/200/201 ms 边界形成并消费配对 | 仅独立 `session_manager` 确认的当前 session 四元组精确唯一匹配，且两半在对应 50/80 ms hard-drop 内，才可进入安全关键链 | 错配/歧义/过龄样本零接受，未匹配 sidecar 零跨帧套用；仍在 200 ms 缓存不延长 50/80 ms 可用年龄 |
| P1-LIFE-01 | 缺传感器/定位/backend/safety | START 被拒绝 | 零车辆/作业动作，稳定原因码 |
| P1-LIFE-02 | gate 未 Active 时发非零候选 | 默认拒绝 | 无非零授权命令 |
| P1-LIFE-03 | 分别 kill manager/supervisor/arbiter/monitor/gate | 短租约/命令过期停车 | 每类在预算内，恢复不自动运行 |
| P1-LIFE-04 | 重启生产者/消费者 | 新 run/session 和重新门禁 | 启动前在途包零执行 |
| P1-WD-01 | 停止最终授权命令流 | Gazebo 外侧 watchdog 停车 | 在 150 ms 配置预算和统一时间门内触发，不保持最后命令 |
| P1-WD-02 | kill vehicle backend | backend 外侧 Gazebo 执行器停车 | backend 已死仍在统一时间门内停车 |
| P1-WD-03 | kill work backend/停作业授权 | 仿真装置安全关闭 | 在 300 ms 配置预算和统一时间门内关闭，不保持最后 enable |
| P1-CMD-01 | 重复、乱序、延迟、旧/错 session | 全部拒绝 | 旧包/越序包零 APPLIED |
| P1-FAIL-01 | 定位或关键 TF 停更 | readiness/permit 失效停车 | 不继续盲行，统一时间门通过 |
| P1-FAIL-02 | 安全障碍感知停更 | permit 失效停车 | 垃圾检测正常也不能替代安全链 |
| P1-FAIL-03 | 仅垃圾检测停更 | 不创建新目标，安全导航可继续 | 不误急停，不使用旧目标 |
| P1-FAIL-04 | 作业故障、容量满、低电 | 唯一预定义的暂停/返航/失败结果 | MissionState 和故障码一致 |
| P1-HAZ-FRESH-01 | 输入新鲜且有效的不同 type/severity/geometry hazard 观测 | 仅按已登记 NONE/SLOW/STOP/AVOID/NO_CLEANING 策略处理 | 策略与 oracle 100% 一致，payload `DEGRADED` 不冒充流新鲜度 |
| P1-HAZ-STALE-01 | 分别停止、延迟或只重放旧 session 的 hazard 流 | 固定撤销 readiness 和 safety permit 并停车 | `REVOKE_READINESS_AND_SAFETY_PERMIT_AND_STOP` 100% 命中，零未登记降级继续运动 |
| P1-SHUT-01 | shutdown 时不返回已停确认 | 不关闭 backend，升级制动并锁存 | 不在未确认安全时继续关闭 |
| P1-ESTOP-01 | 仿真物理急停 | 停车/关闭并锁存 | software reset 不直接恢复任务 |
| P1-RESET-01 | 故障仍存在、车未停、装置不安全、物理急停未复位时分别请求 ResetSafety | 四种请求全部拒绝 | 合法复位只解除软件锁存，不产生 ALLOW、不自动复驶 |

### 10.3 P2 J6-HIL 增量矩阵

P2 先按 10.5 的继承登记重跑全部适用 P1 case，再增加：

| ID | 刺激 | 确定结果 | 主要通过条件 |
| --- | --- | --- | --- |
| P2-HIL-01 | 关闭 PC 非白名单算法 | J6 仍完成闭环 | PC 无检测/定位/路径/控制发布者 |
| P2-HIL-02 | 审计每个逻辑数据流 | 每流只绑定 DDS 或 adapter | 无双发和真值泄漏 |
| P2-HIL-03 | 断 PC->J6 原始数据 | J6 撤 readiness/permit，PC 执行端独立停车 | 不依赖断线通知送达，统一时间门通过 |
| P2-HIL-04 | 断 J6->PC 最终命令 | PC Gazebo watchdog 独立停车 | J6 的通知丢失仍在统一时间门内停车 |
| P2-HIL-05 | 分别以 native DDS/vendor adapter 承载 bootstrap，重放旧 REQUEST/CONFIRM/响应、复用/错 nonce、并发 REQUEST、pending 过期、错 authority epoch/binding hash，缺失每类 startup-proof 流，并 kill/restart peer/adapter | 仅 J6 `session_manager` 生成 UUID；每 requester boot 最多一个有界 pending，各阶段独立 request ID，两阶段字段精确匹配，确认及 manifest 指定的隔离 ingress 证明包完成前不 READY，事件型 ACK 不造成启动死锁，重连轮换整个 profile session | 证明包零交付业务消费者、READY 后只收新鲜重发样本，旧/冲突/过期握手零接受，旧队列零执行；两种 transport 语义一致 |
| P2-HIL-06 | 延迟、抖动、丢包、重复、乱序 | 过龄丢弃，超预算撤 readiness | 无过期命令执行 |
| P2-HIL-07 | 断线恢复后注入旧 session 最后一条非零命令 | 明确拒绝 | 零 APPLIED、零运动，重新授权后才可运行 |
| P2-CLK-01 | 检查 `/clock` DDS/adapter 和节点参数 | 每域恰好一个 publisher，全部业务节点 `use_sim_time=true` | 无双时钟、混源或参数混用 |
| P2-CLK-02 | 增大 offset/uncertainty | 无年龄上界则不 Ready | 不能靠 receive TTL 冒充同步 |
| P2-HIL-08 | 尝试发送 PC truth/检测框/位姿/路径 | 审计失败或隔离 | truth 仅进 evaluator |
| P2-HIL-09 | 完整任务链 | 全部赛事算法在 J6 | 板端进程/资源和命令时间线齐全 |
| P2-HIL-10 | 固定输入跑 PC/J6 | 契约和离散决策一致 | 数值差在登记预算内 |

### 10.4 P3 CAN、实车和最终 watchdog

CAN 前先记录板卡 SKU/revision、BSP/OE/镜像、MCU 固件、API 库和手册 hash。三路/五路未确认时标 `BLOCKED`，不能按 PDF 推测通过。

| ID | 刺激 | 确定结果 | 主要通过条件 |
| --- | --- | --- | --- |
| P3-CAN-00 | 版本/能力门禁 | 只开放实际声明的能力 | 版本不匹配拒绝联调 |
| P3-CAN-01 | 各通道 fixed/increment/alternating/random payload 物理回环 | ID/DLC/payload 原样返回 | 独立 analyzer 零错通道/字节 |
| P3-CAN-02 | 标准/扩展帧和 DLC 能力测试 | 只接受 capability 声明组合 | 不支持项明确拒绝 |
| P3-CAN-03 | 单通道发流量并监听其余通道 | 无串道 | 非目标通道零意外帧 |
| P3-CAN-04 | SI 命令和 CAN golden vector 双向映射 | 缩放、端序、符号、枚举一致 | 逐字段一致 |
| P3-CAN-05 | 标称/压力负载长稳 | 延迟、丢帧在实测预算内 | 完整 tx/rx counters 与 bus load |
| P3-CAN-06 | 拔线/停 IPCF/受控 bus-off | MCU/VCU watchdog 停车并锁存 | 不依赖 ROS 通知，统一时间门通过 |
| P3-CAN-07 | 重连后分别重放旧 ROS/adapter 命令和旧原始 CAN 帧 | ROS 旧 session 必须拒绝；原始帧按协议能力判定 | 未确认 rolling counter/freshness 时原始 CAN 防重放标 BLOCKED/RISK，不用 ROS session 冒充 |
| P3-CAN-08 | MCU 时间戳 0/漂移/失同步 | 标无效并保留 SOC 接收时间 | 不伪造采集时间 |
| P3-WD-01 | 停 J6 最终命令 | MCU/VCU 独立停车 | 在实测 watchdog 配置和统一时间门内停车 |
| P3-WD-02 | kill real backend | MCU/VCU 独立停车 | backend 已死仍在统一时间门内停车 |
| P3-WD-03 | J6 掉电/重启 | 底盘与装置独立安全 | 无最后命令保持，在统一时间门内动作且不自动复驶 |
| P3-WD-04 | work 命令消失 | 装置控制器本地关闭 | 在实测装置 watchdog 预算内，以电流/转速等实体状态证明 |
| P3-ESTOP-01 | 规定速度触发物理急停 | 硬件制动并锁存 | 软件存亡不影响，软件不能解锁 |
| P3-RESET-01 | 物理急停未硬件复位、故障未消失、车/装置未安全时请求软件复位 | 全部拒绝 | 合法软件复位仍需重新门禁和显式 START/RESUME |
| P3-CLK-01 | 审计实车 profile 时钟 | 零 `/clock` publisher，全部业务节点 `use_sim_time=false` | 任一混用使 readiness=false、START 被拒绝 |
| P3-TF-01 | 外部真值下跑标定轨迹 | TF 与实车几何一致 | frame 不偷换，误差可追踪 |
| P3-END-01 | 执行冻结的 P3 继承登记 | backend 替换不改业务语义 | 所有适用 case 完成；排除项有预注册理由和替代测试 |

CAN loopback 只证明链路和字节映射，不能证明真实转向、驱动、制动或清扫机构已经正确动作；实际执行必须另做台架和低速封闭场地试验。

原始 CAN 协议若没有 rolling counter、时间戳、MAC 或会话语义，就不能声称硬件具备“旧帧防重放”。此时必须清空发送队列、依靠周期命令和 MCU/VCU watchdog、在静止且重新授权后恢复，并把剩余风险写入 P3 报告。

### 10.5 阶段继承登记

| 进入阶段 | 强制继承 | 排除规则 |
| --- | --- | --- |
| P2 | P1 的 TF、CLK、SENSOR-TIME、HAZ-FRESH、HAZ-STALE、LIFE、WD、CMD、FAIL、SHUT、ESTOP、RESET 全部适用 case | 仅允许因部署边界确实不存在而排除；需在运行前登记替代 case |
| P3 | TF authority/profile clock；`P1-SENSOR-TIME-01`、`P1-HAZ-FRESH-01`、`P1-HAZ-STALE-01`；`P1-LIFE-01`、`P1-LIFE-02`、`P1-LIFE-03`、`P1-LIFE-04`；`P1-WD-01`、`P1-WD-02`、`P1-WD-03` 及 `P3-WD-04`；`P1-CMD-01`；`P1-FAIL-01`、`P1-FAIL-02`、`P1-FAIL-03`、`P1-FAIL-04`；SHUT、RESET、ESTOP 和所有任务闭环 | 仿真专属刺激可换成实车等价刺激；不得临时称“子集”跳过 |

实际 registry 必须展开每个 case ID，范围文字只用于阅读。每个 `NOT_APPLICABLE` 都需要 owner、理由、审批和替代证据；P1/P2 PASS 不能自动继承为 P3 PASS。

## 11. 场景、重复次数和可复现性

### 11.1 最低重复次数

| 类别 | 最低起点 |
| --- | --- |
| graph、QoS、TF 唯一发布者 | 每个 build/profile 必跑并全程监控；出现一次重复即失败 |
| Lifecycle/重启/旧包 | IDLE、运动、作业中各至少 10 次 |
| P1 自动化关键停车故障 | 每个故障条件至少 100 次 |
| P1 `T-SAFE-04` 制动时序 | 至少 1000 个有效自动化样本才报告端到端 P99；同时报告 max 和全部失败 |
| P2 关键断链/进程 kill | 每条件至少 30 次 |
| P3 CAN 断链、backend/J6 重启 | 每条件至少 30 次 |
| P3 物理急停/最大制动 | 每个规定初速度和路面至少 10 次；报告全部原始值和 max |
| 网络 impairment | 每档 30 个 seed；最终边界档至少 100 次 |
| CAN 数据完整性 | 每通道/帧类型至少 10,000 帧；断开重连 30 次；标称负载至少 1 h |
| TF 采集时刻一致性 | 每 profile 至少 10,000 条运动观测或 10 min 连续数据 |
| 完整 HIL 任务链 | 每固定场景至少 10 次；避障专项仍不少于 100 次 |
| 长稳 | 首轮 2 h，阶段回归 8 h，P1/P2/P3 候选版各 24 h |

样本不足时照实报告，不虚报 P99 或高置信通过。物理安全试验必须分级提速，次数服从现场安全方案，不能为了样本量重复危险动作。

### 11.2 场景和数据冻结

- 场景分 train/tune/test；最终 test 场景在调参前冻结，避免按失败结果改场景。
- 障碍按方向、速度、尺寸、遮挡、交汇方式和道路宽度分层。
- 定位按直线、转弯、回环、重定位、纹理/照度和速度分层。
- 垃圾数据保留类别、尺寸、距离、光照、遮挡、背景、积水/落叶和运动模糊标签。
- 任务指令保留正常、歧义、缺参数、越权、冲突、不可达和动态事件案例。
- 所有生成场景记录生成器版本、seed 和完整参数；不只保留成功录像。

### 11.3 每个 run 的复现清单

- `run_id/test_id/profile`、开始结束时间和操作者；
- 需求/场景/地图/数据 split 和 oracle 版本；
- 代码 commit 或源码 hash、IDL/type hash、配置/参数 hash；
- OS、ROS 2、RMW、Gazebo、Python/C++、模型工具链版本；
- PC/J6/底盘/MCU/装置硬件与固件版本；
- 随机种子、模型权重、预处理、阈值和 calibration set hash；
- ROS graph、Lifecycle、Topic/QoS、TF publisher 和 transport manifest；
- 原始 bag/日志/pcap/CAN/外部真值/视频及 SHA-256；
- 自动指标、失败明细、人工排除理由和最终结论。

## 12. Baseline、对照和消融

BL-04 中的 baseline 用于证明某项机制确实带来效果，不在这里提前选择最终 SLAM、规划器或检测网络。

| 被测主张 | 简单/传统 baseline | 完整方案 | 公平控制 |
| --- | --- | --- | --- |
| 覆盖清扫 | 固定/简单往复式路线，无动态遗漏重规划 | 覆盖监控 + 遗漏重规划 + verifier | 同地图、速度/车辆约束、障碍 seed 和时间预算 |
| 动态任务 | 固定顺序任务图 | 事件触发绕行/暂停/重试/返航 | 同一 gold plan 和事件时间 |
| 垃圾目标管理 | 每帧独立目标 | 跨帧去重、状态 revision、清扫复核 | 同一观测序列和阈值 |
| 复杂工况 | 普通感知/规划策略 | hazard 检测和降级策略 | 同积水/落叶场景、速度和传感输入 |
| 任务分解 | 模板/规则编译器 | 大模型辅助 + typed validator | 同指令、gold graph、模型调用预算 |
| 模型部署 | FP32/ONNX | PTQ、混合精度或 QAT | 同数据 split、预处理、NMS 和阈值 |
| 价值效果 | 人工/固定路线 | 自主闭环 | 同区域、垃圾布置、时间和人工介入定义 |

优先消融项：关闭动态重规划、语义去重、结果 verifier、复杂工况适配或量化优化，每次只改变一个因素。任何绕过 safety gate、watchdog、急停或 TTL 的“消融”只能在隔离仿真中执行，禁止在 J6-HIL/实车上制造不安全基线。

除最终分数外还要保存成功/失败案例、错误类型、敏感度曲线和资源代价，避免只展示优势场景。

## 13. 实体指标、官方口径与禁止过度声明

### 13.1 P1/P2 不能替代的实体证据

| 项目 | P1/P2 最多证明 | 最终需要 |
| --- | --- | --- |
| 40 L 尘箱 | 容量状态逻辑和 CAD 设计值 | CAD 计算、实体量测、装载试验 |
| 600 mm 清扫宽度 | footprint 和路线影响 | 标尺、统一介质和多次有效扫痕 |
| 三步换件、无需专业工具 | UI 提醒和流程设计 | 实体连续未剪录像、步骤/工具定义和独立操作者 |
| 1 cm 积水、3 cm 落叶 | 感知/规划降级机制 | 真实机械、电气、通行和清扫试验 |
| 3500 m2/h | 理想动力学下的算法潜力 | 实际 verified 清扫面积/总时间 |
| 定位不大于 50 mm | 仿真算法误差 | 实传感器、标定和独立外部真值 |
| 制动不大于 1 s | 软件链路时间 | 执行器、路面、载荷下的 DAQ/高速视频 |
| J6 性能/热稳定 | PC 兼容性 | 指定 J6/BSP/OE 实测 |
| CAN 能力 | 接口和 golden vector 设计 | 匹配板卡/固件的物理回环和 analyzer |
| 日均故障率 | 软件长稳趋势 | 官方分母下的足量实车暴露 |
| 机械臂抓取 | 仅保留 typed 扩展位置 | 官方确认且重新立项后的真实闭环；当前不执行 |

### 13.2 必须继续询问赛事方

下面日期是团队内部最晚决策点，不是官方截止日。当前均未在本文中登记为“已向赛事方发送”；必须由 owner 保存提问文本、渠道、发送/核查时间、回复原文或截图及 hash。

| ID | 待确认问题 | Owner 角色 / 当前状态 | 内部最晚点 | 无回复时的保底与影响 |
| --- | --- | --- | --- | --- |
| Q1 | 机械臂控制、抓取是否为 DG-202604 正式必做 | 项目负责人 / `TO_SEND` | 8 月 22 日 | 团队决定当前不实现机械臂，仅保留 typed extension 和条件性 `T-ARM-01`；若官方确认必做，重新走范围/接口/排期评审 |
| Q2 | 初赛如何验收 40 L、600 mm、三步换件等实体指标 | 证据负责人 / `TO_SEND` | 8 月 22 日 | 初赛只交 CAD/设计和未验证声明；最终实体结论仍 BLOCKED |
| Q3 | 初赛必须量化哪些模型，垃圾检测是否足够 | 模型负责人 / `TO_SEND` | 8 月 22 日 | 先量化首个上 J6 的垃圾检测模型，其他模型列部署清单和 gate |
| Q4 | J6M 的 SKU/revision、BSP、OE、系统镜像版本 | 平台负责人 / `TO_SEND` | 8 月 24 日首次追问 | 不阻塞 P1；P2 版本未登记前 BLOCKED，模型只做 ONNX/工具链预检查 |
| Q5 | J6 是否正式支持 ROS 2/DDS，还是经厂商接口接入 | 平台负责人 / `TO_SEND` | 8 月 24 日首次追问 | 保持 DDS/adapter 二选一；不得宣称“板端原生 DDS” |
| Q6 | Web/PWA 是否算 APP 远程控制 | 交互负责人 / `TO_SEND` | 8 月 22 日 | 做响应式 PWA，并保留同代码 APK 包装路径；官方认定前 provisional |
| Q7 | 任务分解准确率采用 90% 还是 95%及匹配公式 | 评测负责人 / `TO_SEND` | 8 月 22 日 | 内部按 exact plan success >=95%，同时保存可按官方公式重算的原始结果 |
| Q8 | 是否提供统一数据集、场景、类别和指标测试方法 | 评测负责人 / `TO_SEND` | 8 月 22 日 | 冻结自建 split/场景/oracle，结论标 provisional，并保留重跑能力 |
| Q9 | 登录后的竞赛板块是否有比公开 PDF 更新的提交说明 | 提交负责人 / `TO_CHECK_LOGIN` | 8 月 20 日首次核查，9 月 11 日复核 | 保存页面/附件日期与 hash；发现更新立即走基线变更，不等提交前 |
| Q10 | J6 CAN 透传固件、sample、通道数、线束和地/屏蔽资料何时提供 | 平台与安全负责人 / `TO_SEND` | 9 月 5 日形成 P3 入口判断 | 不阻塞 P1/P2 仿真；P3-CAN-00 未通过前禁止上车联调 |

这些问题不阻塞 P1，但分别卡住 `OFFICIAL_ACCEPTED`、P2 或 P3。每次 BL-04 周审更新状态、最近动作、下一追问日和受影响的 TestSpec；不能因“暂时能开发”而忘记。

### 13.3 典型伪验收

- Gazebo 参数写 40 L/600 mm，不等于实体达标。
- 规划路线覆盖 100%，不等于实际清扫完成。
- work Ack=APPLIED 或单帧垃圾消失，不等于 VERIFIED CLEANED。
- 2D bbox/mAP 高，不等于目标已定位到 map 并可接近。
- 地图画布达到 20,000 m2，不等于有效观测、可定位和可导航面积。
- 仿真真值进入定位/规划后得到 50 mm，直接使测试无效。
- 理想速度乘宽度得到 3500 m2/h，不等于总任务效率。
- ROS 制动命令小于 1 s，不等于实体开始制动或完全停车。
- 挑选成功视频不等于 95%；重复同一简单场景也不代表多场景。
- HBM 编译成功、J6 有进程或 J6 转发 PC 结果，不等于有效 HIL。
- CAN 发送成功/Ack 正常，不等于车辆实际正确执行。
- 使用 adapter 的 ROS 2 架构，不等于未经验证的“J6 原生 DDS”。
- 团队成员会用 UI，不等于新手三天掌握。
- PWA 可安装，不等于赛事方已认可为 APP。
- 通用 work 接口，不等于机械臂已实现。

## 14. 证据包结构

每次正式 run 输出：

```text
evidence/<test_id>/<run_id>/
  manifest.yaml              # 需求、profile、版本、seed、硬件、参数
  graph/                     # ROS graph、QoS、Lifecycle、TF authority
  raw/                       # bag、pcap、CAN、外部真值、原始指标输入
  metrics/                   # 自动报告、分子分母、区间、曲线
  failures/                  # 全部失败样本和分类
  media/                     # 完整录像和关键片段索引
  checksums.sha256
```

报告表格和视频时间码只引用这里的 run，不手工重算一套数字。日志/证据模块崩溃不影响车辆安全，但该 run 的提交证据可被判 `INCONCLUSIVE/INVALID`。

## 15. 从现在到初赛、J6 和实车的时间段

当前目标日期以 BL-01 的 2026-09-15 初赛提交为准。下面是首版倒排，实际按阶段门而不是“日期到了就算完成”。

| 时间段 | 最高优先结果 | 退出条件 |
| --- | --- | --- |
| 8 月 19-20 日 | 冻结 BL-04；立即核查登录板块；形成实际 IDL/Topic manifest、Test Registry 和测试骨架 | BL-01 至 BL-04 一致；Q9 首次存档；核心接口可构建，P1 specs 可 lint |
| 8 月 21-24 日 | P1 基础设施：profile、仿真、TF、Lifecycle、三租约、日志/证据；发出 Q1-Q8 | 缺关键节点不能运动；故障能确定停车；官方问题有发送记录和 fallback |
| 8 月 25-29 日 | 最小任务闭环：建图/定位、任务、阿克曼导航、仿真清扫、结果复核 | 一键完成一个覆盖/定点任务并返回权威状态 |
| 8 月 30 日-9 月 3 日 | 感知、目标定位、覆盖、避障、任务分解和交互专项；并行 FP32->ONNX、算子检查、PTQ/HBM simulator | 固定集、完整分母、逐级模型差异、自动报告和失败样本 |
| 9 月 4-7 日 | 性能预算、故障注入、长稳、baseline/消融；有板/云板则做最小 J6 smoke/benchmark | P1 退出门通过或明确 FAIL/gap；无板时保存申请/阻塞证据，不虚构 P2 PASS |
| 9 月 8-10 日 | 报告、证据索引、5-10 分钟视频首次完整演练 | 每个数字/片段可回链 run，未验证项标明 |
| 9 月 11-12 日 | clean-room 复跑、规则/登录板块二次复核、提交包候选版 | 新环境可复现，格式和许可证完整，规则差异已走基线变更 |
| 9 月 13-14 日 | 冻结初赛版本和备份；只修阻断性问题 | checksum、平台预检查和回退包齐全 |
| 9 月 15 日 | 提交并保存平台回执 | 提交文件与冻结 hash 一致 |
| 9 月 16-30 日 | 评审支持、问题答复；不改已提交证据 | 提交版本可追溯，P2 准备并行进行 |
| 10 月 | J6-HIL、CAN 台架、实车标定和安全门 | P2 退出；P3 低速进入门通过 |
| 11 月总决赛前 | P3 全场景、实体指标、可靠性和最终材料 | P3/SUB 退出门通过 |

优先级：

1. P0：安全门、接口一致性、可复现任务闭环和有效证据，失败就不能继续。
2. P1：评分核心，包含清扫、定位、建图、避障、制动、识别、任务分解和交互。
3. P2：复杂工况、创新对照、用户/产业化和选交材料。
4. 机械臂实体实现当前明确不在范围内；若官方确认必做，必须另行评审且不得挤占初赛主闭环的 P0/P1。

## 16. BL-04 审核通过条件

- 每个 BL-01 必须项都有 TestSpec、证据任务或明确的硬件/官方 gate。
- 每个核心主张都写了可推翻条件，不存在只会得到 PASS 的测试。
- P1/P2/P3/SUB 的证据不能互相冒充，真值不会进入业务链。
- 首版频率、TTL、时延和样本量全部标为 provisional，并有升级为实测值的方法。
- 3500 m2/h、50 mm、95%、1 s、40 L、600 mm 和三步换件的分母、真值和阶段边界明确。
- PC/J6 契约、数值、量化、板端性能和 HIL 因果性都有独立检查。
- 关键节点、时钟、TF、transport、CAN 和 watchdog 的故障注入有确定结果。
- baseline/消融只改变一个因素，安全保护不在实车上被绕过。
- 每次 run 能由 manifest 和 hash 在干净环境复现，失败样本保留。
- 时间计划先守住初赛 P0/P1，再按门进入 J6-HIL 和实车，不因暂缺硬件停止 P1。

本文件审核通过后，下一步不是同时开写所有模块，而是按时间表先生成实际 ROS 2 IDL 与 TestSpec 骨架，再以 P1 基础安全链和最小任务闭环作为第一批代码。每个实现任务必须同时绑定 requirement ID、interface、TestSpec 和证据输出。
