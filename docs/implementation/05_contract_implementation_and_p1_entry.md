# DG-202604 机器契约实施记录与 P1 入口

| 字段 | 内容 |
| --- | --- |
| 文档编号 | DG-202604-IMP-05 |
| 版本 | v0.5-review |
| 状态 | E0 PASS；P1-00 PASS；P1-01 基础设施门禁 PASS；P1-02 backend/watchdog 门禁 PASS；功能 TestSpec 仍为 0 EXECUTED |
| 日期 | 2026-08-20 |
| 上游 | BL-01 需求、BL-02 架构、BL-03 接口语义、BL-04 验证计划 |
| 下游 | P1 PC-SIL 基础设施、安全链和最小任务闭环 |

## 1. 这一步通俗地说做了什么

前四份基线规定了“要实现什么、由谁负责、模块间传什么、怎样验收”。这一步把其中最先需要的部分变成了计算机可以检查的文件：

```text
BL-01 至 BL-04 的文字约定
  -> 可编译的 ROS 2 消息、Service 和 Action
  -> Topic、RPC、QoS、TF、Lifecycle 和部署清单
  -> 需求到 TestSpec 的机器可读登记
  -> 自动一致性检查
  -> P1 功能节点的固定入口
```

这相当于先统一插头、权限、坐标、超时和验收表，再开始造各个模块。它不表示导航、感知、Gazebo 或上位机功能已经完成。

## 2. 已产生的工件

| 工件 | 当前结果 | 它锁住什么 | 它还不能证明什么 |
| --- | --- | --- | --- |
| `src/dg202604_interfaces` | 59 msg、4 srv、1 action，共 64 个 IDL | P0 领域字段、身份/会话、时间质量、ClockStatus、新鲜度和权限链 | 节点已经运行或功能指标通过 |
| `config/interfaces/topic_manifest.yaml` | 41 个 Topic、13 个 RPC、17 个 transport | 名称、唯一权威端、消费者、P1/P2/P3 路由、时钟健康租约、P2 原始传感链和两阶段 session bootstrap | J6 当前究竟采用 DDS 还是厂商 adapter |
| `config/interfaces/qos_profiles.yaml` | 31 套 QoS 和机器可检查的安全/传感器新鲜度预算 | volatile、keep-last 1、有限 deadline/lifespan、递减 TTL 和时钟/传输租约 | provisional 数值已在 J6/实车测得 |
| `config/interfaces/tf_authority.yaml` | 7 个已登记 child frame | 每条 TF 的唯一所有者、时钟权威和真值隔离 | 最终传感器外参已经标定 |
| `config/interfaces/lifecycle_profiles.yaml` | 33 个组件责任；32 个当前路径、1 个延期诊断聚合组件 | Active、Ready、Mission、Safety 分离、session authority/peer 分离及默认拒绝 | 第三方节点已全部具备 Lifecycle |
| `config/interfaces/candidate_sources.yaml` | 3 个候选源、4 个优先级类别和发布者身份规则 | 发布者不能自报更高优先级，未知/冲突身份默认拒绝 | SROS2 或部署平台已完成身份认证配置 |
| `config/interfaces/result_codes.yaml` | 7 个 domain、47 个稳定 `domain + code` 对 | 程序分支、严重度、重试和恢复策略不依赖人类文字 | 所有后续功能节点已实现这些结果码 |
| `tests/specs/registry.yaml` | 65 个 canonical 测试、75 个需求 ID；41 个 P1 spec 为 `LINTED`，24 个非 P1 spec 为 `PLANNED` | 226 次 profile/case 绑定、129 个唯一 case ID、最低证据和 gate | 任何测试已经 `RUNNABLE`、`EXECUTED` 或功能 PASS |
| `scripts/validate_contracts.py` | 一次命令复核上述交叉关系；29 个反向变异守卫已通过 | 防止接口、清单、需求、聚合规则和测试静默失联 | 代替运行时测试、HIL 或实车测试 |

当前 41 个包含 P1 的 TestSpec 已达到 `LINTED`，其余 24 个保持 `PLANNED`；全部 `RUNNABLE=0`、`EXECUTED=0`。`LINTED` 只表示测试规则已经写清楚并通过结构/语义检查；场景、数据、oracle 和执行 harness 实际就位后才能升级为 `RUNNABLE`。其中 `P1-HIL-COMPAT-01` 只做无板阶段的兼容预检，不能冒充 P2 的 J6 板端验证。

## 3. 首批 IDL 为什么是 64 个而不是把全部系统一次写完

P0 首包只保留“第一个任务闭环和安全停车不可缺”的契约：

- 公共 run/session/sequence、时间质量、错误、证据和能力成熟度；
- `ClockStatus` 时钟健康租约，明确 `/clock` 是否推进、是否单一权威，以及暂停/后跳后的身份轮换动作；
- `SystemReadiness + ExecutionAuthorization + SafetyPermit` 三条独立短租约；
- 候选车辆命令、仲裁结果、最终授权命令、backend state/ack/capabilities；
- 候选清扫命令、最终授权命令、装置 state/ack/capabilities；
- 感知观测、map 目标定位、语义目标、定位、障碍和危险状态；
- `CleaningVerification`，防止把“装置收到命令”误写成“已经清扫成功”；
- 地图身份、传感器采样时间和 PC/J6 transport 会话。

以下内容明确放到第二批，不是遗漏：

- 完整 typed MissionPlan、任务图和 `PrepareMission/GetMissionPlan`；
- 语音识别、定时调度；
- 建图/地图管理、导航、覆盖和定点清扫领域 Action；
- 分割 mask 载荷；
- 标准 `BatteryState` 不够用时的 EnergyState、诊断聚合类型；
- 机械臂、末端执行器、轨迹和抓取接口。

延期理由是它们依赖任务 DSL、算法选型或尚未确认的硬件。现在提前冻结会增加返工，但机器清单已经给每项写明 `DEFERRED_BATCH_2 + deferred_reason + target_gate`，因此不会在后续被忘记。

## 4. 回看上游：关键要求是否仍然闭合

| 上游主张 | 当前机器契约怎样支撑 | 仍需的运行证据 |
| --- | --- | --- |
| PC/J6 感知可替换 | 相同 Detection/LocalizedTarget/Capabilities；runtime mode 只用于审计 | 固定输入对比、type hash、精度/时延和 J6 因果试验 |
| Gazebo/实车底盘可替换 | 唯一 AuthorizedVehicleCommand；相同 State/Ack/Capabilities | Gazebo 故障注入、CAN 台架、实车跟踪和 watchdog |
| M1 不拥有任务状态机 | M1 只调用 MissionControl；MissionState 只归 supervisor | 多入口并发、刷新重连、越权和幂等测试 |
| 任一关键失效能停车 | 三租约、递减 TTL、backend session、默认拒绝 Lifecycle | kill、断链、时钟暂停、旧包和重启测试 |
| 清扫结果可证明 | backend Ack、装置 State、CleaningVerification 三者分开 | 独立 before/after oracle 和完整失败分母 |
| P1/P2/P3 不改业务代码 | 同一 IDL，manifest 只更换部署、transport 和 backend | 同一测试跨 profile、无 profile-specific 业务分支 |
| 证据不被高报 | TestSpec 分 profile 最低证据，硬件/官方 gate 只能 BLOCKED | 实际 run manifest、原始日志、报告和视频回链 |

因此 BL-02/03 的解耦结构目前没有被推翻。真正仍要防的四个风险是：运行位置不能进入业务分支、派生命令不能续满 TTL、DESIGN_ONLY 能力不能满足实车 readiness、仿真真值不能进入 J6 业务链。

## 5. 向前看 P1、P2、P3

```text
P1 PC-SIL
  同一 IDL + PC 算法 + Gazebo vehicle/work backend
  先证明权限、安全、TF/时间和最小闭环
        |
        v
P2 J6-HIL
  不改上层接口，只把算法部署到 J6，仿真执行端仍在 PC
  每条跨机流在 DDS 或 adapter 中二选一，并证明 PC 未代算
        |
        v
P3 实车
  不改任务/规划语义，只把 sim backend 换成 CAN/真实装置 backend
  重跑适用测试，再增加 CAN、标定、watchdog 和实体指标证据
```

当前 unknown 不阻止 P1：J6 SKU、BSP/OE、原生 DDS、CAN 固件、实体 40 L/600 mm/三步换件继续作为 P2/P3 gate。它们到手后只允许补 profile binding、adapter 和实测参数，不能反过来改变上层业务含义。

## 6. 本轮审计实际发现并关闭的问题

1. BL-04 与 QoS 清单的 Selected/Authorized vehicle lifespan、cleaning deadline 曾冲突；现已对齐冻结值，并由校验器逐项比较。
2. `SystemReadiness` 曾只有 backend/capabilities 布尔汇总；现绑定 vehicle/work/perception 的具体 instance、session、revision 和 config hash 快照。
3. `ExecuteMission.Result` 曾缺逐步骤结果和未完成区域/目标；现用三个有界 typed 消息补齐并加入 smoke test。
4. P2 PC 到 J6 的原始相机、CameraInfo、点云、IMU、里程计和逐样本时间 sidecar 曾未登记；现每个逻辑流有唯一 transport、age budget 和真值隔离规则。
5. 候选发布者曾可自报优先级；现有 source/身份/允许优先级注册表，未知、冲突或越级 source 默认拒绝。
6. `ResultCode` 曾只有消息结构；现有 7 个 domain、47 个不可静默改义的稳定 code。
7. P1-04 evidence recorder 曾依赖延期的诊断聚合接口；现先消费标准 raw diagnostics，领域诊断聚合仍保持明确延期。
8. 65 份 TestSpec 曾全部是含 TODO 的 `PLANNED` 骨架；现 41 份含 P1 的规范达到 `LINTED`，且校验器同时报告 0 `RUNNABLE`、0 `EXECUTED`。
9. 实施顺序曾把最小任务闭环排在 MissionPlan/plan store/领域 Action 之前；现已改成先补任务契约和场景/oracle，再做闭环。
10. 旧统计把 profile-case 绑定和唯一 case ID 混为一个数字；现分别报告当前 226 次绑定和 129 个唯一 case ID。
11. `requirement_aggregation.yaml` 曾可把 HMI 的 `ALL` 改成 `ANY`、删除 APP/PWA 入口而仍通过；现已纳入语义摘要，并由 validator 与 linter 精确校验三条聚合规则。
12. P1/P3 本地 DDS 曾没有独立 session 权威，P2 的 PC 端也没有取得 J6 权威 UUID 的启动路径；现由全 profile `session_manager` 独占权威，P2 使用 transport-agnostic 两阶段 RPC、隔离 startup proof 和持续状态租约，adapter 只承载不授权。
13. 200 ms 配对缓存曾可能让 50/80 ms 已过龄样本继续可用；现 arrival、pair formation、consumption 三处都重新验龄，并固定 49/50/51、79/80/81、199/200/201 ms 边界。
14. E0 与 P1-00 曾循环要求“先有最小 fixture 才能开始制作最小 fixture”；现 E0 只发布契约，P1-00 负责生成 fixture，其退出门才允许进入 P1-01 至 P1-05。

这些问题不推翻架构，但若不在写节点前关闭，会分别造成测试漏项、linter 分支、追踪失真、启动图缺口或构建失败。

## 7. 验证结果和边界

BL-05R1 当前验证结果：

- ROS 2 安全扫描：通过，无 ROS 1 工具和依赖；
- ROS 2 Humble `colcon build`：P1-01/P1-02 均通过 64 个 IDL 与 `dg202604_runtime` 联合构建；
- 机器契约校验：65 tests、75 requirements、226 次 profile-case 绑定、129 个唯一 case ID、41 Topics、13 RPC、17 transports、31 QoS、33 Lifecycle components、7 TF children，`errors=0`；
- TestSpec lint：41 `LINTED`、24 `PLANNED`、0 `RUNNABLE`、0 `EXECUTED`；
- 自定义 string/sequence 上限、CMake 64/64 清单、内部类型引用、XML/YAML 解析和 catalog/生成结果一致性：通过；
- 反向守卫：29/29 通过，覆盖接口上限和精确 schema、QoS、聚合规则、case 绑定、session 权威、两阶段握手、native DDS/vendor 边界、歧义关联与缓存验龄。

构建使用 `BUILD_TESTING=OFF`，因为现有 Humble 环境缺少 `ament_lint_auto/common`，本轮没有安装依赖；生成类型 smoke test 已单独通过。该结果只证明接口和静态契约成立，41 份 P1 测试规则可审核，不证明任何导航、感知、清扫、安全时延或赛事指标已经运行或通过。

## 8. 返修后的 P1 固定顺序

不先写完整导航或上位机。第一批只做“即使功能还很少，也绝不乱动，而且每次运行都能证明发生了什么”。

| 顺序 | 实现结果 | 必须绑定的测试 |
| --- | --- | --- |
| E0 | BL-05R1 契约复审；全部 P1 TestSpec 至少 `LINTED`，但不得写成 `RUNNABLE/EXECUTED` | 全部 P1 TestSpec、T-IFACE-01、T-TRACE-01 |
| P1-00 | 将契约校验、IDL build、type/manifest hash 接入本地门禁，并只用最小 fixture 验证 hash/version/oracle 绑定机制；此时不宣称正式赛事场景已形成 | T-IFACE-01、T-PROFILE-01、T-TRACE-01 |
| P1-01 | profile 配置、run/session 管理、Lifecycle 启动协调和 readiness 聚合；原生 WSL 构建、停钟/后跳恢复和协调器重启门禁已通过 | T-LIFE-01、T-TIME-01 |
| P1-02 | sim vehicle/work backend 及 ROS backend 外侧 watchdog；先用最小执行器，不承诺完整动力学 | T-FAIL-01、T-WORK-01 |
| P1-03 | command arbiter、safety monitor、safety gate、work interlock 和三租约 | T-CMD-01、T-SAFE-04、T-RESET-01 |
| P1-04 | evidence recorder、run manifest、ROS graph/QoS/TF 审计和故障注入入口 | T-TRACE-01、T-TF-01、T-PROFILE-01 |
| P1-05 | 补齐 typed MissionPlan、不可变 plan store、Prepare/GetPlan 和导航/覆盖/清扫领域 Action，先做契约与最小执行器 | T-TASK-01、T-TASK-02、T-PLAN-IDEMP-01、T-IFACE-01 |
| P1-06 | 固定 Gazebo 阿克曼模型、地图、传感器、场景、随机种子和只进 evaluator 的真值/oracle | T-KIN-01、T-TF-01、T-PROFILE-01 |
| P1-07 | 在上述门禁和任务契约上完成 START -> 移动 -> 清扫 -> 复核 -> STOP 最小闭环 | T-DEMO-01、T-VERIFY-01 |

P1-01 至 P1-04 的共同退出条件：缺任一关键节点时 START 被拒绝；没有三条新鲜租约时非零候选命令不能执行；supervisor/monitor/gate/backend 任一被 kill 后能确定停车或关闭；旧 run/session 命令零执行；`/clock` 暂停后 steady-clock watchdog 仍生效；恢复后不自动复驶。

任务 DSL、plan store 和领域 Action 必须在最小闭环之前完成，不能用硬编码假任务绕过。P1-00 只证明版本/hash/oracle 门禁机制可用；P1-06 才绑定正式 P1 Gazebo 模型、地图、场景、随机种子和 oracle 内容。在这些正式工件实际存在之前，相关 TestSpec 最多是 `LINTED`，不能升级为 `RUNNABLE`。最小闭环通过后，再扩展完整导航、覆盖、感知和上位机功能。这样向前推进时不会牺牲最终 J6/实车边界，回头看也能从每个实现直接找到需求和 TestSpec。

## 9. P1-00 实际结果

2026-08-19 已执行 `scripts/run_p1_00_gate.ps1`，结果为 `p1_00_local_gate=PASS`：

- 契约 validator：`errors=0`；TestSpec linter：`STRUCTURE_PASS`；既有 `27/27` 反向守卫通过。
- 最小夹具：64 个 IDL、6 份机器清单，type/manifest hash、package version、session、scenario ID/version/hash、oracle ID/version/implementation hash 均通过；绑定测试 `12/12` 通过。
- ROS 2 Humble 隔离构建：`dg202604_interfaces` 成功；构建副本在 WSL 原生 `/tmp`，未安装依赖。
- 保护边界保持不变：`functional_tests_promoted=0`，TestSpec 仍为 `41 LINTED / 24 PLANNED / 0 RUNNABLE / 0 EXECUTED`。这只关闭 P1-00 入口，不代表正式 Gazebo、导航、感知、清扫或赛事指标已经通过。

## 10. P1-01 当前实现记录

已实现的文件边界：

- `config/profiles/p1_pc_sil.json` 与锁文件：固定 `PC-SIL`、`use_sim_time=true`、唯一 `/clock`、500 ms 暂定停钟门槛和 SystemReadiness 租约预算；运行中禁止切换 profile。
- `dg202604_runtime/core/profile.py`：校验 profile、六份接口清单和有效配置 hash；任何漂移都拒绝加载。
- `dg202604_runtime/core/identity_clock.py`：`session_manager` 独占 `run_id/channel_session_id`；每个进程独占自己的 `producer_boot_id`；停钟、后跳、重启和新会话都会清空或轮换对应 epoch。
- `dg202604_runtime/core/readiness.py`：缺失、过期、错 hash、错 run/session、仅 ACTIVE 未 ready 的证据全部默认拒绝；P1-01 尚未拥有 backend 等下游证据，因此 START、motion、work 始终为 false。
- `nodes/session_manager.py`、`nodes/clock_monitor.py`、`nodes/system_manager.py`：P1-01 的三个薄 ROS 2 外壳；启动顺序由 `system_manager` 单一协调，安全超时使用 steady clock，`ClockStatus` 是显式 session-bound 健康接口。
- `nodes/backend_nodes.py`、`nodes/watchdog_nodes.py`、`core/backend.py`：P1-02 的最小车辆/作业 backend、纯逻辑命令门和 backend 外侧 watchdog；不包含动力学、CAN 或任务闭环。
- `launch/p1_pc_sil_infra.launch.py`：P1-01 只启动 session、clock、system_manager，隔离基础设施重启验证。
- `launch/p1_pc_sil.launch.py`：P1-02 的完整 PC-SIL 进程组合；session、clock、backend 的 Lifecycle 转换仍由 `system_manager` 协调。
- P1-01 的 `system_manager` 通过 `enable_backends=false` 明确表示后端尚未进入本阶段；这只改变启动组合，不把 readiness 或运动许可提前置为真。

当前可重复验证结果：

- P1-01 纯逻辑测试：`16/16 PASS`；包含 profile hash、UUID 唯一性、停钟/后跳、新会话清缓存、旧 session、过期证据和默认拒绝。
- 契约 validator：`errors=0`；P1-00 fixture：`PASS`；反向守卫：`29/29 PASS`；P1-00 fixture 测试：`12/12 PASS`。
- 规范工作区已迁至 WSL 原生 `/home/环卫车`；由于 Humble ROSIDL 在中文生成目录会丢失父路径，源码保持原位，临时 `build/install` 固定使用 ASCII `/tmp/dg202604_p1_*`。
- `scripts/run_p1_01_gate_wsl.sh` 已完成 64 个 IDL 与 runtime 联合构建，并实际启动三个节点；唯一递增 `/clock` 下 session 为 READY、clock 为 HEALTHY、时钟权威数为 1。
- 停钟会锁存并保持 `run_id`、更换 `channel_session_id`；时钟后跳会同时更换 `run_id/channel_session_id`；恢复后 START、motion、work 始终为 false。
- 只重启 `system_manager` 时，`run_id` 保持不变，`channel_session_id` 与该进程的 `producer_boot_id` 都会更新；旧 readiness 不会恢复运动许可。
- 真实运行审计关闭了四个仅静态测试无法发现的问题：重复声明 `use_sim_time`、symlink-install profile 路径误判、超长 `ResultStatus.detail` 导致进程退出、正常 ROS 上下文关闭产生伪崩溃堆栈。
- 门禁仍输出 `functional_tests_promoted=0`。P1-01 PASS 不代表 Gazebo、vehicle/work backend、导航、感知、清扫闭环或赛事指标已经运行。

## 11. P1-02 当前实现记录

P1-02 的详细边界、拒绝规则、能力成熟度和可重复命令见 [`07_p1_02_backend_watchdog.md`](07_p1_02_backend_watchdog.md)。本轮实际门禁结果为：纯逻辑测试 `28/28 PASS`；契约 `errors=0`；两个 backend Lifecycle 激活；正式 state/capabilities 唯一发布者通过；错 backend session 零 `APPLIED`；车辆和作业 backend 被 kill 后外侧 watchdog 均锁存；`can_accept_start/motion_ready/work_ready` 仍为 `false`。

这只关闭 P1-02 的“执行边界与失联安全”入口，不把 `T-FAIL-01` 或 `T-WORK-01` 从 `LINTED/NOT_EXECUTED` 改成 `RUNNABLE/EXECUTED`，也不证明 Gazebo 动力学、实体清扫、40 L、600 mm、机械臂或赛事验收。
