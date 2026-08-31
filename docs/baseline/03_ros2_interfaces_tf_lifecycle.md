# DG-202604 ROS 2 接口、TF 与生命周期基线

| 字段 | 内容 |
| --- | --- |
| 文档编号 | DG-202604-BL-03 |
| 版本 | v1.1-baseline |
| 状态 | 已确认（含 E0 前同日返修），作为验证计划和接口实现上游基线 |
| 基准日期 | 2026-08-19 |
| 确认日期 | 2026-08-19 |
| 上游基线 | [BL-01 需求追踪矩阵](./01_requirements_traceability_matrix.md)、[BL-02 模块与部署架构](./02_module_and_deployment_architecture.md) |
| 下游文件 | BL-04 验证计划与参数预算、后续 ROS 2 接口包和各模块实现 |
| 目的 | 固定模块之间传什么、谁发布、何时有效、失败后怎样处理，使 P1、P2、P3 只替换部署和 backend，不改上层业务逻辑 |

这些接口说白了就是：**模块之间要传递什么信息，以及谁有权相信和执行这些信息**。它们不是为了把系统拆得更复杂，而是为了保证 PC 换成 J6、Gazebo 换成实车以后，任务、规划、上位机和安全逻辑不需要重写。

本文件冻结的是字段语义、数据所有权、坐标关系、状态边界和失效规则。消息包名、具体频率、TTL 数值、DDS 实现、J6 adapter 和 CAN 字节布局等，在证据足够时再绑定；它们不得反过来改变本文件中的业务语义。

当前范围裁决（团队决定，2026-08-27）：本阶段只实现清扫装置的 ROS 2 契约和节点，不实现机械臂控制、抓取、运动学、末端执行器或相关仿真/测试。`work_device` 的通用边界和扩展位置保留；机械臂接口只有在赛事方确认必要且完成范围评审后才新增。

### v1.1 受控变更记录

- 冻结标准 ROS 2 传感器 payload 与 `SensorSampleTiming` 的可重建逐样本关联键、活动通信会话和关联缓存窗口，消除断线重连、丢包、乱序和重复时间戳下把时间质量套到错误帧的歧义。
- 在尚无经验证的替代安全通道时，把 hazard 流缺失或过期的结果统一为撤销 readiness、撤销 safety permit 并停车，不允许用未登记的降级模式继续运动。
- 明确所有 profile 的 `session_manager` 是唯一 active session 权威，`session_peer` 和 vendor adapter 均不得自证或发布权威 session。
- 增加 transport-agnostic 两阶段 `EstablishTransportSession`、`NEGOTIATING` 状态、原子 DDS/vendor 承载、幂等/nonce/authority epoch/binding hash 防重放和 PC 权威状态回传路径。
- 冻结 pre-READY 隔离 startup proof：只验证 manifest 指定的周期 ingress 流，证明包不交付业务消费者；事件型 ACK 不阻塞 READY，避免握手与业务启动互相等待。
- 明确 200 ms 缓存只等待配对，payload 与 sidecar 在 arrival、pair formation、consumption 都按各自 50/80 ms hard-drop 重新验龄。

## 1. 从全局看 BL-03 处在什么位置

```text
BL-01：最终必须实现什么、怎样证明
  ↓
BL-02：由哪些模块负责、PC/J6/实车各跑什么
  ↓
BL-03：模块之间传什么、谁能发布、多久有效、断线怎么办   <- 本文件
  ↓
BL-04：用什么场景、频率、阈值、故障注入和统计方法验收
  ↓
实现：ROS 2 接口包、节点、adapter、仿真和测试代码
```

因此，本文件既要回看 BL-01 中每项要求有没有数据闭环，也要向前保证：

- P1 能先完成 PC-SIL 全任务闭环；
- P2 能证明算法真实运行在 J6，而不是 PC 代算；
- P3 只替换真实传感器、车辆和作业 backend；
- BL-04 能从每条消息中找到可度量、可复现、可追责的证据；
- J6、CAN、传感器和机械臂的未知项不会导致任务层、规划层或上位机返工。

## 2. 三层契约：哪些能稳定，哪些允许替换

| 层 | 冻结内容 | 允许变化 | 例子 |
| --- | --- | --- | --- |
| 领域语义层 | 任务、目标、车辆、作业、安全、故障和证据的含义 | 只有需求变更才能修改 | “暂停”必须先进入 `PAUSING`，停车确认后才是 `PAUSED` |
| ROS 2 绑定层 | Topic、Service、Action、TF、QoS 类别和 Lifecycle 责任 | 语义基线审核后生成并冻结实际 IDL；不兼容变化使用新版本类型和 adapter | `MissionControl` Service、`MissionState` Topic |
| profile/transport 层 | P1/P2/P3 的进程位置、DDS/adapter、Gazebo/CAN 映射 | 根据板卡、BSP、网络和固件实测替换 | P2 每个逻辑数据流在 DDS 或 J6 adapter 中二选一 |

基本规则：

1. 上层只依赖领域语义和 ROS 2 契约，不读取 Tensor、HBM、CAN 帧或 Gazebo 内部对象。
2. adapter 只能转换格式、传输、单位、坐标约定和可验证的设备状态，不能代替 J6 计算检测框、定位、路径或控制结果。
3. 同一 profile、同一正式数据流在同一时刻只有一个权威发布者。
4. 接口兼容不表示设备能力相同。backend 必须报告真实能力、限制和故障，不能伪造“支持”。

## 3. 所有自定义接口共同遵守的语义

### 3.1 公共标识与证据关联

所有任务、控制、作业和关键状态消息应组合使用下列公共字段。并非每条高频传感器消息都重复全部字段，但进入任务结果和证据链时必须可关联。

| 字段 | 含义与约束 |
| --- | --- |
| `schema_version` | 同一 wire type 内的语义/配置版本；它不能解决 `.msg/.srv/.action` 字段变化造成的 ROS 类型不兼容 |
| `run_id` | 一次系统运行会话；由当前 profile 的 `session_manager` 唯一生成，重启、仿真 reset、时钟后跳、profile 切换后必须更换 |
| `producer_boot_id` | 每个发布进程只为自己本次启动生成的唯一 ID；不得由 `system_manager` 或 `session_manager` 代发，用于识别进程重启后缓存中的旧消息 |
| `channel_session_id` | 当前 profile 唯一 `session_manager` 生成并经 peer 确认的新 ID；断线重连后旧链路缓存一律失效 |
| `sequence` | 同一发布者和会话内单调递增；接收端拒绝回退、重复或超出允许乱序窗口的消息 |
| `request_id` / `command_id` | 一次请求或命令的幂等 ID；重试不得生成两个实际动作 |
| `mission_id` / `task_id` | 把意图、任务步骤、控制、作业结果和日志串为一条因果链 |
| `test_id` | 可选；BL-04 场景与提交证据编号，不能参与控制决策 |
| `stamp` | 采集或业务事件发生的 ROS 时间，不等于接收时刻 |
| `frame_id` | 空间数据所属坐标系；没有空间含义的消息不应伪造 frame |
| `source` | 稳定枚举或受控名称，用于辨认操作端、规划器、遥控器、backend 等来源 |

`run_id`、`producer_boot_id`、`channel_session_id`、`sequence` 和 `command_id` 共同防止旧包在重启或重连后复活。任何命令/许可消费者重启、transport 重连或 adapter 会话重建都必须更换 `run_id` 或建立双方确认的新 `channel_session_id`；完成握手并观察到新会话的递增消息前保持禁止运动。日志模块只记录这些关联，不成为控制链的前置条件。

身份权威固定如下：`session_manager` 是 `run_id` 和 `channel_session_id` 的唯一生成者；每个进程只生成自己的 `producer_boot_id`；`system_manager` 只消费这些 ID、协调 Lifecycle，并在 reset、重启或时钟后跳时请求 `session_manager` 轮换身份。这样不会形成 `system_manager <-> session_manager` 的启动依赖环，也不需要再增加一个 `run_manager`。

所有有副作用的 Service/Action 都用领域 operation/task/step-execution ID 幂等：同 ID 同 payload 返回既有响应/goal/result，同 ID 不同 payload 返回 `CONFLICT`，不得重复执行。`PrepareMission` 以 request ID 和规范化输入 hash 去重；ROS 2 Action goal UUID 只是传输标识，必须映射到领域 ID。

实际 ROS 2 IDL 一旦冻结，增加、删除或改变字段都必须经过目标 RMW 的兼容性构建和通信测试。不能兼容时应新建带 major 版本的类型/Topic/Service/Action，并提供显式 adapter；不能指望消息内部的 `schema_version` 在反序列化失败后补救。

### 3.2 时间质量

传感器和跨机 adapter 还应提供 `TimeQuality`：

| 字段 | 含义 |
| --- | --- |
| `source_stamp_valid` | 原始采集时间是否有效；MCU 时间戳为 0 时必须为 `false` |
| `clock_domain` | `SIM_TIME`、`SYSTEM_TIME`、`DEVICE_TIME` 等受控枚举 |
| `sync_state` | `SYNCED`、`DEGRADED`、`UNSYNCED`、`UNKNOWN` |
| `estimated_offset` / `uncertainty` | 若能够测得，报告跨时钟域偏差和不确定度 |
| `receive_stamp` | SOC/adapter 收到数据的时间，必须与原始采集时间分开 |

adapter 必须保留原始时间，不得把接收时间重新盖成“采集时间”。跨机器的 monotonic/steady clock 绝对值不得相互比较。

所有会导致运动或作业的命令、`ExecutionAuthorization`、`SystemReadiness`、`SafetyPermit` 和作业授权，同时带 `generated_stamp`、`max_transport_age`、`valid_for` 与 `TimeQuality`。前两项限制“从生成到接收最多多旧”，`valid_for` 限制“收到后最多保持多久”；两类条件必须同时满足。

标准 `Image`、`CameraInfo`、`PointCloud2`、`Imu` 和 `Odometry` 不携带本项目自定义 sequence，因此统一使用 `CORRELATION_REGISTERED_STREAM_HEADER`：关联键严格冻结为 `(active_transport_session_id, registered_stream_id, payload.header.stamp, payload.header.frame_id)`。`active_transport_session_id` 的唯一权威是所有 profile 都必须运行的 `session_manager` 所发布的当前 `TransportSessionState`，不得从待校验的 sidecar 自证。P1/P3 本地 DDS 会话由 `session_manager` 在 run/reset/restart 时生成；P2 或启用外部设备 transport 的 P3 会话只有在 transport-agnostic peer session 握手后才由 `session_manager` 确认。该值必须等于 sidecar 的 `context.channel_session_id`；`registered_stream_id` 不是发送端任意字符串，而是当前 profile manifest 中该 payload endpoint 登记且与 endpoint ID 相同的稳定 ID，接收端从订阅 binding 重建它。旧 session 的 sidecar 不得与新 session 的 payload 配对。

对应 `SensorSampleTiming` 必须逐字段满足：`context.channel_session_id == active_transport_session_id`、`stream_id == registered_stream_id`、`source_stamp == payload.header.stamp`、`source_frame_id == payload.header.frame_id`。关联缓存从 payload 或 sidecar 中先到者开始保留 `200 ms`；该值是 P1/P2 暂定契约，且不得小于 payload lifespan、sidecar lifespan 和对应 hard-drop age 的最大值。缓存仅用于等待配对，绝不延长样本可用年龄：payload 和 sidecar 各自到达时、二者形成配对时、配对被消费者使用时，都必须按 registered stream 重新检查源时间和接收时间年龄；camera image、CameraInfo、PointCloud2 超过 `80 ms`，IMU、Odometry 超过 `50 ms` 即拒绝，即使 key 仍在 200 ms 缓存内。同一活动 session 和 registered stream 在缓存窗口内，该四元组必须唯一；重复 key、缺失配对项、空 frame、无效或零 stamp、字段不相等、多个 sidecar 命中同一 payload、超过对应 hard-drop age 或缓存到期后才到达，均视为歧义、过期或无效并拒绝该时间质量声明和对应安全关键样本。不得把未匹配 sidecar 套到另一帧。`sample_sequence` 只用于 sidecar 自身连续性、缺口和乱序审计，不是标准 payload 字段，也不得参与冒充可由 payload 重建的关联键。可选 `device_sample_id` 只能作为附加审计证据，不能单独为上述标准 payload 建立关联。无法逐帧唯一关联时，不得宣称某一帧的时间质量已知。

P2 用 `EstablishTransportSession` 完成无旧 session 的两阶段启动。会话未 READY 前，跨机只允许 `transport/session_state` 的 `CLOSED/NEGOTIATING/DEGRADED` 权威租约、该 bootstrap RPC，以及进入隔离 session gate 的 ingress 会话证明包；证明包只能核对 peer/session/sequence/binding，验证后丢弃，绝不交付感知、控制或安全业务消费者，最终车辆命令和作业命令更不得发送。REQUEST 必须绑定当前 authority `run_id/producer_boot_id`、requester boot ID、request ID、非零且在 requester boot epoch 内唯一的 client nonce、profile、配置 hash、规范排序且去重的 required binding-set hash、请求时间与年龄上限；时钟未同步时，时间戳不能单独防重放，server 还必须按当前 authority epoch 和 steady-clock 接收窗口拒绝旧请求。幂等键是 `(requester_boot_id, request_id)`：每一阶段重试复用本阶段 ID 与相同 payload 才返回同一结果，同 ID 不同 payload 返回冲突。每个 requester boot 最多存在一个 pending profile session，其 steady-clock TTL 取 request `max_transport_age` 与 server cap 的更小值；过期即回到 `CLOSED`。新 REQUEST 原子关闭并替换旧 pending。REQUEST 的 `confirmed_channel_session_id` 必须全零；CONFIRM 必须使用新的 request ID、复用 client nonce 并精确回显上一响应 `session_state.context.channel_session_id`，除 phase、request ID 和 confirmed UUID 外，其余协商字段必须与 server 记录的 pending REQUEST 逐项一致。server 绝不采纳客户端自行生成的 UUID；针对已过期、已替换或字段不匹配 session 的 CONFIRM 只能返回 `CLOSED/SESSION_MISMATCH`，不能重激活旧会话。

只有 J6 `session_manager` 能生成候选 UUID。PC `session_peer` 校验响应回显的 request ID、nonce、authority run/boot 和 binding-set hash 后，再以 CONFIRM 阶段回送同一 UUID；旧 authority epoch 或旧响应不得覆盖更新会话。RPC `accepted=true` 只表示分配或确认完成，REQUEST 接受后状态为 `NEGOTIATING`，CONFIRM 后也不能直接产生 motion readiness；J6 还必须对 profile manifest 明确标为 `startup_proof_required` 的 peer-to-authority ingress 流收到首个身份已绑定、session 相同且 sequence 递增的隔离证明包，才发布 `READY`。首版集合为 raw sensor 与 timing、周期性 vehicle/work state 与 capabilities、energy、`/clock`、`joint_states`；命令 ACK 和 diagnostics 等事件型流只要求 route/link 已绑定，不等待首个业务事件。该集合属于 canonical binding-set hash。证明包不作为业务数据，READY 后各流必须重新发送新鲜样本；事件流首包真正到来时仍逐包验 session/sequence。authority-to-peer egress 由原子 RPC 响应和 transport health 证明，不等待运动命令首包，避免启动死锁。PC 只有看到确认后的权威状态才可给 raw payload sidecar 填该 ID。首版 UUID 覆盖整个 P2 profile，任一 required binding 重连都会轮换整个 session。native DDS 以 participant/GID（启用 SROS2 时再绑定 principal）、厂商 transport 以已认证连接身份绑定 peer；两者承载同一 RPC 和状态合同且底层实现必须原子二选一。adapter 只提供链路证据，不能发布权威会话状态。

### 3.3 能力、状态和错误

| 契约 | 作用 | 规则 |
| --- | --- | --- |
| `CapabilityMetadata` | 各能力类型共享的 backend instance/session、schema、配置哈希和 revision | 车辆、感知和作业分别扩展为 typed capabilities；不得用一个万能能力消息 |
| `ResultCode` | 机器可判断的结果 | 使用受控注册表中的稳定 `domain + code + severity + retryable/recovery_policy`；新增 code 不得改变旧 code 含义 |
| `detail` | 给人看的诊断文字 | 不能作为程序分支依据；`severity/detail` 也不能代替 code 和恢复策略 |
| `DiagnosticState` | 当前故障、首次/最近发生时间、锁存和复位条件 | 诊断模块可汇总，但不得重写原始故障所有权 |

密码、令牌、Cookie 和私钥不得进入 ROS 2 消息或日志。外部入口完成身份验证后，只传 `subject_id`、角色、入口来源和不含凭据的 `authz_context_id`。`mission_supervisor` 仍要做命令权限和状态校验；“已经登录”不等于“当前允许车辆执行”。

### 3.4 单位与无效值

- 物理量统一使用 SI：米、秒、弧度、米每秒、米每二次方秒。
- 坐标和旋转遵循 ROS 2/REP 常用右手系约定；相机 optical frame 单独按 optical 约定命名。
- 必填字段无效时应显式给出 `valid=false` 或错误码，不能用 0、空字符串或 NaN 猜测含义。
- 协方差必须说明排列与坐标系；未知和实际为零是两种状态，不能混用。

### 3.5 ROS 2 图上的接口登记

除 ROS 2 规定的 `/clock` 外，以下名称均为**机器人命名空间下的相对名称**，以后可部署为 `/robot_01/mission/state`，不把单车根路径写死。表中的类型名是本项目逻辑类型；实现接口包时可以按构建依赖拆包，但不得改变字段语义和所有权。

| 相对名称 | 种类 / 逻辑类型 | 权威端 | 主要使用者 |
| --- | --- | --- | --- |
| `mission/control` | Service / `MissionControl` | `mission_supervisor` server | M1/PWA gateway、语音、scheduler |
| `mission/prepare` | Action / `PrepareMission` | task compiler/validator | M1/PWA gateway、语音 gateway |
| `mission/plan/get` | Service / `GetMissionPlan` | immutable plan store | supervisor、task executor、证据模块 |
| `mission/execute` | Action / `ExecuteMission` | `task_executor` server | `mission_supervisor` |
| `mission/state` | Topic / `MissionState` | `mission_supervisor` | 操作端、task executor、证据模块 |
| `mission/execution_authorization` | Topic / `ExecutionAuthorization` | `mission_supervisor` | task executor、arbiter、safety gate、work interlock |
| `schedule/manage` | Service / `ManageSchedule` | scheduler | M1/PWA gateway |
| `schedule/state` | Topic / `ScheduleState` | scheduler | M1/PWA、证据模块 |
| `interaction/recognized_utterance` | Topic / `RecognizedUtterance` | voice gateway | task compiler、交互评测 |
| `perception/detections` | Topic / `DetectionObservationArray` | 当前 profile 的 perception backend | target localizer、感知评测 |
| `perception/capabilities` | Topic / `PerceptionCapabilities` | 当前 profile 的 perception backend | readiness、target localizer、评测 |
| `perception/localized_targets` | Topic / `LocalizedTargetArray` | `target_localizer` | semantic map、target manager、评测 |
| `semantic_targets/state` | Topic / `SemanticTargetStateArray` | `semantic_litter_map` | supervisor、规划、操作端、评测 |
| `semantic_targets/update` | Service / `UpdateSemanticTargetState` | `semantic_litter_map` server | supervisor、target task executor、result verifier |
| `localization/state` | Topic / `LocalizationState` | localization/state estimator boundary | 规划、感知定位、安全、readiness、评测 |
| `environment/obstacles` | Topic / `ObstacleTrackArray` | obstacle fusion/tracker | 局部规划、安全、评测 |
| `environment/hazards` | Topic / `HazardArray` | condition/boundary fusion | 规划、安全、任务、评测 |
| `map/state` | Topic / `MapState` | `map_manager` | 任务、定位、规划、操作端 |
| `map/build` | Action / `BuildMap` | mapping executor | task executor、授权操作端 |
| `map/manage` | Service / `ManageMap` | `map_manager` server | supervisor、操作端、部署工具 |
| `task/navigate_to_pose` | Action / `NavigateToPose` | navigation executor | `task_executor` |
| `task/execute_coverage` | Action / `ExecuteCoverage` | coverage executor | `task_executor` |
| `task/clean_target` | Action / `CleanTarget` | target task executor | `task_executor` |
| `vehicle/command_candidate` | Topic / `VehicleCommandCandidate` | 已登记候选源可多发布者 | `command_arbiter` |
| `vehicle/command_selected` | Topic / `SelectedVehicleCommand` | `command_arbiter` | `safety_gate`、证据模块 |
| `safety/permit` | Topic / `SafetyPermit` | `safety_monitor` | `safety_gate`、work interlock、证据模块 |
| `safety/state` | Topic / `SafetyState` | `safety_monitor` | supervisor、操作端、readiness |
| `safety/reset` | Service / `ResetSafety` | `safety_monitor` server | 授权操作端/维护 gateway |
| `vehicle/command_authorized` | Topic / `AuthorizedVehicleCommand` | `safety_gate` | 当前 profile 的 vehicle backend |
| `vehicle/state` | Topic / `VehicleState` | 当前 profile 的 vehicle backend | 状态估计、控制、安全、任务、操作端 |
| `vehicle/command_ack` | Topic / `VehicleCommandAck` | 当前 profile 的 vehicle backend | safety gate、控制、证据模块 |
| `vehicle/capabilities` | Topic / `VehicleCapabilities` | 当前 profile 的 vehicle backend | readiness、规划、控制、安全 |
| `work/cleaning_command_candidate` | Topic / `CleaningCommandCandidate` | work coordinator | work safety interlock |
| `work/cleaning_command_authorized` | Topic / `AuthorizedCleaningCommand` | work safety interlock | 当前 profile 的 work backend |
| `work/state` | Topic / `WorkDeviceState` | 当前 profile 的 work backend | supervisor、安全、操作端 |
| `work/command_ack` | Topic / `WorkCommandAck` | 当前 profile 的 work backend | work coordinator、证据模块 |
| `work/capabilities` | Topic / `WorkDeviceCapabilities` | 当前 profile 的 work backend | readiness、任务、work coordinator |
| `work/cleaning_verification` | Topic / `CleaningVerification` | `result_verifier` | CleanTarget executor、semantic map、评测 |
| `energy/state` | Topic / 标准 `sensor_msgs/BatteryState` 或 `EnergyState` | energy backend | readiness、supervisor、操作端 |
| `system/readiness` | Topic / `SystemReadiness` | `system_manager` | supervisor、safety gate、work interlock、操作端 |
| `transport/session_state` | Topic / `TransportSessionState` | 当前 profile 唯一的 `session_manager`；adapter 只提供握手证据 | readiness、安全、传感器封装、证据模块 |
| `transport/session/establish` | Service / `EstablishTransportSession` | `session_manager` server | 当前 profile 非权威 `session_peer` client |
| `diagnostics/state` | Topic / `DiagnosticStateArray` | diagnostics aggregator | system manager、操作端、证据模块 |
| `tf` / `tf_static` | 标准 TF Topic | 按第 10 节逐边唯一所有者 | 定位、规划、感知、安全、评测 |

`vehicle/command_candidate` 是有意允许多个登记来源竞争的候选入口；除此以外，表中标为权威端的正式状态和命令不得有第二个发布者。ROS 2 本身不会因为 Topic 同名就自动阻止冒名发布，启动门禁还必须检查发现的发布者身份、数量和 QoS。

## 4. 任务与上位机接口

### 4.1 权限边界

```text
自然语言/语音 -> PrepareMission -> 不可变且已校验的 MissionPlan
                                      ↓
M1/PWA、语音、定时器只提交“开始、暂停、恢复、返航、取消”等意图
        ↓
MissionControl Service
        ↓ mission_supervisor 校验身份、当前状态、系统就绪和安全条件
ExecuteMission Action
        ↓ task_executor 执行受约束任务图
导航 / 覆盖规划 / 作业动作
```

M1/PWA 只保存显示所需的缓存，不拥有机器人任务状态。刷新页面或更换操作端后，界面必须从 `MissionState` 重新得到机器人真实状态，不能把本地按钮状态回写成机器人状态。

### 4.2 `PrepareMission` Action：自然语言到已校验计划

`RecognizedUtterance` 由 voice gateway 发布，至少包含 utterance ID、采集时间、locale、识别文本、ASR 置信度、ASR 模型/词表版本、拒识状态和证据引用。这样 BL-04 能分别统计语音识别与任务分解，不把两个错误混成一个指标。

`PrepareMission` Goal 接收 utterance ID 或结构化文本请求、source、地图/策略版本和请求者上下文；Feedback 报告 parsing、compiling、validating 阶段；Result 只返回：

- `VALIDATED`：不可变 `mission_plan_id + plan_revision + plan_hash` 及证据引用；
- `REJECTED`：稳定错误码、无法解析的意图/参数和拒绝原因。

结果由 immutable plan store 保存，`GetMissionPlan` 只读返回同一哈希的计划快照。校验后不得原地修改；任何编辑生成新的 revision/hash 并重新校验。该 Action 可以由规则编译器或大模型辅助实现，但输出必须经过同一个 typed validator。

### 4.3 `MissionControl` Service

所有操作入口共享同一服务语义，禁止语音、定时器和上位机各建一套控制通道。

请求：

| 字段 | 含义 |
| --- | --- |
| 公共标识 | `schema_version`、`request_id`、`source`、`subject_id`、`authz_context_id` |
| `intent` | `START`、`PAUSE`、`RESUME`、`RETURN_HOME`、`CANCEL`、`STOP` 中的一个 |
| `mission_plan_id` / revision / hash | `START` 时引用已经校验且不可变的任务计划快照；其他意图可为空 |
| `target_mission_id` | 控制现有任务时必填，防止误操作新任务 |
| `expected_state_revision` | 可选的乐观并发检查；防止两个操作端基于旧界面互相覆盖 |
| `reason` | 人工或上游系统给出的说明，只用于审计 |

响应：

| 字段 | 含义 |
| --- | --- |
| `accepted` | supervisor 是否接受该意图；Service 返回成功不等于任务已经完成 |
| `mission_id` | 被创建或被控制的机器人任务 ID |
| `state` / `state_revision` | 接受或拒绝时的实际任务状态快照 |
| `result_code` / `detail` | 拒绝、幂等重放、状态冲突或权限不足的稳定原因 |

`STOP` 是受控停车并结束任务；`CANCEL` 是取消任务并按任务策略收尾；物理急停和安全停机不经过本服务，也不能被本服务解除。

Service 幂等键为 `(source, subject_id, request_id)`：同一键和同一 payload 返回原响应；同一键但 payload 不同返回 `CONFLICT`，不得执行。幂等记录至少覆盖 BL-04 定义的最大重试/断线恢复窗口。

### 4.4 `ExecuteMission` Action

`mission_supervisor` 接受 `START` 后，以 Action 调用 `task_executor`。它适合分钟级长任务，提供反馈、取消和最终结果；上位机仍以 `MissionState` 为唯一显示真相。

| 部分 | 必须字段 |
| --- | --- |
| Goal | 公共标识、`mission_id`、不可变 plan ID/revision/hash、地图 ID/版本、策略版本 |
| Feedback | 当前 step、完成/可达/遗漏面积、路径或目标进度、重试次数、降级状态、最近事件码 |
| Result | `COMPLETED`、`CANCELED`、`STOPPED`、`FAILED`、`SAFETY_STOPPED`，逐步骤结果、未完成区域/目标和稳定原因码 |

Action 的 cancel 只表示“请求取消”。任务必须在车辆和作业装置进入定义好的安全状态后，才报告最终取消完成。

`MissionControl.CANCEL` 使 Action 以 `CANCELED` 结束并进入 `MissionState=CANCELED`；`MissionControl.STOP` 使 Action 以 `STOPPED` 结束并进入 `MissionState=STOPPED`。两者都要先完成安全收尾。

ROS 2 Action 原生 goal UUID 必须映射到领域 `mission_id/task_id`。同一领域任务的网络重试返回已有 goal/result，不得创建第二个实际动作。

### 4.5 `MissionState` Topic：唯一机器人任务状态

唯一发布者是 `mission_supervisor`。状态枚举冻结为：

```text
IDLE -> STARTING -> RUNNING -> PAUSING -> PAUSED
                      |           |          |
                      +-------> RETURNING <--+
                      |
                      +-------> CANCELING -> CANCELED
                      |
                      +-------> STOPPING -> STOPPED

终态或受限状态：COMPLETED / CANCELED / STOPPED / FAILED / SAFETY_STOPPED
```

消息至少包含 `mission_id`、`state`、`state_revision`、当前 step、整体进度、最后转换原因、是否可请求暂停/恢复/返航/取消，以及 supervisor 认为的下一允许意图。

约束：

- `PAUSED` 必须在车辆确认停止、作业装置进入安全状态后发布；减速和收尾期间是 `PAUSING`。
- `SAFETY_STOPPED` 表示安全链已阻止任务继续，不表示急停条件已经解除。
- 解除急停、节点重启或网络恢复只允许重新评估，不得自动恢复到 `RUNNING`。
- `COMPLETED`、`CANCELED`、`STOPPED` 和 `FAILED` 是业务结果，不代替安全状态和系统 readiness。

`COMPLETED/CANCELED/STOPPED/FAILED` 经结果确认后才可回到 `IDLE`。`SAFETY_STOPPED` 在故障解除和人工确认后只能进入 `PAUSED`、`STOPPING` 或 `FAILED`，不得直接跳回 `RUNNING`。

### 4.6 `ExecutionAuthorization`：supervisor 存活租约

`mission_supervisor` 在允许任务执行期间持续发布短期 `ExecutionAuthorization`。它至少包含 `mission_id`、授权模式 `AUTONOMOUS/TELEOP/TEST`、允许的候选 source、授权 ID、`run_id`、`producer_boot_id`、`channel_session_id`、`sequence`、`generated_stamp`、`max_transport_age`、`valid_for` 和撤销原因。

task executor、command arbiter、safety gate 和 work safety interlock 都要校验这条租约。supervisor 崩溃、任务结束、操作模式切换或租约过期后，新的车辆/作业候选命令不得被授权，已有最终命令随后按有效期停车/关闭。它只证明“业务上允许这个来源提出动作”，不能替代 `SystemReadiness` 或 `SafetyPermit`。

以后启用连续人工遥控时也必须先取得 `TELEOP` 授权，遥控数据自身还要有更短的新鲜度检查。M1 的“开始、暂停、返航”等高层意图不属于连续遥控流。

### 4.7 受约束任务 DSL

大模型只输出版本化任务计划，不得输出 `cmd_vel`、转向、制动、CAN、任意脚本或自由 JSON。任务计划应由下列 typed contract 组成：

| 类型 | 内容 |
| --- | --- |
| `MissionPlan` | 计划 ID/revision/hash、schema 版本、来源文本哈希、地图/策略版本、typed step 集合和有向边 |
| `NavigateStep` | 目标位姿/命名地点、容差策略、不可达处理 |
| `CoverageCleanStep` | 作业区域、禁行区、覆盖策略引用、清扫模式 |
| `CleanTargetStep` | 语义目标 ID、接近策略、复核策略、失败重试上限 |
| `WaitStep` | 明确的时间或状态条件；不能执行任意表达式 |
| `ReturnHomeStep` | 已登记 home/dock ID 和失败策略 |
| `MissionEdge` | 前一步结果枚举、下一 step ID；必须能检查循环和终止条件 |

`task_compiler/validator` 必须拒绝未知 step 类型、越界参数、不可解析地图引用、无终点循环和越权动作。以后增加机械臂任务时新增 typed step，不修改已有清扫语义。

### 4.8 定时任务

`ScheduleSpec` 至少包含 `schedule_id`、计划 ID、IANA 时区、触发类型/规则、启用状态、生效区间和错过触发策略 `SKIP/RUN_ONCE/RESCHEDULE`。新增、修改、启停使用管理 Service；当前配置和最近触发结果使用状态 Topic。

定时器到点后也只能向 `MissionControl` 提交 `START`。当前基线不提供任务排队：如果系统未就绪、已有冲突任务或安全条件不满足，supervisor 以 `NOT_READY/BUSY/SAFETY_DENIED` 等稳定原因拒绝；以后若增加队列，必须同时新增 queue ID、状态、过期和取消契约。

对应需求：R-CLN-003、R-CLN-004、R-HMI-001 至 R-HMI-003、R-TASK-001 至 R-TASK-003、P-ARCH-006、P-ARCH-007。

## 5. 感知、目标定位与语义地图

### 5.1 两级感知契约

```text
原始相机/雷达数据
  ↓
pc_perception_backend 或 j6_perception_backend
  ↓ 同一 `DetectionObservationArray`，仍属于传感器采集时刻和 sensor frame
target_localizer
  ↓ 查询采集时刻 TF、融合深度/地面约束
`LocalizedTargetArray`，位于 map frame
  ↓
semantic_litter_map / target_manager
```

模型推理与 TF 定位必须分开。否则 PC 和 J6 的模型差异会污染地图坐标逻辑，也无法分别测量“识别准确率”和“定位误差”。

### 5.2 `DetectionObservationArray`

| 字段 | 含义 |
| --- | --- |
| 原始 `header` | 必须保留采集时间和传感器 frame |
| `model_id` / `model_version` / `label_set_version` | 用于 PC/J6 一致性和量化误差审计 |
| `observation_id` | 单次观测 ID |
| `class_id` / `score` | 受控类别字典和置信度 |
| `bbox_2d` / 可选 mask | 图像空间检测结果；mask 编码必须版本化 |
| 可选 `position_sensor` / covariance | 模型或深度链能够直接测得时给出；不能猜测 |
| `validity` / `result_code` | 输入缺失、模型失败、超时或降级状态 |
| `time_quality` | 跨机或设备采集时间的可信程度 |

P1 的 PC backend 和 P2/P3 的 J6 backend 必须输出相同类别、单位、无效值和时间语义。允许模型内部张量和量化格式不同。

`PerceptionCapabilities` 在公共 `CapabilityMetadata` 上增加输入模态、类别字典版本、是否输出 mask/深度/协方差、允许的图像规格和已验证的运行模式。能力变化或模型热切换必须先撤销相关 readiness，停车后重新登记和验证，不能让下游在运行中猜字段。

### 5.3 `LocalizedTargetArray`

由 `target_localizer` 唯一发布，至少包含：

- `observation_id`、可选的短期 `perception_track_id`、类别与置信度；
- `map_id`、`map_revision`、`frame_id=map`；
- 目标位置/姿态、协方差、定位方法和数据年龄；
- 使用的 TF 时间、是否成功做了时间对齐；
- `VALID/STALE/UNLOCALIZED/OUT_OF_MAP` 等状态和原因码。

必须查询图像采集时刻的 TF。超出 TF 缓存或时间质量不足时，丢弃或输出明确降级状态，不得用“最新 TF”冒充采集时刻位置。

### 5.4 `SemanticTargetState` 与去重

`semantic_litter_map`/target manager 边界唯一分配稳定 `target_id`，并拥有状态：

```text
DETECTED / ASSIGNED / APPROACHING / CLEANING / CLEANED / FAILED / STALE
```

状态包含地图版本、首次/最近观测、位置协方差、分配的任务 ID、清扫前后证据引用和失败原因。模型重复看到同一垃圾不得自动生成多个清扫任务；清扫后目标消失也不能仅凭一帧立即判成功。

状态更新只能通过 `UpdateSemanticTargetState` Service，带 `request_id + target_id + expected_target_revision + requested_transition + evidence_ref`。同一 revision 的并发写入只允许一个成功，其余返回 `CONFLICT`；executor、verifier 和 semantic map 不得直接各发一份“最终状态”。

### 5.5 安全障碍感知与垃圾感知分开

垃圾检测失效时可以停止创建新垃圾任务；只要独立的定位、边界和障碍安全链仍完整，车辆不必无条件急停。反过来，垃圾检测正常绝不能代替动态障碍、路沿/跌落、边界和定位质量判断。

| 逻辑接口 | 最小字段 | 权威与用途 |
| --- | --- | --- |
| `LocalizationState` | map ID/revision、pose/covariance、质量等级、是否重定位、数据年龄、状态和原因码 | 定位/状态估计边界唯一发布；规划、安全、target localizer 和 BL-04 共用 |
| `ObstacleTrackArray` | 采集时间/frame、静/动态类别、位置/速度/协方差、轮廓、track age、预测有效期、整体 validity | obstacle fusion/tracker 唯一发布；局部规划和 safety_monitor 消费 |
| `HazardArray` | `BOUNDARY/DROPOFF/WATER/LEAF_PILE/NO_GO`、区域/边界几何、严重度、置信度、数据年龄、建议降级、原因码 | condition/boundary fusion 发布观测；planner/safety 决定最终约束 |

感知输出的“建议降级”不是安全许可。safety_monitor 必须结合车辆状态、地图和新鲜度作出 `SafetyPermit`；关键定位、障碍或边界数据过期时默认保守停车。积水/落叶接口能先支撑 P1 识别和降级测试，但不能代替 P3 的机械、电气和真实清扫能力证明。

传感器输入优先复用 ROS 2 标准消息，如 `sensor_msgs/Image`、`CameraInfo`、`PointCloud2`、`Imu` 和 `nav_msgs/Odometry`。若标准消息不能表达时间质量或设备状态，使用关联状态消息补充，不篡改标准字段含义。

对应需求：R-PERC-001、R-PERC-002、R-PERF-003、R-SAFE-001、R-SAFE-002、R-CLN-005、R-CLN-006、D-MAP-001、P-ARCH-001、P-ARCH-002。

## 6. 地图、规划、覆盖和作业进度

### 6.1 地图身份

所有依赖地图的目标、禁行区、覆盖区域和证据都必须带 `map_id + map_revision`。地图重建、编辑或坐标原点变化时更新 revision；无法安全转换旧目标时必须拒绝，而不是静默套用。

`MapState` 由 `map_manager` 发布，至少包含地图身份、frame、创建/更新时间、范围、保存状态、定位兼容版本和当前是否可用于导航。具体栅格、点云或语义图可使用标准消息或独立数据服务，不把大型地图塞进任务状态。

`BuildMap` Action 明确建图生命周期：Goal 包含 `NEW/EXTEND`、可选初始地图、目标区域/资源策略和 `request_id`；Feedback 包含有效建图面积、轨迹/闭环质量、资源占用和降级状态；Result 返回 map ID/revision、artifact hash、保存位置引用和稳定结果码。

`ManageMap` Service 提供 typed `SAVE/LOAD/LIST/ACTIVATE`，每次请求带 map ID/revision/hash 和幂等 ID。激活新地图必须在车辆已停、任务/控制租约撤销后完成，并触发定位、目标和任务引用重新校验。这样 P1/P2 的“建图演示”是可记录的正式流程，不依赖手工拷文件。

### 6.2 内部长任务 Action

`task_executor` 根据 typed step 调用明确的长任务接口：

| Action | Goal | Feedback | Result |
| --- | --- | --- | --- |
| `NavigateToPose` | 地图版本、目标位姿、运动策略 | 当前路径进度、重规划、阻塞原因 | 到达/不可达/取消/安全停止及误差 |
| `ExecuteCoverage` | 作业区域、禁行区、覆盖/清扫策略 | 可达、已覆盖、遗漏、重复面积和当前分区 | 完成、部分完成、不可达区域和原因 |
| `CleanTarget` | 目标 ID、接近/清扫/复核策略 | 接近、装置执行、复核阶段 | 只能依据 `CleaningVerification` 给出 CLEANED/FAILED/INCONCLUSIVE/RETRY_EXHAUSTED |

实现可以复用成熟 ROS 2 导航接口，但必须用 adapter 保持上述领域语义，不让某个算法库的私有状态成为 supervisor 的业务状态。这里的 `NavigateToPose` 等是逻辑类型名，不宣称与 `nav2_msgs` 同名 Action 可直接互换；实际 IDL 应使用不混淆的领域类型名或明确 wrapper。

覆盖指标的精确面积定义、采样分辨率、重复率算法和合格阈值由 BL-04 固定；BL-03 先保证反馈中具备原始分子、分母、地图版本和不可达原因。

### 6.3 清扫结果的唯一复核输出

`result_verifier` 是清扫结果判断的唯一权威，发布 `CleaningVerification`：target/area ID、任务 ID、清扫前后 observation ID、验证方法/模型版本、置信度、`VERIFIED/FAILED/INCONCLUSIVE`、稳定原因码和 evidence ref。

work backend 的 `APPLIED`、车辆经过目标点、刷盘开启或单帧目标消失都不能单独生成 `CLEANED`。`CleanTarget` 只能引用 verifier 结果，semantic map 再通过带 revision 的状态更新把目标迁移为 `CLEANED/FAILED`。

对应需求：R-CLN-001、R-CLN-002、D-CLN-001、R-PERF-002、R-PERF-005、R-PLAN-001、R-HIL-003。

## 7. 车辆命令：从候选到唯一可执行命令

### 7.1 固定的四段链路

```text
轨迹控制 / 受控人工接管 / 测试源
  ↓ VehicleCommandCandidate
command_arbiter
  ↓ SelectedVehicleCommand
safety_monitor ── SafetyPermit + SafetyState
  ↓
safety_gate
  ↓ AuthorizedVehicleCommand（唯一正式软件执行命令）
vehicle_backend
  ↓
Gazebo 或 CAN/真实底盘
```

规划器、supervisor、遥控器和 safety_monitor 都不能直接写 Gazebo 或 CAN。`vehicle_backend` 只能订阅 `AuthorizedVehicleCommand` 作为正式运动入口。

### 7.2 车辆命令公共语义

`VehicleCommandCandidate`、`SelectedVehicleCommand` 和 `AuthorizedVehicleCommand` 复用同一运动目标语义，至少包含：

| 字段 | 含义 |
| --- | --- |
| 会话与幂等 | `run_id`、`producer_boot_id`、`channel_session_id`、`command_id`、`sequence` |
| `valid_for` | 本消息抵达后允许保持的最大剩余时间，不是“每经过一跳重新发满”的新 TTL |
| `generated_stamp` / `max_transport_age` | 原始命令生成时间和允许的最大端到端传输年龄；与 `TimeQuality` 一起检查 |
| `target_backend_session_id` | 目标 backend 当前实例/会话；backend 重启后必须变化，旧命令不得作用于新实例 |
| `source` / `priority_class` | 来源和允许的优先级类别；发布者不能自行冒充更高权限 |
| `valid_fields` | 明确本条命令哪些字段有效，未声明字段不得沿用旧值 |
| `longitudinal_mode` | `SPEED/ACCELERATION/STOP`；三种模式的目标字段互斥 |
| `target_speed` | 仅 `SPEED` 有效的纵向速度目标 |
| `target_acceleration` | 仅 `ACCELERATION` 有效的纵向加速度目标；负值表示减速 |
| `acceleration_limit` / `deceleration_limit` | 无论何种模式都不可突破的纵向边界，不等于目标值 |
| `front_wheel_angle` | 等效前轮转角，不使用方向盘角度或归一化百分比 |
| `front_wheel_angle_rate_limit` | 等效前轮转角变化率上限，不是另一个转角目标 |
| `gear` | `P/N/D/R` 等受控枚举，以 capabilities 为准 |
| `stop_mode` | `COAST/HOLD/CONTROLLED_BRAKE/MAX_AVAILABLE_BRAKE` 等受控语义 |

不在 BL-03 冻结油门、刹车踏板百分比、CAN 原始值或某底盘私有挡位。real backend 根据实测标定把目标速度、减速度、转角和 `stop_mode` 映射到底盘协议。

`SafetyPermit` 不携带运动目标，只复用会话/新鲜度 metadata，并表达允许、限制和禁止条件；它不能被当成第二条车辆命令。

signed speed 与挡位必须一致：正向速度只配允许前进的挡位，负向速度只在 capabilities 支持倒车且挡位为 `R` 时有效；换挡前车辆必须被确认静止。`MAX_AVAILABLE_BRAKE` 只是软件请求 backend 使用当前可用的最大制动能力，不等同于物理急停，也不能解除硬件限制。

### 7.3 四种消息各自增加什么

| 消息 | 唯一发布者 | 额外内容 | 失效结果 |
| --- | --- | --- | --- |
| `VehicleCommandCandidate` | 每个登记的候选源各自发布在受控入口 | source、候选优先级、任务/遥控租约 ID、控制器状态 | arbiter 丢弃 |
| `SelectedVehicleCommand` | `command_arbiter` | 被选 source、选择原因、被拒候选摘要 | safety_gate 不得沿用旧选择 |
| `SafetyPermit` | `safety_monitor` | `DENY/LIMIT/ALLOW`、速度/加速度/转角限制、work enable/限制、许可 ID、锁存故障 | 默认 `DENY`，work 禁止 |
| `AuthorizedVehicleCommand` | `safety_gate` | 原候选命令 ID、许可 ID、实际施加限制、最终停车原因 | backend 主动制动并进入安全状态 |

`SafetyState` 是可显示的安全状态快照；`SafetyPermit` 是短租约。仅有 `SafetyState=OK` 不能让车动。

work safety interlock 也直接校验 `SafetyPermit` 中的 work enable/限制；safety monitor 崩溃或 permit 过期时，车辆与作业装置都必须进入安全状态。

safety permit 被撤销时，safety_gate 应立即发布授权停车命令；如果 safety_gate 崩溃，backend 仍必须因最终命令 TTL 到期自行停车。停车不能依赖“一次零速度消息”成功送达。

### 7.4 本地 TTL 计算

```text
本机有效截止时刻
= receive_steady_time + min(message.valid_for, 本地配置允许上限)
```

不同机器不交换或比较 steady clock 的绝对值。ROS 时间用于传感器融合、TF 和证据时间线；steady clock 用于命令超时、心跳和安全租约。DDS Deadline/Liveliness 只辅助诊断，不能代替应用层看门狗。

接收时刻 TTL 只能防止“收到后长期保持”，不能单独证明网络中的首包足够新。因此还必须同时满足：`run_id/channel_session_id/target_backend_session_id` 与当前握手一致、序号递增、QoS 只保留最新值、时钟已同步时用 `generated_stamp/max_transport_age` 检查端到端年龄。若跨机时钟和 transport 都无法给出可验证的数据年龄上界，P2 闭环的 motion readiness 必须为 false。新连接或消费者重启后，不接受旧会话的第一包来启动运动。

派生命令的剩余有效期只能递减：arbiter、safety gate、work interlock 和 transport 都要扣除本地驻留时间，并取上游命令、`SystemReadiness`、`ExecutionAuthorization`、`SafetyPermit`、backend session 与本地上限中最早到期者；不得重新赋予完整 `valid_for`。`SelectedVehicleCommand` 和 `AuthorizedVehicleCommand` 保留 `origin_command_id` 与派生 ID 链，便于审计是否被续命。

### 7.5 车辆状态与命令回执

`VehicleState` 由 backend 权威发布，P1/P2/P3 使用同一语义：backend instance/session、实际速度、加速度、等效前轮转角、挡位、运动模式、停车状态、驱动/转向/制动可用性、故障、里程计来源和数据新鲜度。

`VehicleCommandAck` 至少包含收到的 `command_id`、`ACCEPTED/REJECTED/EXPIRED/APPLIED/SUPERSEDED`、拒绝原因、backend 会话、实际执行状态引用。Ack 证明命令到达和处理，不单独证明车辆已经达到目标运动状态；后者必须看 `VehicleState`。

`VehicleCapabilities` 在公共 metadata 上至少增加 wheelbase、control frame、footprint/version、前进/倒车速度范围、加减速度范围、等效前轮转角/角速度范围、挡位、制动模式和每项能力的 `VERIFIED/DESIGN_ONLY/UNAVAILABLE`。`DESIGN_ONLY` 可以用于 P1 规划，但不能冒充实车已验证。

对应需求：R-SAFE-003 至 R-SAFE-005、D-SAFE-001、D-SAFE-002、R-PLAN-001、P-ARCH-004、P-KIN-001、P-TIME-001。

## 8. 清扫装置与机械臂预留边界

### 8.1 通用管理契约

通用作业装置边界可以为清扫器和未来扩展共享：

- `WorkDeviceCapabilities`：设备类型、支持动作、限制、反馈能力；
- `WorkDeviceState`：启停、当前任务、健康、容量/堵转等设备状态；
- `WorkDeviceFault`：故障码、锁存、复位条件；
- Action 公共语义：任务 ID、反馈、取消、结果和证据关联；
- 作业安全联锁状态。

它们不能共享任意 JSON、字符串动作名或一个不断扩大的万能动作枚举。

### 8.2 清扫专用 typed contract

`CleaningCommand` 至少表达 device ID、明确模式、启停、刷盘/吸尘/喷水等已声明能力、`valid_fields`、目标强度、容量限制、任务 ID 和所依据的 interlock revision。具体设备没有某能力时通过 capabilities 拒绝，不能静默忽略。

`CleaningCommandCandidate` 和 `AuthorizedCleaningCommand` 与车辆命令一样携带 `run_id`、`producer_boot_id`、`channel_session_id`、`command_id`、`sequence`、`generated_stamp`、`max_transport_age`、`valid_for` 和目标 backend session。授权命令期限取候选命令、`ExecutionAuthorization`、作业安全联锁和 backend session 中的最早者；interlock/adapter 不得重新赋予完整 TTL，过期默认安全关闭。

命令链固定为：

```text
work_device_coordinator
  ↓ CleaningCommandCandidate
work safety interlock
  ↓ AuthorizedCleaningCommand
work_device_backend
  ↓
仿真清扫模型或真实清扫装置
```

装置 backend 必须检查上游命令新鲜度；在它下方，Gazebo 装置执行器或真实装置控制器还必须有独立 enable/命令 watchdog。这样即使 ROS 2 work backend 本身崩溃，执行端也会因命令流消失进入安全状态。车辆急停、姿态/速度不允许、装置故障或授权租约超时后，装置进入定义的安全状态，并反馈确定结果。

`WorkCommandAck` 回传 authorized/origin command ID、backend session、`ACCEPTED/REJECTED/EXPIRED/APPLIED/SUPERSEDED`、稳定原因码和对应 `WorkDeviceState`。`WorkDeviceState` 回显 last accepted/applied command ID、当前 enable/mode、device ID、容量当前值/满载状态/有效性/阈值来源和数据新鲜度。Ack 不能代替装置实际状态或清扫结果复核。

`WorkDeviceCapabilities` 还应包含 nominal cleaning swath/footprint、模式和强度范围、容量反馈、标定/配置版本，以及 `VERIFIED/DESIGN_ONLY/UNAVAILABLE` 证据等级。仿真中配置 600 mm 只能标为设计值，不能标为实体已验证。

低电量优先使用标准 `sensor_msgs/BatteryState`；设备不能完整映射时用 `EnergyState` 补充剩余续航、充电/回充能力、有效性和阈值来源。energy 与容量满进入 readiness 和 supervisor 的返航/停止策略，但具体阈值由 BL-04 与硬件试验确定。

### 8.3 机械臂扩展边界

本阶段不新增或实现任何 arm-specific 接口。只有在赛事方确认抓取为正式必做项、团队重新通过范围和接口评审后，才新增独立的 arm capabilities、末端执行器、关节状态、轨迹/抓取 Action 和安全工作空间接口。不得提前把未知机械臂关节、控制频率和厂商协议塞进清扫消息。

对应需求：R-CLN-002、R-DEL-003、R-DEL-007、R-PERF-001、R-MAINT-001、D-CLN-001、P-ARCH-005、P-FAIL-001。

## 9. 四套状态必须分开

| 状态 | 唯一所有者 | 回答的问题 | 不能用来回答 |
| --- | --- | --- | --- |
| ROS Lifecycle | 各节点；`system_manager` 只协调 | 节点是否已配置、激活、停用或出错 | 车辆是否获准运动 |
| `SystemReadiness` | `system_manager` | 运动所需模块、TF、传感器、backend 是否新鲜且满足能力 | 当前任务是否已开始 |
| `MissionState` | `mission_supervisor` | 业务任务处在哪一步，能否接受暂停/返航等意图 | 急停是否解除 |
| `SafetyState` / `SafetyPermit` | `safety_monitor`；物理急停由硬件最终负责 | 当前是禁止、限速还是允许，故障是否锁存 | 任务是否完成 |

车辆运动至少同时满足：

```text
关键节点 Active
AND SystemReadiness 租约有效
AND backend/执行端就绪
AND 当前任务或人工控制授权有效
AND 候选命令有效
AND SafetyPermit 有效
AND 无急停锁存
AND AuthorizedVehicleCommand 未过期
```

`SystemReadiness` 至少包含 `run_id`、`producer_boot_id`、`channel_session_id`、`sequence`、`generated_stamp`、`max_transport_age`、`valid_for`、profile、配置版本、必需组件清单、组件新鲜度、TF 完整性、时间模式一致性、backend instance/capabilities、是否允许接收 START 和不就绪原因。它以 volatile、keep-last 1 周期发布，是会过期的状态租约，不是一条永久的“Ready=true”；新订阅者不能从持久化缓存获得运动就绪许可。

`safety_gate` 必须直接校验 `SystemReadiness + ExecutionAuthorization + SafetyPermit` 三条短租约及最终命令新鲜度，不能只看 `MissionState=RUNNING` 或某个持久化状态快照。work safety interlock 同样直接校验 readiness、execution authorization 和作业安全条件。

### 9.1 受控安全复位

`ResetSafety` Service 请求包含 request/subject/authz context、待复位 fault/latch ID、`expected_safety_revision` 和原因。只有故障源已消失、车辆确认停止、装置安全、权限满足，而且物理急停已在硬件侧复位时，safety_monitor 才能接受软件锁存复位。

Service 接受只表示可以重新进入 readiness 和安全检查，不表示恢复任务，更不直接产生 `SafetyPermit=ALLOW`。复位后仍需重新门禁和显式 `RESUME/START`；软件 Service 永远不能代替物理急停复位。

## 10. TF 与坐标所有权

### 10.1 冻结的业务 TF 树

```text
map
 └── odom
      └── base_link                 # 固定为阿克曼后轴中心
           ├── camera_link
           │    └── camera_optical_frame
           ├── lidar_link
           ├── imu_link
           └── work_device frames
```

| 变换 | 唯一发布者 | 语义 |
| --- | --- | --- |
| `map -> odom` | 定位模块 | 吸收建图、闭环和重定位的全局修正，允许跳变 |
| `odom -> base_link` | 状态估计模块 | 高频、连续、局部平滑，不得因全局重定位跳变 |
| `base_link -> 固定传感器/装置` | 唯一 robot model/static TF 发布边界 | 来自统一标定和版本化模型 |
| 活动关节 TF | 唯一 `robot_state_publisher` + 权威 `joint_states` | 用于转向或活动装置，禁止设备驱动重复发布同一边 |

P1、P2、P3 的 `base_link` 都定义为后轴中点：x 向前、y 向左、z 向上，零姿态对应标称车体姿态。它是本项目为统一阿克曼控制点作出的显式决定，不是 ROS 2 强制要求。最终底盘内部控制点不同，由固定变换或 backend adapter 转换；不能在不同 profile 偷换 `base_link` 含义。

每条固定 TF 只能由一份带 calibration/model revision 的 URDF/标定配置生成，正式运行只允许一个登记的 `robot_state_publisher`/static TF 发布边界。P2 的模拟 `joint_states` 可以从 PC 传到 J6，但活动 TF 仍只由 J6 侧唯一 `robot_state_publisher` 计算；PC 和 J6 禁止同时发布同一固定边。

如果未来某成熟导航组件确实要求 `base_footprint`，必须通过受控接口变更引入并重新登记每条 TF 的唯一所有者，不能临时增加第二条平行链。

### 10.2 各 profile 的发布者

| 数据 | P1 PC-SIL | P2 J6-HIL | P3 实车 |
| --- | --- | --- | --- |
| `/clock` | PC Gazebo 唯一发布 | PC Gazebo 是逻辑权威；共享 DDS 直传或 adapter 在隔离域重发二选一，每个通信域最多一个发布者 | 不发布 `/clock` |
| `map -> odom` | PC 定位模块 | J6 定位模块 | J6 定位模块 |
| `odom -> base_link` | PC 状态估计模块 | J6 状态估计模块 | J6 状态估计模块 |
| 静态/关节 TF | PC 统一 robot model | J6 算法侧统一模型 | J6 实车标定模型 |
| 仿真真值 | 仅给 evaluator | 仅在 PC 给 evaluator | 不适用 |

Gazebo、底盘驱动和状态估计不得同时发布 `odom -> base_link`。P2 中 PC 不得把真值 TF 接到 J6 业务 `map` 树，否则会破坏 HIL 有效性。

### 10.3 时间模式

- P1、P2 的业务节点统一 `use_sim_time=true`；P3 统一为 `false`。同一 profile 混用应判定启动失败。
- `/clock` 暂停时，steady-clock 安全看门狗仍必须让命令和许可过期，并撤销 readiness、execution authorization、safety permit 和本次控制会话；任务进入 `PAUSING/SAFETY_STOPPED`。时钟恢复后保持停车，等待重新门禁和显式的 `RESUME/START`。
- `/clock` 后跳、Gazebo reset 或 rosbag seek 后，清空 TF/感知缓存，更换 `run_id`，撤销任务和安全租约，禁止自动继续。
- P3 的具体 PTP/NTP/设备同步方案后定，但原始时间、接收时间和时间质量字段不变。

对应需求：R-PERF-003、R-PERC-001、P-TF-001、P-TIME-001、R-HIL-001 至 R-HIL-004。

## 11. QoS 类别

本文件冻结类别和安全语义，不冻结具体 Hz、depth、deadline、lifespan 和 timeout 数值。

| 数据类别 | QoS 基线 | 原因 |
| --- | --- | --- |
| 相机、点云、IMU 等高频传感器 | sensor-data 类：通常 best-effort、volatile、有限队列 | 新数据比补发旧数据重要，避免拥塞扩大时延 |
| 里程计、TF | 按 ROS 2/tf2 标准习惯；动态 TF 不持久化，静态 TF 可持久化 | 保持成熟工具兼容性和唯一发布者语义 |
| 地图、capabilities、任务/安全/设备状态快照 | reliable；需要新订阅者立即获得当前快照时 transient-local | 这是当前事实，不是运动许可 |
| `SystemReadiness` | volatile、keep-last 1，配置 deadline/lifespan，并有应用层 TTL | manager 崩溃或新订阅不能继承旧 Ready |
| `TransportSessionState` | volatile、keep-last 1，配置 deadline/lifespan，并有应用层 TTL | P1/P3 本地会话轮换或 P2/P3 peer session 握手失效时立即撤销通信与传感器 readiness |
| 候选、选中、最终车辆命令 | volatile、keep-last 1，配置 deadline/lifespan，并有应用层 TTL | 禁止重放旧运动命令 |
| `SafetyPermit`、任务/遥控/作业授权租约 | volatile、keep-last 1，配置 deadline/lifespan，并有应用层 TTL | 旧许可绝不能因新订阅或重连复活 |
| Service / Action | reliable 请求响应；请求含幂等 ID，长任务有取消和结果 | 网络重试不能产生两个实际任务 |
| 诊断与证据 | reliable 为主；不得阻塞控制线程 | 丢日志要告警，但不能使车辆失控 |

`transient-local` 只能用于状态快照和静态数据，不能用于安全许可、控制命令或授权租约。

命令 Topic 使用 reliable 还是 best-effort 由 BL-04 根据目标 RMW、网络抖动和控制周期实测决定，但发布端和订阅端 QoS 必须兼容。无论选择哪一种，reliable 重传也必须受 `max_transport_age`、递减 `valid_for` 和 keep-last 约束，绝不能排队执行旧命令。

## 12. Lifecycle、启动门禁和关闭

### 12.1 Lifecycle 不等于运动许可

关键自研 backend、传感器 wrapper、定位、感知、规划、控制、安全和任务节点使用 ROS 2 managed Lifecycle。第三方节点若没有 Lifecycle，必须置于 managed wrapper/进程监督边界后，由 wrapper 提供同等的配置、激活、健康和失效输出；不能只凭“进程还在”判 Ready。`system_manager` 只发起 configure/activate/deactivate 并汇总结果，不篡改节点自己的 Lifecycle 状态。

节点进入 `Active` 只说明能够工作；车辆仍需满足第 9 节的全部运动条件。

| 组件类别 | managed 责任 | activate 前置 | Inactive/Error 时允许输出 |
| --- | --- | --- | --- |
| vehicle/work backend wrapper | 必须 managed；transition 由 system manager 协调 | profile、schema、执行端 session、capabilities、外侧 watchdog 有效 | 仅明确 disabled/fault state，不输出可执行命令 |
| safety monitor/arbiter/gate | 必须 managed，按默认拒绝激活 | 时钟/steady watchdog、输入接口和配置有效 | permit 为 DENY 或无许可；最终命令停止/过期 |
| sensor/localization/perception wrapper | 必须 managed 或受 managed wrapper 监督 | 驱动、标定、frame、时间质量和依赖可用 | 只发 INVALID/STALE 状态，不伪造有效观测 |
| mapping/planning/control/task | 必须 managed 或受监督 | 所需地图、TF、状态和能力契约已匹配 | 不创建新动作；取消现有 goal 并报告结果 |
| HMI、日志、评测 | 可非 managed，但必须健康可观测 | 不作为基本停车前置 | 失效只告警，不保留控制租约 |
| MCU/VCU、物理急停、最终执行 watchdog | 不受 ROS 2 Lifecycle 控制 | 上电即有效 | 独立保持安全状态 |

### 12.2 启动顺序

```text
物理急停、MCU/VCU 和装置看门狗始终有效
-> 加载 profile、配置、接口版本和通信
-> 建立时钟模式并检查全系统一致
-> vehicle/work backend 以“默认禁止运动/作业”配置和激活
-> safety_monitor、command_arbiter、safety_gate 以“默认拒绝”激活
-> 传感器、robot model、静态 TF、状态估计
-> 定位、建图、感知和安全障碍链
-> 地图、规划、轨迹控制、任务执行和作业协调
-> system_manager 发布有效 SystemReadiness
-> mission_supervisor 才接受 START
-> 操作端根据机器人状态开放开始入口
```

启动门禁至少检查：schema 主版本、profile 唯一、时钟模式、TF 唯一发布者、必需 topic 新鲜度、backend capabilities、急停状态、关键节点健康和配置哈希。

### 12.3 关闭和重启

正常关闭先拒绝新任务，进入 `STOPPING`，使车辆停止、作业装置关闭并得到状态确认，再依次停控制、规划、感知和传感器。backend 最后停，硬件看门狗和物理急停始终有效。

如果在 BL-04 规定的期限内收不到“车辆已停、装置已关”确认，关闭流程不得继续停 backend；应升级为保护/最大可用制动，保持或触发底层 watchdog，并锁存 `SHUTDOWN_NOT_CONFIRMED` 等稳定故障，等待人工处置。

任一关键命令/许可生产者或消费者重启、profile 切换、通信会话重建、长时间 `/clock` 暂停或时钟 reset 后：

1. 撤销任务/人工控制授权和 safety permit；
2. 更换相关 `producer_boot_id`，强制更换 `run_id` 或建立双方确认的新 `channel_session_id`；
3. 丢弃旧命令、旧 Action goal 和旧缓存；
4. 重新通过 readiness 与安全门禁；
5. 等待新的人工/调度意图，不自动恢复运动。

对应需求：R-SAFE-003、D-SAFE-001、P-LIFE-001、P-FAIL-001。

## 13. 三个 profile 如何绑定同一接口

| 接口边界 | P1 PC-SIL | P2 J6-HIL | P3 实车 |
| --- | --- | --- | --- |
| 原始传感器 | Gazebo 标准 ROS 2 消息 | PC 生成原始数据，经 DDS 或 adapter 到 J6 | 真实驱动或厂商 adapter |
| `DetectionObservationArray` | PC perception backend | J6 perception backend | J6 perception backend |
| 任务、定位、规划、控制、安全 | PC | J6 | J6 |
| `AuthorizedVehicleCommand` 执行 | PC sim vehicle backend | PC sim vehicle backend，经 HIL transport | J6 real vehicle backend -> CAN/SDK |
| `AuthorizedCleaningCommand` 执行 | PC sim work backend | PC sim work backend，经 HIL transport | real work backend |
| 评测真值 | PC evaluator 可见 | 仅 PC evaluator 可见 | 外部测量系统，不进入业务链 |

P2 允许相机等大带宽流使用厂商 transport、低带宽状态使用 DDS，但**每个逻辑数据流**只能在 profile manifest 中绑定一个 transport。DDS 直传和 adapter 重发对同一数据流必须二选一，避免重复发布。若 J6 不原生支持 ROS 2/DDS，系统依然是 ROS 2 领域架构：J6 边界 adapter 实现完全相同的领域契约，但验收材料必须如实说明 transport，不得把厂商接口宣传成未经证明的原生 DDS。

所有 profile 都由独立 `session_manager` 发布 `TransportSessionState`：session/peer ID、heartbeat 新鲜度、sequence 缺口/乱序、可测 RTT/数据年龄、时钟同步状态、绑定的数据流和 `CLOSED/DEGRADED/READY`。P1/P3 本地 DDS 会话由它在 run/reset/restart 时生成；P2 或启用外部设备 transport 的 P3，由非权威 `session_peer` 通过同一 `EstablishTransportSession` 合同完成两阶段确认，adapter 只上报已认证链路状态。该状态是短租约；重连必须新建 session 并清空队列。J6 用它撤销 readiness/permit，PC 侧 Gazebo 最终执行器仍独立依靠最终命令 watchdog 停车。

运行中禁止热切换 backend/profile。切换前必须停车、关闭作业装置、撤销所有租约、轮换会话 ID 并重新启动门禁。

## 14. 故障出现后必须得到的确定结果

| 故障 | 确定结果 |
| --- | --- |
| `system_manager` 崩溃 | readiness 租约失效，车辆停车、作业关闭，恢复后重新门禁 |
| `mission_supervisor` 崩溃 | execution authorization 失效，车辆停车、作业关闭，不自动继续 |
| `command_arbiter` 崩溃 | 选中命令过期，safety_gate/backend 停车 |
| `safety_monitor` 崩溃 | permit 过期，safety_gate 输出停车；再失效则 backend TTL 停车 |
| `safety_gate` 崩溃 | 最终授权命令过期，backend 主动停车 |
| ROS 2 `vehicle_backend` 崩溃 | backend 外侧的最终执行看门狗停车：P1/P2 由 Gazebo 执行插件/动力学执行端超时归零并制动，P3 由 MCU/VCU 看门狗停车 |
| 定位或关键 TF 过期 | readiness 和 permit 失效，停车并报告定位故障 |
| 新鲜且有效的 hazard 观测 | 按已登记的 hazard type、severity、geometry 和策略执行 NONE/SLOW/STOP/AVOID/NO_CLEANING；只有另行冻结并独立验证的降级模式才可改变运动限制 |
| 安全障碍或 hazard 流缺失、过期 | 撤销 readiness 和 safety permit 并停车；payload 中 `DEGRADED` 不是流新鲜度证明，垃圾检测链或未验证降级模式不能替代 |
| 垃圾检测失效 | 不接新垃圾目标或暂停定点清扫；安全导航链完整时不必直接急停 |
| 作业 backend 失联 | 装置本地停止，车辆受控停车，任务进入暂停/失败策略 |
| ROS 2 work backend 崩溃 | backend 下方的 Gazebo 装置执行器/真实装置控制器因 watchdog 超时安全关闭 |
| J6-PC HIL 断线 | J6 撤销许可；PC sim backend 因最终命令 TTL 独立停车 |
| J6-CAN 断线 | MCU/VCU 看门狗停车，J6 锁存通信故障 |
| 操作端断线 | 自主任务按已批准策略；人工遥控租约立即失效并停车 |
| `/clock` 暂停或后跳 | steady 看门狗仍停车并撤销控制会话；恢复/后跳时轮换 run、清缓存、重新门禁且不自动复驶 |
| 重复 TF/重复权威发布者 | profile 不就绪；运行中发现则停车并锁存配置故障 |
| 日志模块崩溃 | 告警但不影响基本停车和车辆控制 |
| 物理急停 | 硬件立即动作并锁存；ROS 2 命令不能绕过硬件复位条件 |

在新的受控基线、替代安全输入、速度上限和独立验证全部完成前，hazard 缺失或过期的唯一机器结果是 `REVOKE_READINESS_AND_SAFETY_PERMIT_AND_STOP`。这是流健康失败，与新鲜 hazard 观测触发的策略动作分开判定；不得以 payload 的 `DEGRADED` 或 `mode-specific degrade` 为由继续运动。

BL-04 必须把上表逐项转成可自动复现的故障注入用例。

## 15. 明确留给 BL-04 或硬件阶段的内容

以下项目现在不冻结，因为它们需要测试数据、官方回复或硬件实测；推迟它们不会阻塞 P1 接口和架构实现：

- ROS 2 发行版、RMW/DDS 实现和是否启用 DDS Security；
- 各 Topic 的 Hz、QoS depth、TTL、deadline、lifespan 和超时数值；
- J6 型号、BSP/OE/镜像、原生 DDS 能力和 transport 方案；
- CAN 通道、ID、字节布局、缩放、校验和底盘制动标定；
- 传感器型号、最终外参和同步硬件；
- SLAM、检测、覆盖规划、局部规划和控制器算法库；
- 机械臂是否必做、关节接口和抓取控制参数；
- 3500 m2/h、50 mm、95%、1 s 的统计方法和通过阈值细节；
- 40 L、600 mm、三步换件等必须由实体/CAD 证明的指标。

BL-04 应利用本文件的字段，定义 P50/P95/P99 时延、频率和 TTL 预算、PC/J6 输出一致性、量化误差、HIL 进程审计、CAN 回环、网络乱序/重连旧包、时钟 reset、关键节点 kill 和实体证据采集。

## 16. BL-03 审核通过条件

- M1/PWA、语音和定时器只提交意图，机器人任务状态只有 supervisor 一个所有者。
- 自然语言/语音能经 `PrepareMission` 生成不可变、可追踪的 typed plan；大模型不能输出车辆命令、脚本或任意 JSON。
- PC/J6 感知 backend 的输出在类别、坐标、时间、置信度和无效值上完全同义。
- 感知观测与 map 目标定位分层，采集时刻 TF 可审计。
- 定位、障碍、边界/积水/落叶以及地图构建/管理都有权威契约和可记录结果。
- 车辆只有 `AuthorizedVehicleCommand -> vehicle_backend` 一个正式软件执行入口。
- readiness、safety permit、命令和授权均同时检查传输年龄与本地保持期，派生节点不能给旧命令续命。
- 清扫是 typed contract；未来机械臂作为独立 typed extension。
- `CleaningVerification` 是清扫成功的唯一证据判断，backend Ack 不冒充任务成功。
- TF 每条边和 `/clock` 都有唯一发布者，仿真真值不进入业务链。
- Lifecycle、readiness、mission 和 safety 四套状态没有混用。
- P1/P2/P3 只改变部署、transport 和 backend，不改变上层任务代码。
- 每条主要故障都有确定结果，且 BL-04 能从接口中采集验收证据。
- 没有提前假定 J6、DDS、CAN、传感器或机械臂的未知细节。

## 17. 本次冻结后最近的后续工作

BL-03 共同审核通过后，不立即大规模写功能库。下一步是 BL-04：把关键闭环变成验证矩阵并给出首版参数预算。优先顺序为：

```text
接口静态一致性
-> P1 最小任务闭环验收场景
-> 时间/QoS/TTL 和制动预算
-> 感知、定位、覆盖、避障和任务分解指标
-> 故障注入
-> P2 J6-HIL 审计
-> P3 CAN 与实体指标证据
```

这能确保我们不是“先写很多节点再找需求”，而是每写一个模块就知道它服务哪项赛事要求、依赖什么输入、失败后系统必须怎样反应、最后用什么证据证明。

本文件冻结的是**语义接口基线**，还不是已经编译过的 ROS 2 IDL。任何功能节点编码前必须再过一道实现门：根据本文件生成并评审实际 `.msg/.srv/.action`，明确字段类型、数组上限、enum 常量、依赖和 type hash，并对纯接口包做 ROS 2 构建与兼容性检查。该门槛不要求现在创建功能包，也不改变先完成 BL-04 的顺序。
