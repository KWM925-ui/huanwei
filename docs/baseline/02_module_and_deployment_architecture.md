# DG-202604 模块与部署架构

| 字段 | 内容 |
| --- | --- |
| 文档编号 | DG-202604-BL-02 |
| 版本 | v1.0-baseline |
| 状态 | 已确认，作为接口设计上游基线 |
| 基准日期 | 2026-08-19 |
| 确认日期 | 2026-08-19 |
| 上游基线 | [BL-01 需求追踪矩阵](./01_requirements_traceability_matrix.md) |
| 目的 | 说明系统由哪些部分组成，以及 PC-SIL、J6-HIL、实车三个阶段分别在哪里运行 |

本文件先确定模块职责和部署位置，不在这里确定具体 ROS 2 消息字段、Topic 名称、TF 发布频率、QoS 或算法库。那些内容在 BL-03 中定义。

## 1. 一句话说明

```text
操作端/语音告诉系统“要做什么”
-> 任务系统判断“能不能做、先做哪一步”
-> 感知和地图告诉系统“车与垃圾在哪里、周围是否安全”
-> 规划控制计算“车应该怎样走”
-> 安全系统进行最后检查和否决
-> backend 把命令交给 Gazebo 或真实车辆/清扫装置
```

无论后面接的是 PC 推理、J6 推理、Gazebo 还是实车，上层任务逻辑都不改变。本阶段作业装置只实现清扫链；机械臂只保留未来扩展位置，不进入当前任务闭环。

### 1.1 每台设备干什么

| 设备 | 最简单的解释 |
| --- | --- |
| 操作端（M1 上位机 / APP） | 人在这里下达清扫要求、查看机器人实际状态；它不直接控制车轮 |
| PC | 第一阶段同时运行算法和虚拟世界；第二阶段只模拟道路、传感器和车辆 |
| J6 | 第二、三阶段的车载大脑，根据原始传感器自己完成感知、定位、决策、规划和控制 |
| 底盘控制器 / MCU | 真正执行转向、驱动和制动，并在命令中断时负责底层停车 |
| 清扫装置控制器 | 当前真正执行毛刷、吸尘等清扫动作；机械臂不在本阶段执行 |
| 传感器 | 提供相机、雷达、IMU、轮速等原始观测；具体型号以后按性能需要选择 |

### 1.2 三个阶段有什么区别

三个阶段完成的是同一套清扫任务，区别只在于：道路和车辆是不是真的，以及车载算法跑在 PC 还是 J6 上。

| 阶段 | 一句话说明 | PC | J6 | 实车 |
| --- | --- | --- | --- | --- |
| P1 PC-SIL | 先在一台电脑里把全过程跑通 | 模拟世界和车辆，并运行全部算法 | 不需要 | 不需要 |
| P2 J6-HIL | 证明算法确实跑在 J6 上 | 只模拟道路、传感器和车辆 | 接收原始数据，自己计算并回传车辆/清扫命令 | 不需要 |
| P3 实车 | 完成真实车辆闭环 | 只做可选监控、记录或调试 | 运行完整车载算法 | 执行真实动作 |

## 2. 最终系统模块图

```mermaid
flowchart TB
    subgraph HMI[人机交互]
        M1[操作端 operator_ui<br/>M1 上位机 / APP]
        VOICE[语音入口]
        TIMER[定时任务]
    end

    subgraph MISSION[任务层：决定做什么]
        INTENT[意图入口]
        COMPILER[自然语言任务编译器]
        VALIDATOR[任务校验器]
        SUP[mission_supervisor<br/>任务状态唯一真源]
        EXEC[mission_executor<br/>执行任务步骤]
    end

    subgraph WORLD[环境理解：看懂车和环境]
        SENSOR[传感器适配与时间检查]
        PBACK[perception_backend<br/>PC 或 J6 推理]
        TARGET[垃圾定位与跟踪]
        LITTER[语义垃圾地图]
        MAP[建图 / 地图管理]
        LOC[定位 / 状态估计 / TF]
        OBS[障碍与复杂工况理解]
    end

    subgraph NAV[任务执行：决定怎么走、怎么扫]
        COVER[覆盖清扫规划]
        ROUTE[全局路径与任务路径]
        LOCAL[局部规划]
        CTRL[阿克曼轨迹控制器]
        WORK[作业装置协调器]
        VERIFY[清扫结果复核]
    end

    subgraph AUTH[控制权与安全]
        HEALTH[system_manager<br/>生命周期 / 就绪 / 资源健康]
        SAFETY[safety_monitor<br/>独立安全判断]
        ARB[command_arbiter<br/>选择候选命令]
        SGATE[safety_gate<br/>最终软件安全门]
        WINTERLOCK[作业安全联锁]
    end

    subgraph IO[可替换执行端]
        VBACK[vehicle_backend<br/>Gazebo 或 CAN 实车]
        WBACK[work_device_backend<br/>仿真或真实清扫装置]
    end

    subgraph EVIDENCE[证据与诊断]
        DIAG[诊断与告警]
        LOG[日志 / 指标 / 复现实验]
    end

    M1 --> INTENT
    VOICE --> INTENT
    TIMER --> INTENT
    INTENT --> COMPILER --> VALIDATOR --> SUP --> EXEC

    SENSOR --> PBACK --> TARGET --> LITTER
    SENSOR --> MAP
    SENSOR --> LOC
    SENSOR --> OBS
    LOC --> TARGET
    MAP --> COVER
    LITTER --> EXEC
    OBS --> LOCAL
    LOC --> LOCAL

    EXEC --> COVER --> ROUTE --> LOCAL --> CTRL
    EXEC --> WORK
    CTRL --> ARB --> SGATE
    WORK --> WINTERLOCK --> WBACK
    WBACK --> VERIFY
    PBACK --> VERIFY
    VERIFY --> EXEC

    HEALTH --> SUP
    HEALTH --> SAFETY
    LOC --> SAFETY
    OBS --> SAFETY
    VBACK --> SAFETY
    WBACK --> SAFETY
    SAFETY --> SGATE
    SAFETY --> WINTERLOCK
    SGATE --> VBACK
    VBACK --> LOC
    VBACK --> CTRL
    WBACK --> COVER

    SUP --> M1
    HEALTH --> DIAG
    SAFETY --> DIAG
    SUP --> LOG
    PBACK --> LOG
    LOC --> LOG
    ARB --> LOG
    SGATE --> LOG
    VBACK --> LOG
    WBACK --> LOG
```

图中的主线可再压缩成五步：

1. 人下达任务。
2. `mission_supervisor` 判断任务是否允许开始。
3. 感知、定位和规划算出车辆动作。
4. 安全系统检查并决定放行、限速还是停车。
5. backend 把命令交给仿真或实车，并把结果反馈回来。

## 3. 每一组模块具体负责什么

### 3.1 人机交互

| 模块 | 做什么 | 明确不做什么 | 对应需求 |
| --- | --- | --- | --- |
| 操作端 `operator_ui`（M1 上位机 / APP） | 发送开始、暂停、恢复、返航、停止和任务参数；显示机器人实际确认的状态、进度、告警 | 不自行判定车辆已经运行；不直接写车辆命令 | R-HMI-001、R-HMI-003、P-ARCH-006 |
| 语音入口 | 把语音转换成候选意图 | 不直接控制车；低置信度时必须拒绝或确认 | R-HMI-001、R-HMI-002 |
| 定时任务 | 到点后提出清扫意图 | 不绕过 supervisor 自动启动车辆 | R-CLN-003 |

### 3.2 任务层

| 模块 | 做什么 | 关键输出 | 对应需求 |
| --- | --- | --- | --- |
| 意图入口 | 统一接收操作端、语音和定时入口的请求，生成命令 ID，处理重复请求 | 标准化意图 | R-HMI-001、D-SAFE-002 |
| 自然语言任务编译器 | 把自然语言转换成受约束的任务步骤，例如“去 A 区覆盖清扫，然后清理 3 号垃圾点” | 候选任务图 | R-TASK-001、R-TASK-002 |
| 任务校验器 | 检查区域、参数、当前状态和安全约束；拒绝危险或无法执行的任务 | 合法任务图或拒绝原因 | R-TASK-001、R-TASK-003 |
| `mission_supervisor` | 保存机器人实际任务状态；决定开始、暂停、恢复、返航、取消是否允许 | 机器人确认的任务状态和授权结果 | R-TASK-003、P-ARCH-006、P-ARCH-007 |
| `mission_executor` | 按顺序调用覆盖、导航、清扫和复核步骤；处理重试与失败 | 当前步骤、进度、任务结果 | R-CLN-001 至 R-CLN-004、R-TASK-003 |

任务层必须遵守两条硬规则：

- 大模型只能提出结构化任务，不能产生转向、油门或制动命令。
- `mission_supervisor` 可以拒绝任务，但不能绕过独立安全系统强迫车辆执行。

### 3.3 环境理解

| 模块 | 做什么 | 为什么单独存在 | 对应需求 |
| --- | --- | --- | --- |
| 传感器适配与时间检查 | 把仿真或真实传感器转换为统一数据；保留采集时间、接收时间和有效性 | 防止不同设备时间和格式污染全系统 | P-TIME-001、P-CAN-001 |
| `perception_backend` | 运行垃圾/物体视觉模型，PC 和 J6 实现二选一 | 隔离 ONNX、HBM、UCP 和厂商接口 | R-PERC-001、R-PERC-002、P-ARCH-003 |
| 垃圾定位与跟踪 | 把图像检测结果变成 `map` 中的位置并跨帧去重 | 2D 框不能直接用于车辆接近和清扫 | R-PERC-001 |
| 语义垃圾地图 | 保存垃圾目标的 ID、位置及发现/分配/清除/失败/失效状态 | 防止重复清扫和幽灵目标 | D-MAP-001 |
| 建图 / 地图管理 | 建图、保存、加载并向规划提供环境地图 | 支撑 20,000 m2 地图和复现实验 | R-PERF-005 |
| 定位 / 状态估计 / TF | 提供车辆连续位姿和 `map -> odom -> base_link` 关系 | 所有定位、规划和安全判断的共同基准 | R-PERF-003、P-TF-001 |
| 障碍与复杂工况理解 | 识别静态/动态障碍、边界、积水和落叶等环境状态 | 普通垃圾检测不能替代安全障碍感知 | R-SAFE-001、R-SAFE-002、R-CLN-005、R-CLN-006 |

### 3.4 规划、控制与作业

| 模块 | 做什么 | 验收重点 | 对应需求 |
| --- | --- | --- | --- |
| 覆盖清扫规划 | 把作业区域分解为阿克曼车辆可执行的覆盖路线 | 覆盖率、漏扫率、重复率、转弯可行性 | R-CLN-001、R-PERF-002、P-KIN-001 |
| 全局路径与任务路径 | 连接当前位置、覆盖路线、垃圾点和返航点 | 不可达处理、倒车、最小转弯半径 | R-PLAN-001 |
| 局部规划 | 根据局部障碍和车辆状态生成短时轨迹 | 动态避障、轨迹可行性、重规划周期 | R-SAFE-001、R-PLAN-001 |
| 阿克曼轨迹控制器 | 把轨迹转换为符合轴距、转角、转角速度、倒车和制动限制的候选车辆命令 | 跟踪误差、控制周期、饱和和停车 | R-PLAN-001、P-KIN-001、P-ARCH-004 |
| 作业装置协调器 | 根据任务步骤控制清扫器；仅保留未来机械臂扩展位置 | 启停、状态、堵转、容量满和任务结果 | R-CLN-002、R-DEL-003、P-ARCH-005 |
| 清扫结果复核 | 比较作业前后观测与装置反馈，判断是否成功 | 失败重试，不能以“车辆经过”冒充清扫完成 | D-CLN-001 |

### 3.5 安全、控制权和系统健康

| 模块 | 做什么 | 最高原则 | 对应需求 |
| --- | --- | --- | --- |
| `system_manager` | 按顺序启动模块，汇总节点、传感器、backend、电量、容量和温度等“是否就绪”，检测失联 | 模块未就绪时任务不能开始；节点 Active 不等于任务已获准 | R-SAFE-003、P-LIFE-001、P-FAIL-001 |
| `safety_monitor` | 独立判断急停、定位丢失、障碍过近、通信超时和硬件故障 | 不依赖 supervisor 存活 | R-SAFE-003 至 R-SAFE-005、D-SAFE-001 |
| `command_arbiter` | 在导航、受控人工接管和调试等候选源中按优先级、租约、序号和有效期选出一个 | 只选命令，不解除安全故障，也不直接写 CAN/Gazebo | D-SAFE-002、P-ARCH-004 |
| `safety_gate` | 把 safety permit、限速和停车约束作用到仲裁后的命令，输出唯一最终软件授权命令 | 只能收紧或拒绝命令，不能放宽安全限制 | R-SAFE-003 至 R-SAFE-005、D-SAFE-001 |
| 作业安全联锁 | 在急停、车辆姿态/速度不允许或装置故障时禁止清扫作业 | 当前清扫装置不能绕过安全状态动作；机械臂扩展需另行评审 | R-SAFE-003、P-ARCH-005 |
| 底盘/MCU 看门狗 | ROS 2 或网络失联后在硬件侧停车 | 是最后一道保护，不由上层软件替代 | D-SAFE-001 |

### 3.6 诊断与证据

| 模块 | 做什么 | 对应需求 |
| --- | --- | --- |
| 诊断与告警 | 汇总节点、传感器、J6、CAN、车辆和作业装置故障，给出稳定错误码 | R-SAFE-003、R-REL-001 |
| 日志 / 指标 / 复现实验 | 保存需求 ID、测试 ID、版本、参数、随机种子、输入输出、时延和结果 | R-DEL-004、R-DOC-001、R-HIL-001 至 R-HIL-004 |

日志模块只能观察和记录，不能成为车辆运行所必需的控制节点。日志崩溃应产生告警，但不能让底盘失控。

## 4. 谁拥有最终控制权

| 参与者 | 可以做什么 | 不可以做什么 |
| --- | --- | --- |
| 操作端 / 语音 / 定时器 | 提出任务意图 | 直接控制车辆或自行修改机器人实际任务状态 |
| 大模型任务编译器 | 把自然语言变成候选任务步骤 | 直接发布车辆/作业装置命令 |
| `mission_supervisor` | 接受、拒绝、暂停、恢复、取消业务任务 | 绕过安全系统强制执行 |
| 阿克曼轨迹控制器 | 提出正常行驶候选命令 | 越过命令仲裁和安全门直接接触 backend |
| `safety_monitor` | 限速、禁止动作、请求停车/急停 | 自动恢复硬件急停锁存 |
| `command_arbiter` | 从候选源中选出一个仍在有效期内的命令 | 解除安全故障或直接写 CAN/Gazebo |
| `safety_gate` | 输出唯一最终软件授权命令 | 放宽 safety_monitor 给出的限制 |
| `vehicle_backend` | 把最终授权命令转换为 Gazebo 或 CAN 动作，并返回状态；检查命令新鲜度 | 接受绕过 safety gate 的第二套正式命令源 |
| 底盘/MCU | 执行命令超时、急停和硬件故障保护 | 依赖网络正常才实施最基本停车保护 |

正式运行时必须只有一个车辆命令出口：

```text
局部规划 / 受控人工接管 / 调试产生候选命令
                         ↓
                 command_arbiter 选出一个
                         ↓
安全许可和限制 -> safety_gate 最终放行或停车
                         ↓ 唯一最终软件命令
                 vehicle_backend 唯一执行写入口
                         ↓
                   Gazebo 或实车
```

## 5. 三个阶段分别在哪里运行

### 5.1 P1：PC-SIL

目的：没有 J6 和实车时，先在 PC 上把完整任务跑通。

```mermaid
flowchart LR
    M1[操作端 / 语音] --> PCALG[PC：任务、感知、定位、建图、规划、控制、安全]
    GZ[PC：Gazebo Sim<br/>场景、虚拟传感器、阿克曼动力学、碰撞] --> PCALG
    PCALG --> SV[sim vehicle_backend]
    PCALG --> SW[sim work_device_backend]
    SV --> GZ
    SW --> GZ
    PCALG --> LOG[日志与指标]
    GZ --> LOG
```

| 部署位置 | 运行内容 | 不运行内容 |
| --- | --- | --- |
| PC 算法进程 | 全部任务、感知、定位、建图、规划、控制、安全和诊断模块；`pc_perception_backend` | J6 厂商运行时、真实 CAN |
| PC 仿真进程 | 场景、虚拟传感器、阿克曼车辆动力学、碰撞、清扫效果模型、仿真 backend | 赛事算法决策 |
| 操作端设备 | UI 或浏览器，可与 PC 同机或局域网运行 | 机器人实际任务状态机 |

P1 的完成标准是“整条任务逻辑正确且可重复”，不是“已经证明 J6 或实体机械达标”。

### 5.2 P2：J6-HIL

目的：证明拟上车算法真的在 J6 上参与闭环，而不是由 PC 算完再转发。

```mermaid
flowchart LR
    subgraph PC[PC：只负责仿真和证据]
        GZ[Gazebo Sim<br/>场景 / 传感器 / 动力学 / 碰撞]
        SIMV[sim vehicle_backend]
        SIMW[sim work_device_backend]
        EVID[场景控制 / 日志 / 指标]
        TRUTH[仿真真值<br/>只给评测器]
        PCTR[HIL transport<br/>只传数据]
    end

    subgraph J6[J6：拟上车算法]
        JTR[HIL transport adapter<br/>只做格式和传输适配]
        ALG[感知 / 定位建图 / 任务决策<br/>覆盖规划 / 轨迹控制 / 安全门]
    end

    GZ -- 原始相机、雷达、轮速等 --> PCTR --> JTR --> ALG
    ALG -- 最终授权速度、转向、制动 --> JTR --> PCTR --> SIMV
    ALG -- 已联锁清扫命令 --> JTR --> PCTR --> SIMW
    SIMV --> GZ
    SIMW --> GZ
    GZ --> EVID
    ALG --> EVID
    GZ --> TRUTH --> EVID
```

| 部署位置 | 必须运行 | 允许运行 | 禁止冒充算法闭环的内容 |
| --- | --- | --- | --- |
| J6 | 感知、定位/建图、任务决策、规划、轨迹控制、命令仲裁、安全门及 J6 adapter | 板端日志和诊断 | 只接收 PC 已算好的检测框、车辆位姿真值、路径或控制结果 |
| PC | Gazebo、虚拟传感器、动力学、碰撞、仿真 vehicle/work backend、HIL transport、场景与证据工具 | 操作端、可视化 | 第二套正式感知/定位/规划/控制算法；向 J6 提供仿真真值 |

如果 J6 不能直接运行 ROS 2/DDS，则两端 HIL adapter 负责厂商数据结构与 BL-03 ROS 2 契约之间的转换。adapter 只能搬运原始传感器、命令、状态、时钟质量和诊断，不能计算检测框、定位、路径或控制结果。

PC 的仿真真值只能单向进入评测器，不能进入 J6 的定位、规划或控制链。

P2 的有效性检查：关闭 PC 上除仿真、backend、通信和证据工具外的进程，车辆闭环仍能继续运行。

### 5.3 P3：实车

目的：将 P2 中的算法输出接到真实传感器、CAN 底盘和清扫装置。

```mermaid
flowchart LR
    HMI[操作端 / APP / 语音] --> J6[J6：完整上车算法、命令仲裁与安全门]
    SENSORS[真实相机 / 雷达 / IMU / 里程计] --> J6
    J6 --> CAN[real vehicle_backend<br/>CAN / 厂商底盘接口]
    J6 --> WORK[real work_device_backend<br/>CAN / 以太网 / 串口]
    CAN --> CHASSIS[底盘 / MCU / 硬件看门狗]
    WORK --> DEVICE[真实清扫装置]
    CHASSIS --> J6
    DEVICE --> J6
    ESTOP[物理急停] --> CHASSIS
    ESTOP --> DEVICE
```

| 部署位置 | 运行内容 | 关键要求 |
| --- | --- | --- |
| J6 | 与 P2 相同的拟上车算法、`j6_perception_backend`、CAN/作业 adapter、板端诊断 | 不需要 PC 参与也能完成任务或安全停车 |
| 传感器 | 相机、雷达、IMU、里程计等实际需要的传感器 | 最终型号由模块需要和性能预算决定，不在 BL-02 提前锁定 |
| 底盘 / MCU | 车辆执行、命令超时、急停和底层故障保护 | CAN 版本、通道和协议实测后才能冻结 |
| 作业装置控制器 | 清扫执行和本地保护 | 机械臂不在本阶段实现；是否追加由赛事方书面确认后重新评审 |
| 操作端 | 远程意图、状态和告警 | 断开操作端后车辆按已定义策略继续、暂停或安全停车，不能失控 |

## 6. 三个阶段哪些东西变，哪些不变

| 项目 | P1 PC-SIL | P2 J6-HIL | P3 实车 | 是否允许影响上层业务逻辑 |
| --- | --- | --- | --- | --- |
| 传感器来源 | Gazebo 虚拟传感器 | PC 仿真原始数据传到 J6 | 真实传感器 | 否 |
| 感知实现 | `pc_perception_backend` | `j6_perception_backend` | `j6_perception_backend` | 否 |
| 任务、语义地图、规划、轨迹控制与软件安全门 | PC | J6 | J6 | 否，只改变部署位置 |
| 车辆执行端 | 本机 `sim vehicle_backend` | PC `sim vehicle_backend` | J6 `real vehicle_backend` | 否 |
| 作业执行端 | 本机仿真 backend | PC 仿真 backend | 真实清扫 backend | 否 |
| 时钟 | 仿真时钟 | 仿真时钟跨机传递并检查偏差 | 实车统一时钟策略 | 否，但必须显式报告质量 |
| 日志与指标 | PC | PC 汇总 + J6 板端证据 | J6 本地 + 可选远端汇总 | 否 |

所谓“可替换”的验收标准不是名字一样，而是：

- 上层模块不因 profile 改写业务代码。
- 通过启动配置选择 backend，不在业务代码里到处判断“现在是 PC 还是 J6”。
- PC/J6 感知使用同一类别字典、坐标、单位、时间和无效值语义。
- Gazebo/实车车辆状态使用同一速度、转向、挡位、故障和命令回执语义。
- backend 必须报告真实能力和限制；统一接口不表示 Gazebo 与实车动力学完全相同。
- 每类正式输出同一时刻只能有一个权威发布者。
- profile/backend 只能在停车、作业装置关闭的受控状态切换，禁止运行中热切换。

## 7. 关键反馈闭环

### 7.1 自动覆盖清扫

```text
指定区域
-> 覆盖规划
-> 阿克曼可执行路线
-> 局部避障与车辆控制
-> 清扫装置工作
-> 已覆盖区域和清扫结果更新
-> 有遗漏则重规划
-> 完成或报告无法覆盖区域
```

对应：R-CLN-001、R-PERF-002、D-CLN-001、P-KIN-001。

### 7.2 发现垃圾并定点清扫

```text
图像识别垃圾
-> 转成 map 中的位置
-> 语义垃圾地图去重
-> supervisor 分配任务
-> 车辆接近
-> 作业装置执行
-> 前后观测复核
-> 标记 cleaned / failed / retry
```

对应：R-CLN-002、R-PERC-001、D-MAP-001、D-CLN-001。

### 7.3 人发出“返航”

```text
操作端发送 RETURN_HOME 意图
-> supervisor 检查当前状态
-> 接受：取消/收尾当前步骤并启动返航
   拒绝：返回原因，操作端保持机器人实际状态
-> 规划控制产生候选动作
-> 安全仲裁
-> backend 执行
```

对应：R-TASK-003、P-ARCH-006、P-ARCH-007。

### 7.4 发生紧急情况

```text
物理急停 / 障碍过近 / 定位失效 / 命令超时 / CAN 故障
-> safety_monitor 或硬件看门狗触发
-> safety_monitor 撤销许可，safety_gate 停止正常命令
-> 车辆与作业装置进入确定安全状态
-> supervisor 和操作端只接收结果与告警
-> 人工复位条件满足后才允许恢复
```

对应：R-SAFE-003 至 R-SAFE-005、D-SAFE-001、D-SAFE-002。

## 8. 启动和关闭顺序

启动顺序：

```text
物理急停与底盘/装置看门狗始终有效
-> 时钟、配置与通信
-> vehicle/work backend 以“默认禁止运动/作业”激活
-> safety_monitor、command_arbiter、safety_gate 以“默认拒绝”激活
-> 传感器、静态 TF、状态估计
-> 感知、建图和定位
-> 地图、规划、轨迹控制和作业协调器
-> system_manager 确认整条链路 Ready
-> mission_supervisor 才允许接收 START
-> 操作端开放开始按钮
```

关闭顺序基本相反：先禁止新任务并让车辆/作业装置进入安全状态，再停止规划、感知和传感器。物理急停和底盘看门狗始终有效，不受 ROS 2 生命周期控制。

## 9. 当前明确不做的错误设计

- 不让操作端保存另一套任务状态机。
- 不让大模型直接输出车辆速度、转向或制动。
- 不让 `mission_supervisor` 直接发送 CAN 帧。
- 不让规划器绕过 `command_arbiter` 直接控制 backend。
- 不让 `safety_monitor` 创建第二个 CAN/Gazebo 写入口；它通过 safety gate 撤销许可或收紧限制。
- 不让 PC 仿真真值进入 J6 的定位、规划或控制链。
- 不用 PC 算法结果经过 J6 转发来冒充有效 HIL。
- 不让 Gazebo 模型依赖阿克曼实车无法完成的原地旋转。
- 不把 Tensor、HBM、UCP 或厂商 CAN 帧暴露给任务层。
- 不把 `work_device_backend` 做成任意 JSON 指令口；当前清扫使用明确能力与状态契约，机械臂若启动必须作为独立扩展评审。
- 不用仿真参数宣称 40 L、600 mm 或三步换件已经实体验证。
- 不因日志、操作端或网络可视化掉线而失去基本停车能力。

## 10. BL-03 必须继续冻结的接口边界

下一份文档只需要围绕下列边界定义 ROS 2 消息、Action、Service、Topic、TF、QoS 和生命周期：

| 边界 | BL-03 要明确的内容 |
| --- | --- |
| 操作端/语音 -> 任务层 | 意图、命令 ID、接受/拒绝、机器人实际确认的状态、进度和原因码 |
| 传感器 -> 环境理解 | 时间戳、frame、单位、有效性和时钟质量 |
| perception backend -> 下游 | 类别、置信度、目标位姿、协方差、跟踪 ID 和错误状态 |
| 定位 / TF -> 全系统 | `map -> odom -> base_link -> sensors/work_device` 的唯一发布者 |
| 任务层 -> 导航/作业 | 可取消、可反馈、带明确结果码的长任务 |
| 轨迹控制/受控人工接管 -> command arbiter | 候选速度、加速度、转向、制动、挡位、来源和有效期 |
| command arbiter / safety monitor -> safety gate | 被选命令、安全许可、限速、停车和锁存状态 |
| safety gate -> vehicle backend | 唯一最终授权车辆命令及执行回执 |
| 作业协调器 -> work backend | 清扫动作、联锁、状态、故障和结果；机械臂动作不在当前契约 |
| 健康/安全 -> supervisor/操作端/backend | readiness、限速、停车、急停、锁存和复位条件 |
| 全系统 -> 证据模块 | 版本、测试 ID、时延、结果和关联时间线 |

## 11. BL-02 审核通过条件

- 赛事任务闭环在模块图中都有负责模块，没有“要求存在但无人负责”的空白。
- 操作端、大模型、supervisor、规划、安全、backend 和硬件看门狗的权限没有重叠或越权。
- P1、P2、P3 的算法位置清楚，P2 不允许 PC 代算赛事算法。
- 三类 backend 的替换不会改变上层业务逻辑。
- 阿克曼约束从 P1 开始进入规划、控制和覆盖清扫。
- 实体指标、J6 原生 ROS 2、CAN 固件和机械臂等未决事项没有被假装解决。
- BL-03 所需的全部通信边界已经出现，但尚未过早绑定具体消息字段。

## 12. 时钟、TF 与安全超时的所有权

| 项目 | P1 PC-SIL | P2 J6-HIL | P3 实车 |
| --- | --- | --- | --- |
| 传感器、定位、地图和 TF 的业务时间 | PC 仿真是唯一 `/clock` 权威 | PC 仿真是唯一逻辑权威；原生 DDS 直传或 adapter 重发二选一，每个隔离通信域最多一个物理发布者 | 不发布仿真 `/clock`；使用实车同步时间策略 |
| 命令超时、网络失联、安全心跳 | 每台机器的 monotonic/steady clock | PC、J6 各自的 monotonic/steady clock | J6 与 MCU/VCU 各自的 monotonic/硬件看门狗时基 |
| `map -> odom` | PC 定位模块唯一发布 | J6 定位模块唯一发布 | J6 定位模块唯一发布 |
| `odom -> base_link` | PC 状态估计唯一发布 | J6 状态估计唯一发布 | J6 状态估计唯一发布 |
| `base_link -> sensors/work_device` | robot model / 静态 TF / 关节状态 | 同左，权威配置在 J6 算法侧 | 实车标定与 robot model |
| 仿真 ground truth | 只给指标评测 | 只在 PC 给指标评测，不发布为 J6 业务 TF | 不适用 |

安全超时不能依赖会暂停或跳变的仿真 `/clock`。MCU 时间戳为 0 时必须标记为无效，并另记 SOC 接收时刻，不能把接收时刻伪装成原始采集时刻。垃圾目标定位应使用图像采集时刻对应的 TF，而不是随手取“最新 TF”。

## 13. 主要故障必须得到什么结果

| 故障 | 必须发生的结果 |
| --- | --- |
| `mission_supervisor` 崩溃 | 任务授权租约到期，车辆停车；恢复后不能自动继续运动 |
| `command_arbiter` 崩溃 | 候选命令 TTL 到期，safety gate/backend 停车 |
| `safety_monitor` 崩溃 | safety permit 心跳到期，safety gate 停车 |
| `safety_gate` 崩溃 | 最终命令 TTL 到期，backend 停车 |
| J6-PC HIL 网络断开 | J6 和 PC 仿真执行端都进入安全状态 |
| J6-CAN 断开 | MCU/VCU 看门狗停车 |
| 仿真 `/clock` 暂停 | steady-clock 安全看门狗仍能停车 |
| 操作端断开 | 自主任务按预定策略处理；若以后启用人工遥控，遥控租约立即超时 |
| backend/profile 请求切换 | 先停车并关闭作业装置；运行中拒绝切换 |

执行车辆动作至少同时满足：

```text
backend 已激活
AND 硬件/仿真执行端就绪
AND safety permit 有效
AND 最终授权命令仍在有效期内
```

节点 Active、系统 Ready、任务已授权、safety permit 有效是四件不同的事，不能合并成一个 `RUNNING`。

## 14. 术语翻译

| 工程术语 | 通俗解释 |
| --- | --- |
| backend | 可替换的设备翻译器，不是云端后台 |
| profile | 同一套系统的运行配置，不是三套代码 |
| 部署 | 某个程序运行在 PC 还是 J6，不只是“安装软件” |
| `mission_supervisor` | 任务管家，负责业务许可和任务状态，不是底盘控制器 |
| `command_arbiter` | 从候选命令里选一个，不负责规划路线，也不能解除安全故障 |
| `safety_gate` | 正常命令进车辆前的最后一道软件安全门 |
| Lifecycle | 模块是否已配置、激活和健康，不等于任务开始/暂停/完成 |
| TF | 坐标系之间的空间关系，不是通信线路 |
| 冻结 | 形成正式受控版本；出现新证据时仍可记录原因后修改 |
| ROS 2 原生架构 | 上层按 ROS 2 的节点和接口设计，不等于已证明 J6 原生支持 DDS |

BL-01 来源编号 `M1` 指 7 月 30 日会议纪要；本文件中的“操作端”才指 M1 上位机/APP，二者不是同一个概念。

本文件中的逻辑框表示责任边界，不代表以后每个框都必须做成一个独立 ROS 2 节点。
