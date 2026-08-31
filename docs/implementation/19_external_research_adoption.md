# 外部研究成果采用记录

| 字段 | 内容 |
| --- | --- |
| 文档编号 | DG-202604-RES-01 |
| 评审日期 | 2026-08-27 |
| 适用阶段 | P1 PC-SIL、P2 J6-HIL、P3 实车 |
| 结论 | 只采用经过边界评审的机制，不直接复制公众号文章或未验证代码 |

这份记录把四篇外部文章转换为本项目可执行的工程决策。它不改变 BL-01 至 BL-04 的需求、ROS 2 语义或车辆安全链。

## 1. 采用结论

| 来源 | 可借鉴机制 | 项目落点 | 当前决定 | 触发条件 |
| --- | --- | --- | --- | --- |
| FIRI，arXiv:2403.02977，IEEE TRO 2025 | 让凸安全区域完整包含路径种子或车体包络 | 局部规划器内部的安全走廊 | **改造复用候选** | 先完成基线阿克曼 provider，再用统一场景比较走廊面数、曲率、跟踪和失败率 |
| EPIC，arXiv:2410.14203，RAL 2025 | 观测质量空间哈希、点云上的增量拓扑图、分层规划 | `map_manager` 的大场景内存和全局路网 | **概念改造候选** | 只有在 20,000 m2 地图压力测试暴露内存/搜索瓶颈后启用 |
| Trajectory Waypoint，arXiv:2606.07244 | 每个导航子目标必须绑定可执行轨迹；TSDF 可用于安全代价 | `NavigationProvider` 内部规划结果 | **设计原则采用** | 保持公开 Action 不变；先用确定性轨迹和 TSDF/距离场检查，不引入扩散模型 |
| OccAnyScene，arXiv:2608.08696 v2 | 像素视锥、场景自适应几何和共享语义空间 | `perception_backend` 的研究参考 | **暂不部署** | 公开代码/权重、传感器适配和 J6 资源实测齐备后重新评审 |

## 2. 不得直接照搬的内容

- 不引入 ROS1、catkin、`roslaunch` 或 EPIC/GCOPTER 的旧工程结构；当前工程保持 ROS 2 Humble。
- FIRI 的公开 `GCOPTER/firi.hpp` 明确是旧版临时实现，且论文 2D 实车使用差速底盘；不能把它当成已验证的阿克曼控制器。
- EPIC 是无人机自主探索框架，不能替代环卫车的局部滚动障碍图、地面高度/通行性判断或清扫覆盖逻辑；其仓库为 GPL-3.0，若以后复用代码必须单独做许可证评审。
- Trajectory Waypoint 的扩散模型训练数据和室内 RGB-D/VLN 任务与本项目不同；不能用论文的 SR、SPL 或 `%Open` 代替清扫、避障和制动指标。
- OccAnyScene 当前仓库只有项目展示材料，README 明确实现和预训练模型待论文接收后发布；论文 mIoU 和 RTX 4090 时延不能推断 J6 能力。
- 四篇文章都不能替代真实垃圾识别模型、三维激光雷达、落叶/积水 hazard 判断或实体清扫验证。感知夹具仍必须标记为 synthetic，不得伪造准确率。

## 3. 保持不变的接口边界

```text
感知/定位/地图 -> 覆盖与全局路径 -> 局部轨迹/安全走廊
-> 阿克曼轨迹控制器 -> command_arbiter -> safety_gate
-> vehicle_backend -> Gazebo 或真实底盘
```

- `mission_supervisor` 只决定任务状态和意图，不感知 FIRI、EPIC 或模型名称。
- `perception_backend` 继续输出统一的目标、坐标、时间、置信度和无效值语义；OccAnyScene 不能改变这一契约。
- `vehicle_backend` 继续只接收最终授权车辆命令；研究算法不能增加第二个写入口。
- 全局累计点云、全局规划地图、局部滚动障碍/高度地图、语义垃圾地图和 SLAM 状态保持不同职责，不能因为 EPIC 的“点云优先”表述而合并。

## 4. 后续顺序

1. P1-09 之后先接入可测量的确定性阿克曼导航 provider，完成路径、运动学、避障和安全链闭环。
2. 在同一 provider 接口内评估 FIRI 式车体安全走廊；通过后才登记为采用方案。
3. 对 20,000 m2 地图做内存和搜索压力测试，必要时引入 EPIC 式增量表示。
4. 等感知负责人交付真实模型、J6 型号和量化工具链后，再评估 OccAnyScene 或其他 3D 感知模型。

以上顺序是“先保证任务能安全执行，再优化表示和模型”，不会改变当前清扫主线，也不会把研究论文宣传数字写成赛事通过证据。

## 5. 原始来源

- FIRI：<https://arxiv.org/abs/2403.02977>；旧版参考实现 <https://github.com/ZJU-FAST-Lab/GCOPTER>。
- EPIC：<https://arxiv.org/abs/2410.14203>；<https://github.com/Robotics-STAR-Lab/EPIC>。
- Trajectory Waypoint：<https://arxiv.org/abs/2606.07244>。
- OccAnyScene：<https://arxiv.org/abs/2608.08696>；<https://github.com/RoboPerception/OccAnyScene>。

## 6. GitHub 长尾项目检索补充（2026-08-29）

本轮检索没有按“官方/高星优先”截断，而是同时查看 0 至 9 星的个人仓库、
中文项目和小型仿真工程。星数只用于说明检索覆盖面，不作为采用依据。

| 仓库 | 可核验的有用机制 | 许可证/证据边界 | 当前处理 |
| --- | --- | --- | --- |
| `ros-navigation/navigation2` 的 Regulated Pure Pursuit | 实际位姿与速度输入、路径裁剪、速度相关前视、接近目标降速、独立 goal checker；Humble 源码在每次 `computeVelocityCommands` 中先检查当前 pose，再沿本周期速度投影碰撞弧 | 本机 Humble 已安装 `1.1.20`；Nav2 为 Apache-2.0，但插件接口依赖 Nav2 costmap/goal checker | 采用算法与“每周期复核实际状态”原则，不直接替换当前 session/候选命令链 |
| `hermanumrao/ROS2_ackermann_Pure_pursuit_controller`（检索时 0 星） | 均匀路径重采样、曲率自适应前视和速度、`delta=atan(wheelbase*kappa)` | 仓库检索未显示明确许可证，且参数仍硬编码 | 只作个人实现交叉验证，不复制代码 |
| `privvyledge/trajectory_following_ros2`（检索时 9 星） | Pure Pursuit、PID、MPC 并列实现，适合核对控制器职责拆分 | 仓库检索未显示明确许可证；尚未形成目标硬件证据 | 只作算法组织参考 |
| `wozuobuchu/PdPurepursuit`（检索时 0 星） | TF/路径缺失时持续零速、横向误差修正，并明确提醒 `Twist.angular.z` 物理语义必须与底盘一致 | GPL-3.0；其恢复转向和 `Twist` 约定不能直接进入本项目 | 采用 fail-closed 与语义核对提醒，不复制实现 |
| `DeathstrokeN/ros2-ackermann-navigation`（检索时 0 星） | Hybrid-A* 与 RPP 的 Ackermann 配置组合 | 未声明许可证；README 展示指标没有独立复现实验 | 仅作为配置线索，指标不进入验收证据 |
| `whouare-dot/AckermannRobot_simulation`（检索时 3 星） | Humble 下 Ackermann、EKF、点云转 2D 和 Nav2 启动组合 | Apache-2.0；README 含通配安装和清空构建目录流程，不适合直接执行 | 只核对话题、TF 和仿真配置思路 |
| `alitekes1/ackermann-vehicle-gzsim-ros2` | Gazebo Sim Harmonic、3D LiDAR、相机、SLAM/Nav2 的完整小车样例 | 仓库检索未显示明确许可证；仿真栈是 Harmonic，不是当前 Gazebo Classic | 作为后续 3D 传感器和新 Gazebo 迁移参考 |
| `aimee0818/jetacker-ackermann-nav2`（检索时 1 星） | ROS2 Humble + Smac Hybrid-A* + RPP；控制器源码把 `Twist.angular.z` 定义为 yaw rate，并由 `R=v/omega` 计算左右转角和后轮速度，另有命令超时停车 | 固定提交 `854da333d26ae48f214373498a1b39dc5661e0d5`；控制包 `package.xml` 声明 Apache-2.0，但仓库根目录没有 LICENSE，许可证范围按包处理；未在本项目运行 | 用于交叉核对 Twist 到阿克曼适配和 watchdog 语义，不复制整仓代码 |
| `FaustoArroyoM/ros2-autonomous-parking`（检索时 3 星） | `lidar_corner_detection.py` 实现 LaserScan 极坐标转笛卡尔坐标、三点角度和近邻去重；README 固定 `map <- base_footprint` 与 `map <- laser_frame` TF | 固定提交 `f15ae4314d5031e88b739671cee0c81ff76caa8c`；根 LICENSE 为 MIT；停车几何和清扫对象/覆盖任务不同，未在本项目运行 | 可借鉴 P2 几何夹具、TF 失败测试和限制记录方式，不作为清扫感知方案 |
| `spacecomer/Autonomous-Sweeper-Algorithm-Toolchain`（检索时 0 星） | ROS2 Humble/Fortress 下把 3D 点云转 `/scan`，接入 slam_toolbox、Nav2、explore_lite，并提供 `Twist` 到四轮转向/轮速的适配 | 固定提交 `859e554daeccdfaf677271bdbefec9acf99f064d`；`sweeper_integration` 包声明 Apache-2.0，但仓库级 LICENSE 不完整；其验证报告明确长时探索仍有 TF、Navfn 和恢复失败 | 作为同类赛事接口和失败模式参考；不采用其控制入口和许可证不明部分 |
| `aulv99/ice_resurfacer_ros2`（检索时 0 星） | 源码同时包含覆盖路径生成、任务状态、覆盖率、Pure Pursuit 和直接 `/cmd_vel` 输出，STOP 时发布零 Twist | 固定提交 `798f76901cccc348dc0343f436cd80a9801ca52e`；控制包许可证仍是 `TODO: License declaration`；目标为 Jazzy/Harmonic，未在本项目运行 | 只借鉴覆盖率观测概念；其任务、覆盖、控制揉在单节点中的结构是本项目明确不采用的反例 |
| `KianaYParsa/ROS2-Waypoint-Tracking-Controller-Evaluation`（检索时 0 星） | C++ Pure Pursuit 明确先求前轮转角，再按 `v*tan(delta)/wheelbase` 输出 yaw rate；批量脚本含超时、清理、失败记录和每组合 10 次目标 | 固定提交 `9f76369992054cc1087b0d01cf6b2474a8fab34b`；`wayp_plan_tools` 包为 Apache-2.0；提交的 90 次结果未在本项目复跑 | 借鉴控制器对比试验组织和 Twist 语义测试；仓库指标不进入本项目验收 |

这批长尾项目的共同价值是暴露工程细节和失败边界，不是提供可直接粘贴的
“最终方案”。任何后续采用仍需逐项核对许可证、ROS2 发行版、消息语义、
维护状态、实测行为和 J6/真实底盘资源。

### 6.1 证据等级

- **固定源码证据**：Nav2 `1.1.20`，以及上表的 Aimee、Fausto、spacecomer、
  aulv99、Kiana 条目。正式证据记录提交或 tag、raw 文件、SHA-256、关键行和
  许可证范围；只声明源码中实际存在的机制。
- **本项目运行证据**：只有本项目的单元测试、合同测试和 Gazebo smoke 可以
  证明 DG-202604 当前行为。外部仓库均未在本项目环境运行，状态为
  `NOT_EXECUTED`，不能借其 README、截图或提交数据宣称兼容或性能。
- **发现线索**：`hermanumrao`、`privvyledge`、`wozuobuchu`、`DeathstrokeN`、
  `whouare-dot`、`alitekes1` 等尚未在本轮固定 commit 与源码哈希；它们不支撑
  当前采用结论，后续若要使用必须重新完成许可证、源码和运行验证。

固定源码也不等于可直接采用。例如 aulv99 把任务状态、覆盖统计、控制器和
`/cmd_vel` 写入口放在同一节点，正好证明本项目坚持 `mission_supervisor`、
轨迹控制和授权命令链分离的必要性；spacecomer 的报告则明确保留长时探索不稳，
不能把“能够启动并建图”写成稳定自主运行。

检索不使用“高星/官方”作为硬过滤器，而是组合功能词、消息名、算法名、故障词
和硬件词，例如 `ROS2 Ackermann pure pursuit collision`、`Humble Nav2 LiDAR`、
`Twist angular.z steering`、`base_link TF failure`。搜索结果必须继续回读 raw
README、LICENSE 和实际源码；本轮一个 0 星课程命中回读后只是 Next.js 模板，
没有 ROS 包或实现证据，已明确排除。另通过 `stars:<20` 检索发现并回读了
0 星清扫车、冰面整备车和控制器对比项目。星数只描述覆盖范围，不参与采用结论。
