# P1-12 轨迹控制器基线

## 责任边界

`AckermannTrajectoryController` 是纯逻辑轨迹执行器。它消费 P1-10 生成的
`AckermannTrajectory`，把车辆实际位姿投影到轨迹弧长，并用速度相关前视点
计算阿克曼转角。规划速度剖面按实际路径进度取样，再叠加剩余距离制动上限、
最低接近速度、加减速限制和转角速率限制，最终转换成
`VehicleCommandValues`。命令通过注入的 `command_sink` 交给 ROS 适配层，
由适配层发布 `vehicle/command_candidate`；控制器本身不会创建或发布
`AuthorizedVehicleCommand`，也不能直接触达 `vehicle_backend`。

## 状态和停止规则

```text
IDLE -> TRACKING -> FINAL_STOPPING -> COMPLETED
                  \-> FAILED
```

- 只能从 `IDLE` 启动；正在执行或已结束时重复启动会被拒绝。
- 取消、安全许可失效、定位/速度反馈缺失、时钟倒退或控制器异常都会进入
  `FAILED`，并发出显式 `LONGITUDINAL_STOP` 候选。
- 进入 `FAILED` 后会继续提供 STOP 候选，必须由上层显式 `reset()` 后才能
  再启动；`reset()` 不等同于 `safety/reset`，不会生成新的任务许可。
- 名义轨迹时间只用于末端收敛超时边界，不再作为停车触发条件。执行器滞后时，
  控制器继续按实际路径进度发送受约束候选，不能在目标前因墙钟到点而停车。
- 实际位姿先进入位置和航向容差后才进入 `FINAL_STOPPING`，并持续发显式 STOP；
  实际速度低于停车阈值后才进入 `COMPLETED`。
- 越过目标、横向误差超过与 `trajectory_guard.clearance_m` 绑定的跟踪包络、
  最新场景中的实际车体 footprint 不安全、反馈缺失或末端收敛超时都会返回
  `FAILED` 并保持 STOP，不会自动切换倒车或用普通速度命令重新激活。

## 时钟和反馈

控制循环的时钟、睡眠函数和车辆反馈源均通过构造函数注入；P1 单元测试使用
确定性假时钟，ROS 适配层使用 steady clock。每个周期重新读取车辆反馈并
重新调用 provider 的 `stop_requested`，因此控制器不缓存旧的 session 或安全
许可。候选命令的时间戳、租约、producer identity 和 sequence 由 ROS 适配层
按现有 `candidate_sources.yaml` 生成，不能在控制器里复制一套授权逻辑。

实际进度跟踪采用成熟 Pure Pursuit/RPP 的工程原则：最近路径投影、速度相关
前视距离、接近目标降速和独立目标检查。当前没有直接包装 Nav2 插件，因为
Nav2 控制器依赖其 costmap、goal checker 和 `Twist` 插件边界，而本项目必须
保持 `FollowTrajectory -> VehicleCommandCandidate -> safety_gate -> ACK` 的
session/身份契约。实现只复用公开算法原则，没有复制外部仓库代码。

整轨 guard 只证明规划瞬间的名义轨迹安全。控制器现在在每个准备输出运动候选
的周期调用 `TrajectorySafetyGuard.evaluate_pose()`，用最新地图和障碍快照检查
实际车体包络；快照缺失、过期、预测不足、边界余量不足或障碍距离不足都会
fail-closed STOP。P1 的跟踪误差上限直接取同一 guard 的 `0.05 m` clearance，
不再使用约一个轴距的宽松阈值。

## ROS 2 接入状态

纯逻辑控制器现在由独立 `trajectory_controller` 节点承载。节点通过内部
`trajectory/follow` Action 接收导航执行请求，并把定位、障碍、地图、车辆
状态、车辆能力和许可消息转换成纯逻辑输入。导航节点只负责调用这个 Action，
不再把自己冒充成候选源。

接入顺序保持：

```text
trajectory_guard -> trajectory_controller -> command_arbiter
-> safety_gate -> vehicle_backend
```

## 2026-08-29 P1 PC-SIL 验证状态

本轮已在 Gazebo Classic synthetic fixture 中跑通端到端导航：Goal 接受、
`trajectory_controller` 候选、arbiter selected、safety gate authorized、正向
`cmd_vel`、轮速里程计前进和结束 STOP 均已观察。探针还逐字段关联了同一次
candidate/selected/authorized 的 `origin_command_id`、`selected_command_id`，
并要求运动命令和最终 STOP 都取得当前 `backend_session_id` 的 APPLIED ACK。

定向与回归结果为 runtime `119 passed`、interfaces `5 passed`、合同负向
`29/29 OK`、合同验证 PASS，以及 Gazebo SIL、模型、图审计和导航 smoke PASS。
这些结果只证明 P1 PC-SIL synthetic fixture，不证明动态障碍避让、真实感知、
制动硬件时延、J6-HIL、真实 CAN、实车或赛事最终验收。

历史同日启动日志分别记录过 `sim_vehicle_backend` 和 `sim_work_backend` 的
`rclpy service_send_response(timeout)`，失败发生在 Goal 前，readiness 或 Action
server 尚未形成；本轮清理测试进程后用同一导航 smoke 原样通过且未复现。该项
保留为 lifecycle/DDS 启动可靠性风险，不能与导航控制或安全门失败混为一谈。

本轮结构化证据连续运行 SIL、模型、图审计和导航四个独立 Gazebo 场景时，还
捕获到一次仿真时钟回零后的授权 source timestamp 超前当前 ROS time `1.82 s`；
导航按时间质量契约返回 `MISSION/6` 并 STOP，未放宽新鲜度。确认所有进程退出后
隔离重跑同一导航脚本通过。该现象归类为仿真时钟重置/启动顺序风险，后续应在
测试编排层显式隔离仿真时钟世代，不能在业务节点里接受未来时间戳。
