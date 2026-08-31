# P1-07 task_executor 契约骨架

## 本次完成

- 新增纯逻辑 `TaskExecutorCore`：
  - 校验 ExecuteMission Goal 与当前 run/channel、只读计划、地图和策略版本一致；
  - 按 `mission_id + plan/map/policy` 做幂等保护，同一任务不会重复进入下游；
  - 再次检查步骤 index、步骤 ID、边引用和 `from_step_id + trigger` 唯一性；
  - 当前只实现 `WAIT` handler；导航、覆盖清扫、目标清扫和返航在没有领域 Action 时稳定返回 `MISSION/6`，不发布车辆或作业命令。
- 新增 ROS 2 `task_executor` LifecycleNode：
  - 通过 `mission/execute` 提供已有 `ExecuteMission` ActionServer；
  - 通过 `mission/plan/get` 读取 typed `MissionPlan`，不读取 fixture、不写计划存储；
  - 订阅执行授权和任务状态；session 轮换、授权撤销、节点停用或 Action cancel 都走安全终止；
  - 授权必须同时匹配当前 session、mission_id 和 RUNNING 状态；缺状态、旧 session、终态或撤销授权一律拒绝；
  - Action Result 返回总结果和逐步骤 `MissionStepResult`，并保留稳定 domain/code。
- 闭合 `mission_supervisor -> ExecuteMission -> task_executor` 的启动握手：
  - supervisor 只有在 Goal 被接受后才把 `STARTING` 推进为 `RUNNING` 并发布执行授权；
  - task_executor 在授权到达前短暂等待，超时、撤销或 session 轮换均安全失败；
  - Action Feedback 只更新监督器显示进度，Action Result 才能推进业务终态。
- P1-07 真实 ROS 2 wire smoke 已覆盖：旧 session 控制请求拒绝、计划异步校验、
  `STARTING -> RUNNING` 握手和未接入步骤的稳定 `MISSION/6` 失败；连续运行 3 次通过。
- 修正 `task_executor` 对 `mission/state` 的订阅 QoS，使其与 supervisor 的
  transient-local 状态快照一致，避免 deadline 不兼容导致执行器收不到 RUNNING 状态。
- `system_manager` 与 P1 SIL launch 已把生命周期顺序闭合为
  `immutable_plan_store -> task_executor -> mission_supervisor`。

## 明确未完成

当前只接入 `WAIT` handler；导航、覆盖清扫、目标清扫和返航 Action 尚未实现。因此本步骤
不会伪造车辆运动、清扫结果或赛事闭环；下一步应在保持握手契约的前提下逐个接入领域 Action。

## 验收边界

- `test_p1_07_task_executor.py` 验证纯逻辑幂等、session/计划一致性、图确定性和未接入步骤默认拒绝。
- ROS2 wire smoke 应验证 ActionServer 只读 GetPlan、错误 hash/session 稳定拒绝，并检查图上没有 task_executor 的车辆命令 publisher。
- supervisor/executor wire smoke 应验证当前 session 绑定、Goal 接受后才授权、反馈/终态回传，
  以及未接入领域步骤不会被 no-op 冒充成功。
- 可重复入口为 `scripts/run_p1_07_supervisor_executor_wire_smoke_wsl.sh`；它沿用 P1-01
  的临时 ASCII 构建目录和独立 ROS 2 domain，结束时只清理自己创建的临时产物。
- 本步骤不改变 `P1_REVIEW_GATE`，也不构成导航、清扫、J6、CAN 或实体车验收证据。

## 感知输入边界

垃圾识别模型由独立成员交付，当前阶段不训练、不转换、不声称模型准确率，也不把模型输出
接入任务完成结论。需要跑接口或流程测试时，只能使用显式标记的 synthetic/mock fixture：

- 数据、`model_id`、来源和运行清单必须写明 `synthetic_fixture`；合成 `score` 只是场景参数，
  不是 precision、recall、F1、mAP 或“正确率”。
- 合成数据不能满足 `perception_backend` 的真实能力证明，不能升级 `SystemReadiness`，
  不能进入赛事指标、J6 性能结论或清扫成功率分母。
- 真实模型交付后只替换 `pc_perception_backend`/`j6_perception_backend` 实现；下游继续消费
  同一 `DetectionObservationArray` 和 `PerceptionCapabilities`，再单独跑固定数据集、定位和
  端到端任务评测。
- 合成垃圾检测不能代替独立的障碍、边界、积水和落叶安全感知；机械臂/抓取仍不在当前实现范围。
