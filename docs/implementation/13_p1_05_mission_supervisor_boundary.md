# P1-05 独立任务监督器边界

## 目标

把“开始、暂停、恢复、返航、取消、停止”统一收敛到一个独立的
`mission_supervisor`，使 M1/PWA、语音入口和定时器只提交意图并读取权威状态。

## 已实现

- `MissionControl` 服务：唯一任务意图入口。
- `mission/state`：唯一 `MissionState` 发布者，使用可靠、`transient_local`、深度 1 的状态快照 QoS。
- `mission/execution_authorization`：由 supervisor 独占发布的短租约；非 `RUNNING` 时始终撤销。
- `MissionState.state_revision`：每次接受状态转换递增，支持乐观并发检查。
- 幂等键：`(source, subject_id, request_id)`；同键同载荷返回原响应，同键不同载荷返回 `COMMON/CONFLICT`。
- `START` 必须引用非空、已校验计划身份；缺计划或 readiness 不满足时拒绝。
- 监督器不发布车辆/作业命令，不直接访问 Gazebo、CAN、感知或导航。

## 当前刻意未做

P1-05 不伪造 task executor 的完成确认：`START` 只进入 `STARTING`，不会自动变成
`RUNNING` 或 `COMPLETED`。后续 task executor、导航和结果验证器接入后，才由真实执行反馈
推进过渡态和终态。

## 证据

- `test_p1_05_mission.py`：6 项纯逻辑状态、幂等、revision、计划和默认拒绝测试。
- 安装态 ROS 2 wire smoke：`MissionControl` 转换和 `MissionState` 快照生成通过。
- 安装态 Lifecycle smoke：节点 configure/activate 成功；无 readiness 时 `START` 返回
  `COMMON/NOT_READY`，任务保持 `IDLE`。
- authority smoke：节点服务类型为 `MissionControl`，只声明 `mission/state` 和
  `mission/execution_authorization` 两个任务输出，不声明车辆或作业命令输出；唯一
  发布者约束仍由 `topic_manifest.yaml` 维护。
- 59 项既有 P1 单元测试全部通过，接口和 runtime 在 ROS 2 Humble 使用 `/tmp` 独立
  build/install 目录构建通过。

## 阶段结论

G-10 从 `MISSING` 提升为 `PASS`，但总门禁保持 `P1_REVIEW_GATE=BLOCKED`；这只表示
任务入口边界闭合，不表示导航、覆盖清扫、J6 或实体车已经完成。
