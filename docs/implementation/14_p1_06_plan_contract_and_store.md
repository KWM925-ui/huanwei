# P1-06 typed 任务计划与只读存储

## 本次完成

- 新增 `MissionPlan`、`MissionStep`、`MissionEdge` 和五种 typed step payload。
- 新增只读 `GetMissionPlan` ROS 2 service 类型。
- 新增不依赖 ROS 2 的 typed validator 与 `MissionPlanStoreCore`：

  - 计划引用必须包含非零 `plan_id`、正 `revision` 和 `sha256:` 规范哈希；
  - 规范化字节的哈希必须与引用一致；
  - 同一 `(plan_id, revision)` 的同内容重复注册是幂等成功；
  - 同一 revision 的不同内容拒绝，不能覆盖旧计划；
  - 查询时 hash 不匹配和不存在分别返回稳定的 `MISSION/4`、`MISSION/3`；
  - 没有 update/delete 接口，修改只能产生新的 revision。
- validator 现在检查 schema、UUID/hash、地图引用、五种步骤变体、任务图边和证据引用；
  规范化字节不包含 `plan_hash` 自身，避免自引用哈希。
- `immutable_plan_store` 在 configure 阶段只读取 package share 内的
  `p1_pc_sil_plan_fixture.json`，并通过 `mission/plan/get` 只读返回 typed 快照。
- `mission_supervisor` 的 START 在进入状态核心前必须先得到该 service 的异步成功校验；
  查询未完成时拒绝本次请求，不在监督器内复制计划内容。

## 证据

- ROS 2 Humble 构建（`BUILD_TESTING=OFF`）：`dg202604_interfaces`、`dg202604_runtime` 通过。
- 接口和运行时 pytest：69 项通过；运行时 unittest：66 项通过。
- 真实 ROS2 wire smoke：有效计划读取和错误 hash 的 `MISSION/4` 均通过。
- `validate_contracts.py`：`overall_contract_status=PASS`，`idl_msg=67`、`idl_srv=5`。
- P1-00 fixture、P1-01 profile 和 `git diff --check`：通过。

## 仍未做

这一步仍然没有实现自然语言解析、`PrepareMission` 写入流程、`task_executor`、
导航/覆盖/清扫领域 Action、Gazebo 任务闭环、J6、CAN 或实体车。
fixture 只是受控的 P1 contract smoke，不代表赛事任务已经完成，也不代表实体指标已验收。

因此 `G-10` 仍为 PASS，`P1_REVIEW_GATE` 仍保持 BLOCKED；下一步是把
`task_executor` 做成读取该服务的最小执行骨架，再接导航/覆盖清扫的真实 Action。
