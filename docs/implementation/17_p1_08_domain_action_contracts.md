# P1-08 领域 Action 契约

## 本次冻结

本步骤只冻结 `task_executor` 调用的三个内部长任务接口：

| Action | 权威服务端 | 当前状态 |
| --- | --- | --- |
| `task/navigate_to_pose` / `NavigateToPose` | `navigation_executor` | 只有 IDL，执行器待实现 |
| `task/execute_coverage` / `ExecuteCoverage` | `coverage_executor` | 只有 IDL，执行器待实现 |
| `task/clean_target` / `CleanTarget` | `target_task_executor` | 只有 IDL，执行器待实现 |

三个 Goal 都绑定 `request`、`mission_id`、`step_id`、`task_id`、不可变计划引用和地图引用，最后再携带对应的 typed step。这样重试可以复用同一领域身份，地图或计划换 revision 时不会静默继续旧任务。

## 结果规则

- 导航必须区分到达、部分完成、不可达、取消、停止、安全停止和失败，并在有意义时返回最终位姿与误差。
- 覆盖清扫必须返回目标、已完成、可达、遗漏和重复面积，以及结构化的未完成区域；百分比只能由这些原始量按 BL-04 计算。
- 定点清扫的 `CLEANED` 只能对应 `CleaningVerification.VERIFIED`。作业装置 ACK、车辆经过目标点或单帧目标消失都不能直接生成成功结果；`INCONCLUSIVE` 和 `RETRY_EXHAUSTED` 必须保留。
- 三个 Action 的取消都只是请求。服务端先完成车辆停车、作业装置安全收尾和证据记录，再返回最终取消或安全停止结果。
- `ResultStatus.code` 是机器判断依据，`detail` 只用于人读诊断；任何 Action 都不能把自己的结果直接当成 `MissionState` 的权威来源。

## 与 P1-07 的关系

P1-07 的 `task_executor` 继续只执行 `WAIT`。当它遇到导航、覆盖、定点清扫或返航步骤时，仍返回稳定的 `MISSION/6`，不发布车辆或作业命令。下一步才为每个 Action 编写独立 adapter，并为 adapter 增加取消、超时、不可达和安全联锁测试。

本步骤通过接口构建和合同校验，不代表导航、建图、感知、清扫、J6、CAN 或实体车能力已经通过验收。
