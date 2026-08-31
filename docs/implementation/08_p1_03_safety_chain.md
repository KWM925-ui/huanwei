# P1-03 安全链实施记录

## 当前结论

P1-03 的四个 ROS 2 节点已经实现并接入 `p1_pc_sil.launch.py`：

- `command_arbiter`：校验来源、优先级、session、sequence、重放和命令租约，只输出一个确定候选；
- `safety_monitor`：只消费独立安全证据，生成短时 `SafetyPermit`，缺证据默认 DENY；
- `safety_gate`：车辆命令必须同时通过 readiness、execution、safety 三条租约、backend session 和车辆能力限值；
- `work_safety_interlock`：清扫命令必须同时通过三条租约、装置能力和容量满载保护。

四个节点都由 `system_manager` 负责 Lifecycle 顺序，节点本身不拥有任务状态机，也不直接访问 Gazebo、CAN 或真实底盘。

## 本轮关闭的问题

1. 命令仲裁器只记录真正选中的候选，避免低优先级候选被提前消费。
2. 所有命令转发保留原始生成时间和 `valid_for`，不会因跨节点转发而续租。
3. 车辆授权成功后的去重键保持不变，重复收到同一输入不会重复下发。
4. 车辆和作业 backend capability 只能收紧 P1 默认限值；能力变化会立即触发重新判定。
5. 保护停车使用当前已收紧的减速度限值；安全关闭命令使用当前装置 `device_id`。
6. watchdog 必须明确报告 `True`，并且四路 watchdog 状态/计数都必须在本地超时窗口内收到。
7. malformed DDS 转换和 malformed `ResetSafety` 请求均 fail-closed，不让回调崩溃。

## 可重复验证

在 WSL2 Ubuntu 22.04、ROS 2 Humble 下执行：

```text
PYTHONPATH=src/dg202604_runtime python3 -m unittest discover -s src/dg202604_runtime/test -p 'test_*.py'
47 passed

bash scripts/run_p1_02_gate_wsl.sh
p1_02_native_wsl_build=PASS
p1_02_runtime_probe=PASS

bash scripts/run_p1_03_smoke_wsl.sh
8 个受管 Lifecycle 节点均为 ACTIVE
p1_03_runtime_smoke=PASS
p1_03_launch_errors=0
vehicle_authorized=0
work_authorized=0
```

最后两项为 0 是预期结果：当前 `system_manager` 仍没有下游感知、导航、任务 supervisor 和正式 readiness 证据，系统必须保持 DENY，不能把“节点 ACTIVE”冒充成“车辆可以执行”。纯逻辑测试已经覆盖完整独立证据下的 permit allow、车辆 gate allow、过期/错 session/错 backend/能力超限/复位拒绝等路径。

## 尚未宣称完成的内容

- 还没有 Gazebo 动力学、导航、感知、任务规划或清扫结果闭环；
- 还没有 J6-HIL、CAN、真实底盘、机械臂或实体指标验收；
- P1 仿真 watchdog 目前通过 `std_msgs` 内部话题提供，已增加本地接收超时；真实车阶段必须替换为带 session、producer、sequence 和时间质量的正式安全证据；
- `physical_estop_*` 参数只允许作为 P1 仿真注入，不能作为真实车辆急停证明；
- P1-04 证据记录仍未开始，TestSpec 不能因此升级为 `RUNNABLE` 或 `EXECUTED`。

## 后续阶段

P1-04 已在 `09_p1_04_evidence_recording.md` 中完成记录器、审计快照和车辆 backend 故障注入。
下一步先执行 `10_p1_review_and_gazebo_entry_gate.md` 的阶段复盘；在 Gazebo 入口门禁打开前，
不补导航或任务堆叠。门禁打开后，按“车辆模型 -> 时钟/TF -> backend -> 独立 oracle -> 感知/定位/规划
-> mission_supervisor”顺序推进，所有正式结论仍以对应 TestSpec 的证据为准。
