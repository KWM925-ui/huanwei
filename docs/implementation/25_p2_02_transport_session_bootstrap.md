# P2-02: 跨机 Transport Session Bootstrap

## 已实现范围

`core/transport_session.py` 实现了 P2 authority 侧的纯逻辑两阶段握手；
`nodes/transport_session.py` 仅将其映射到 ROS 2
`transport/session/establish` service 和 `transport/session_state` topic。

- J6 authority 是唯一 `run_id`、authority boot ID 与 channel session UUID
  的创建者；PC peer 只发送 REQUEST，随后用新 request ID、同一 nonce
  回显 authority candidate UUID 完成 CONFIRM。
- 幂等键为 `(requester_boot_id, request_id)`。相同 payload 在当前协商中
  重试返回相同结果；同 ID 不同 payload 返回 `COMMON/CONFLICT`。
- REQUEST 的确认 UUID 必须为零；CONFIRM 必须精确匹配 pending REQUEST，
  且 phase、request ID、confirmed UUID 以外字段不能变化。
- pending TTL 只使用 authority steady time，取请求的 `max_transport_age`
  与服务器 cap 的较小值；新 REQUEST 会撤销当前 P2 profile session。
- REQUEST/CONFIRM 接受后均只发布 `NEGOTIATING`。仅当 manifest 指定的
  startup proof 流均以相同 run/channel、非零 producer boot、递增 sequence
  通过隔离 gate 时，才发布 `READY`。
- PC `p2_session_peer` 从部署层注入同一组 profile hash、binding set 和 peer
  identity 参数；参数校验是无状态合同检查，不创建 authority run/boot UUID。
  独立进程只在 authority 明确 `CLOSED` 时自动尝试一次 REQUEST/CONFIRM，
  随后的 `NEGOTIATING` 表示等待 proof，不会清除已确认 candidate；失败、
  `CLOSED/DEGRADED` 或 epoch 轮换后均不隐式重连。
- proof gate 没有业务 payload 出口，返回值明确为
  `delivered_to_business=False`。READY 后业务数据必须重新发送并经过各自
  的 P2 ingress 检查。

## 当前边界

当前仓库没有冻结的 J6 SKU/BSP/OE、真实 cross-host DDS 或 vendor adapter
部署配置。因此 P2 authority 节点在缺少受控 hash、binding 列表和 proof 流
参数时 fail-closed；P2-02 local-DDS smoke 仅以 `synthetic_fixture` 标记
验证 ROS service/state 的字段和状态机连接。

该 smoke 不证明 J6-HIL、真实跨机 transport、真实传感器 ingress、CAN、
实车或赛事验收。真实 P2 transport adapter 到位后，必须把已认证连接身份
和每个 manifest binding 接到同一核心，并重跑 P2-HIL-05 的 native DDS 与
vendor adapter 路径。
