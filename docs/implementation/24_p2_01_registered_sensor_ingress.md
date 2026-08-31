# P2-01 注册传感器逐帧关联门

## 本增量解决的问题

P2 跨机或设备输入继续使用 ROS 2 标准 `Image`、`CameraInfo`、`PointCloud2`、
`Imu` 和 `Odometry`。这些标准消息不能携带 DG-202604 的 run/session 和时间质量，
因此必须与 `SensorSampleTiming` 逐帧关联。此前 manifest 已冻结规则，但运行包没有
可供 perception、localization、mapping 和 obstacle fusion 共用的实现。

本增量新增：

- ROS 无关的 `RegisteredSensorAssociation`，按活动 session、注册 stream、源时间和
  frame 精确配对；
- `RegisteredPointCloudIngress` ROS 适配器，复用冻结的 PointCloud2、sidecar 和
  transport-session QoS；
- payload/sidecar 任意到达顺序、重复键、生产者重启、乱序、session 轮换、缓存超时和
  hard-drop 年龄的 fail-closed 测试；
- sidecar `MessageContext.schema_version == 1.0.0`，并在到达、配对和消费时分别检查
  独立的 `source_stamp` 与 `receive_stamp`，接收时间不得冒充采集时间；
- 一个明确标记 `synthetic_fixture` 的 live ROS 2 smoke，证明三维 z 数据未经二维投影
  即可通过统一输入门。

关联缓存只用于等待另一半消息，不能延长 80 ms 点云 hard-drop 年龄。session 心跳本地
年龄超过 100 ms、同一 session 内 timing producer boot 改变、源时间无效或不同步时，
均不向下游交付样本。

ROS 适配器把最终 `validate_for_use` 与快速 `on_sample` 复制/入队回调放在同一把锁内，
避免 session 恰好在校验和交付之间轮换。地面分割、聚类和高程图等耗时计算不得在该
回调中执行，应由消费方工作线程处理，并在真正产生业务状态时继续核验其所属 session。

## 与三维环境理解的边界

本增量保留完整 `PointCloud2`，不把落叶、地面起伏或障碍压成二维点。当前
`ObstacleTrack` 仍是轨迹控制器使用的平面安全投影；在地面分割、高程图和 3D 聚类组件
选型完成前，不直接修改该冻结 wire contract。后续应由独立 obstacle/terrain backend
同时维护三维几何和供阿克曼平面控制使用的保守投影，不能把两种职责揉进控制器。

## 外部实现检索快照

2026-08-30 通过 GitHub 仓库检索查看了成熟项目和低星个人项目。以下仅用于限定后续
选型，不代表已经采用或在 J6 上验证：

| 仓库 | 检索到的公开信息 | 当前处理 |
| --- | --- | --- |
| `dfki-ric/ground_segmentation_ros2` | ROS2 地面分割 wrapper；GitHub 标注 BSD-3-Clause | 优先候选；需核对 Humble 构建、输入字段、CPU/内存和固定提交 |
| `Ikhyeon-Cho/FastDEM` | 面向嵌入式移动机器人的 2.5D 高程图；GitHub 标注 BSD-3-Clause | 高程图候选；需验证车辆场景、点云密度和 J6 性能 |
| `Maik13579/pointcloud_server` | 低星个人项目；描述为动态滚动体素网格；GitHub 标注 Apache-2.0 | 只借鉴接口与滚动窗口思路，先读源码和测试再决定 |
| `Gunreben/obstacle_detection` | 低星个人项目；描述为 ROS2 点云聚类障碍检测；检索未显示许可证 | 不采用代码；可用于比较最小输入输出和失败模式 |
| `kea-eng/lidar_ground_segmentation_ros2` | 零星个人项目；GitHub 标注 MIT | 待验证实现完整性、维护状态和测试证据 |

GitHub 匿名 API 在继续读取 README/固定提交时返回限流，本轮没有绕过限流、登录、克隆
或下载依赖。正式采用前仍必须补固定提交、许可证文本、构建结果和目标硬件测量。

## 证据范围

本增量只能证明 `synthetic_fixture_sil_only` 的接口关联、错误拒绝和三维 payload 保留。
它不证明真实 3D 激光雷达、地面分割、障碍跟踪、真实定位、J6-HIL、CAN、实车或赛事验收。
