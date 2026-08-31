# P1 Ackermann Gazebo 夹具

这里是 P1 的第一版可复现车辆夹具，不是最终实体车模型。

- 轴距：`0.60 m`
- 轮距：`0.90 m`
- 轮胎半径：`0.15 m`
- 车体外廓：`1.50 m x 0.90 m`
- 最大前轮转角：`0.65 rad`
- 最大前进速度：`1.0 m/s`
- 世界固定为 ODE、`0.001 s` 步长、`1000 Hz` 更新

模型使用 ROS 2 Humble 自带的 `libgazebo_ros_ackermann_drive.so`。按照该插件官方示例，
每个前轮用一个 universal joint 表示：第一轴负责转向，第二轴负责滚动。插件只发布距离、
转角和关节状态，显式关闭
world-pose odometry、`publish_odom_tf` 与 `publish_wheel_tf`，因此不会成为
`map -> odom -> base_link` 业务 TF 的 authority。Gazebo 的真实位姿只能供独立 oracle 使用。

差速模型没有放入这里。它只能作为消息和安全链夹具，不能替代本模型完成运动学验收。

## 可视化入口

需要在显示器上查看车辆时，使用工作区脚本：

```bash
bash scripts/run_p1_gazebo_visualization_wsl.sh
```

该入口复用 `p1_gazebo_sil.launch.py`，并额外启动 Gazebo `gzclient` 和本机
`foxglove_bridge`。Gazebo 使用这里的 SDF 作为车辆几何与动力学唯一来源；Foxglove
只观察 ROS 2 话题、TF、时钟和连接图，不发布车辆命令，也不调用 ROS 服务。
Foxglove 通过 `visualization/dg202604_ackermann.visual.urdf` 显示车体；该 URDF
只复制外形和固定子坐标系，不模拟转向或轮速，不能替代 SDF 动力学证据。

在 Windows 浏览器打开 `https://app.foxglove.dev`，选择 WebSocket 连接并填写
`ws://127.0.0.1:8765`。3D 面板的固定坐标系可设为 `map`，常用观察话题包括
`/tf`、`/tf_static`、`/sensors/wheel/odometry`、`/vehicle/state`、
`/vehicle/command_selected`、`/vehicle/command_authorized` 和
`/vehicle/command_ack`。这套观察入口不替代 P1 headless smoke，也不把 Gazebo
结果当作 J6、实车或赛事验收证据。
