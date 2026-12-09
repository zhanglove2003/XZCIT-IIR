# C50C ROS 2 导航与控制栈

Orange Pi 5 Pro 上的 ROS 2 Humble 工作区。现场服务由仓库根目录的 [systemd 单元](../../deploy/systemd/iir.target) 和 [部署配置](../../deploy/ENV_SCHEMA.md) 启动。

| 目录 | 现役职责 |
| --- | --- |
| [`c50c_uart3`](ros2_ws/src/c50c_uart3/README.md) | 持有 UART3 串口，解析 50 字节状态帧及 v3 扩展遥测，发布底盘诊断、电量、IMU、超声和候选里程计。使用同一个串口下发经过主机运动许可和安全仲裁的控制帧。 |
| [`c50c_odom`](ros2_ws/src/c50c_odom/c50c_odom/odometry.py) | 提供独立于 ROS 的平面里程计积分器，由串口桥构造候选里程计。 |
| [`iir_lidar_geometry`](ros2_ws/src/iir_lidar_geometry/iir_lidar_geometry/geometry.py) | 提供雷达扫描角、分箱和扇区计算，由底盘守卫和雷达节点共用。 |
| [`opi_robot`](ros2_ws/src/opi_robot/setup.py) | 驱动相机与雷达，融合雷达和超声证据并发布 `/drive_safety`。 |
| [`iir_navigation`](ros2_ws/src/iir_navigation/controller_plugins.xml) | 为 Nav2 提供 `GoalHeadingController` 插件。 |
| [`iir_vision_rknn`](ros2_ws/src/iir_vision_rknn/iir_vision_rknn/node.py) | 消费共享相机画面，提供巡检抓拍、缺陷结果发布和图片归档。 |
| [`iir_interfaces`](ros2_ws/src/iir_interfaces/CMakeLists.txt) | 生成巡检消息与抓拍服务类型，供视觉节点、Gateway 等调用。 |
| [`iir_interaction`](ros2_ws/src/iir_interaction/README.md) | 处理语音意图、对讲和播报，管理音频输出会话及优先级。 |
| [`nav2`](nav2/nav2_navigation.launch.py) | 通过独立入口启动 Nav2 定位和导航。`nav_relay.py` 把 `/cmd_vel_smoothed` 转发至 `/nav_cmd_vel`，并发布 `/nav/heartbeat`。 |
| [`config`](config/ekf.yaml) | 存放 EKF、AMCL 和场地地图。现场 EKF 融合候选里程计和 IMU，输出 `odom → base_link` 变换。 |

## 运行入口

- [底盘启动器](../../deploy/run-chassis.sh)默认对 `/dev/iir_chassis` 使用 v3。随包发布的 launch 入口保留单独的兼容和只读默认值，见串口桥文档。
- [导航启动器](../../deploy/run-nav.sh)编排传感器节点、EKF、定位和导航。地图、禁行掩膜和行为树按显式覆盖、现场参数中的绝对路径、发布内置默认值的顺序解析。
- [建图启动器](../../deploy/run-mapping.sh)启动 SLAM，并与导航进程通过同一把锁互斥。
- 浏览器使用 Web-Next。Python ROS 2 进程桥接话题和服务，Rust 服务提供 Web API 与浏览器连接，见[桥接协议](../Web-Next/deploy/BRIDGE_PROTOCOL.md)。
