# c50c_uart3

`c50c_uart3_node` 是 STM32 底盘与 ROS 2 之间的 UART3 桥。节点将底盘遥测转成 ROS 话题，并通过同一个串口文件描述符发送经安全仲裁的控制帧。

## 启动方式

| 入口 | 协议默认值 | 写入和里程计默认值 |
| --- | --- | --- |
| 现场 `iir-chassis.service` → [`run-chassis.sh`](../../../../../deploy/run-chassis.sh) | `v3`，`/dev/iir_chassis`，115200 baud | 开启 `drive_enable`、`drive_input_enable`、`drive_fd_authorised` 和候选里程计。候选 TF 关闭，由 EKF 提供正式 TF。 |
| [`ros2 launch c50c_uart3 c50c_uart3.launch.py`](launch/c50c_uart3.launch.py) | `baseline`，`/dev/ttyACM1`，115200 baud | 驱动相关开关和候选里程计关闭。该入口支持显式传参使用 v3。 |
| 直接运行 [`c50c_uart3_node`](c50c_uart3/uart3_node.py) | `v3`，必须设置 `device` | 驱动相关开关和候选里程计关闭。 |

节点按显式配置选择协议。v3 通过固件会话和逐帧序号约束控制帧，`baseline` 保留无会话确认和无序号的旧速度指令。ROS 侧的速度输入包括 `/manual_cmd_vel`、`/nav_cmd_vel`、`/auto_cmd_vel` 和 `/demo_cmd_vel`，详见[命令接线](c50c_uart3/chassis_cmd/guard_wiring.py)和[运动许可](c50c_uart3/motion_guard.py)。

启动前关闭其他 UART3 读取程序。节点根据 `drive_enable` 以读写或只读模式打开设备，并通过 `TIOCEXCL` 阻止后续打开。已持有串口的进程仍可能继续读取，且会受到同一 tty 配置变更的影响。节点会扫描 `/proc` 并告警可能的占用。

## 协议与话题

以[固件协议定义](../../../../../App/protocol/protocol_v3.h)和[编码实现](../../../../../App/protocol/protocol_v3.c)为准。主状态帧标称 20 Hz，长度 50 字节。第 0 字节为 `0x7B`，第 48 字节为前 48 字节的 XOR 校验，第 49 字节为 `0x7D`。多字节字段按大端编码。线上还交错发送会话、扩展安全与回充、回充目标、版本等帧，由[上行流解析器](c50c_uart3/uplink_stream.py)识别。

| 字节 | 现役固件字段 |
| --- | --- |
| 1 | 停机原因掩码，`0` 表示允许运动。 |
| 2–7 | 底盘 `vx`、`vy` 和 `wz`，分别为 mm/s、mm/s 和 mrad/s。差速底盘 `vy` 为零。 |
| 8–19 | 映射至 ROS 轴的三轴加速度与陀螺仪 LSB，停机时陀螺 Z 清零。 |
| 20–21 | 电池电压（mV）。 |
| 22–37 | A/B/C/D 四轮速度（mm/s），由编码器增量计算。Python 保留历史字段名 `encoder_counts`。 |
| 38–45 | A/B/C/D 对应的实际 PWM 比较值。 |
| 46–47 | 前置超声距离（mm）。`0xFFFF` 表示无回波或读数无效。 |

- `imu/data_raw` 发布加速度与角速度，姿态协方差首项为 `-1`，表示姿态不可用。当 `stop_flag` 非零时，节点将整组角速度标记为不可用。
- `/diagnostics`、`/chassis/safety_status`、`/chassis/dock_status`、`/dock/target`、`/chassis/version` 发布底盘状态、回充和固件版本证据。
- `/ultrasonic/front` 与兼容话题 `ultrasonic_front` 发布同一份前置超声数据。
- `/battery_state` 与 `/battery_voltage` 来自真实底盘电压。`battery_empty_v` 默认 20.5 V，`battery_full_v` 默认 23.5 V，`battery_stale_s` 默认 2 秒。无效或过期读数停止发布，详见 [Gateway OTA 状态接口](../../../../Gateway/OTA_STATE.md)。

## 诊断参数

| 参数 | 节点默认值 | 用途 |
| --- | --- | --- |
| `frame_id` | `imu_link` | IMU 消息坐标系。 |
| `accel_variance` / `gyro_variance` | `0.01` / `0.001` | IMU 协方差占位值。 |
| `frame_gap_warn_s` | `0.25` | 状态帧间隔告警阈值（秒）。 |
| `serial_starve_reopen_s` | `5.0` | 串口静默后重开设备的等待时间（秒），`0` 关闭。 |
| `serial_idle_dtr` / `serial_idle_rts` | `-1` / `-1` | 空闲电平，`-1` 保留现有电平。 |
| `ultrasonic_frame_id` / `ultrasonic_max_range_m` | `ultrasonic_front` / `4.5` | 超声坐标系和最大量程（米）。 |
| `odom_topic` / `odom_frame_id` / `odom_child_frame_id` | `odom_candidate` / `odom` / `base_link` | 候选里程计的话题和坐标系。 |
| `odom_max_interval_s` | `0.5` | 候选里程计可跨越的最大帧间隔（秒）。 |
| `odom_unmeasured_variance` | `1e6` | 候选里程计填充未测量维度的大协方差。 |

## 候选里程计与时间

启用 `odom_enable` 后，[`OdomCandidate`](c50c_uart3/odom_msg.py)对底盘 `vx`、`wz` 积分并发布 `odom_candidate`。候选发布器拒绝解析到全局 `/odom` 的配置，以便由 EKF 独立提供正式里程计。另有默认关闭的 `odom_tf_enable` 用于候选 TF 验证。启用前确认同一 `odom → base_link` 变换没有其他发布者。

状态帧没有采样时间戳和序列号。ROS 消息使用节点接收时间，积分使用主机单调时钟。重连后丢弃残余半帧，首个完整帧重建时间基准，保留已积分的位姿。重复、倒退或超过 `odom_max_interval_s`（默认 0.5 秒）的时间步跳过积分。协方差默认是占位值，物理轴向、速度标度与协方差应在实车标定时确认。

## 构建与验证

在仓库根目录运行。

```bash
source /opt/ros/humble/setup.bash
cd Master/ROS/ros2_ws
colcon build --symlink-install
source install/setup.bash
colcon test --packages-select c50c_odom iir_lidar_geometry c50c_uart3 opi_robot
colcon test-result --verbose
```

固件与 Python 的逐字节互操作由仓库根目录的 CTest 主机测试运行。该测试通过构建的 `proto_bridge_cli` 调用真实固件编解码器。

```bash
cmake --preset host-test
cmake --build --preset host-test
ctest --preset host-test --output-on-failure
```
