# 代码导读（Code Tour）

这份导读面向刚接触 `XZCIT-IIR` 的开发者：先按角色给出最短阅读路径，再用 **4 条端到端业务主线** 把跨语言源码串起来，方便你改代码前快速定位入口与边界。

## 按角色的推荐阅读路径

| 你的方向 | 先看这几个文件 |
|---|---|
| **STM32 嵌入式** | `Core/Src/main.c` → `App/tasks/app_tasks.c` → `App/protocol/protocol_v3.c` → `App/safety/safety_manager.c` → `App/kinematics/diff_kinematics.c` & `App/control/motor_control.c` |
| **ROS 2 / 导航 / 视觉** | `Master/ROS/ros2_ws/src/c50c_uart3/c50c_uart3/uart3_node.py` → `c50c_odom/c50c_odom/odometry.py` → `iir_lidar_geometry/` → `iir_vision_rknn/iir_vision_rknn/node.py` |
| **Web 前端与 Rust 后端** | `Master/Web-Next/src/main.rs` → `src/ws_control.rs` → `src/ros/queue.rs` & `src/ros/status.rs` → `deploy/ros_bridge_shim.py` → `web/index.html` |
| **Python 后端（Gateway / OTA / BLE）** | `Master/iir_common/auth.py` → `Master/Gateway/app/main.py` → `Master/OTA/app/main.py` & `interlocks.py` → `Master/BLE/app/gatt.py` & `protocol.py` |
| **Android 伴生端** | `Master/Android/README.md` → `IirApplication.kt` → `AppContainer.kt` → `ble/`、`network/`、`ota/`、`ui/` |
| **运维与交付** | `deploy/systemd/iir.target` → `deploy/Caddyfile` → `deploy/PORT_MAP.md` → `deploy/ENV_SCHEMA.md` → `deploy/install.sh` |

---

## 主线一：遥控 / 导航指令如何走到电机

```
浏览器 / Android ──(HTTPS/WS :8443)──▶ Caddy ──▶ Web-Next (:8088)
  ──(HTTP 桥接帧)──▶ ros_bridge_shim.py ──(DDS)──▶ c50c_uart3
  ──(UART3 50B 帧)──▶ STM32 protocol_v3 → safety_manager → diff_kinematics → motor_control → PWM+INA/INB
```

1. **前端发起指令**：浏览器控制台（`Master/Web-Next/web/`）或 Android 端通过 Caddy（`deploy/Caddyfile`）连到 `Web-Next` 的 `/ws`。
2. **Rust 后端鉴权与排队**：
   - `Master/Web-Next/src/ws_control.rs` 接收遥控/导航消息，并经 `src/safety.rs` 校验控制授权；
   - `src/ros/queue.rs` 维护命令队列、控制意图与回执；`src/ros/http.rs` 通过本机 HTTP 把指令转给 ROS 隔离层。
3. **ROS 2 隔离桥与底盘仲裁**：
   - `Master/Web-Next/deploy/ros_bridge_shim.py` 将 HTTP 帧转换为 ROS 2 DDS 话题（`manual_cmd_vel` / `auto_cmd_vel`），同时把 `/odom`、`/scan`、`/map` 与图像回传给 `Web-Next`；
   - `Master/ROS/ros2_ws/src/c50c_uart3/c50c_uart3/uart3_node.py` 订阅速度指令，经 `motion_guard.py` 与 `dock_safety.py` 做上位机运动仲裁与避障，再通过 `protocol_v3_ext.py` 打包为 50 字节协议帧写入 `/dev/iir_chassis`。
4. **STM32 实时执行与安全兜底**：
   - `App/protocol/protocol_v3.c` 解析串口帧并检查 CRC 与通信心跳；
   - `App/safety/safety_manager.c` 独立执行硬安全门控（SOS、急停 ESTOP、欠压 UV 锁存）——即使上位机异常也能立刻切断输出；
   - `App/kinematics/diff_kinematics.c` 将 `(v, ω)` 解算为左右轮目标转速，`App/control/motor_control.c` 执行闭环 PID 并输出到 `Drivers/BSP/` 的 PWM + INA/INB 驱动板。

> **关键设计边界**：上位机 `motion_guard.py` 与 MCU 侧 `safety_manager.c` 属于不同故障域，不能互相替代。

---

## 主线二：视觉巡检抓拍、归档与告警

1. **视频流采集与推理**：
   - 相机服务（`deploy/run-camera.sh`、`deploy/camera_rtsp_bridge.py`）采集画面并同步推送到 MediaMTX（RTSP `:8554` / WebRTC `:8889`）与 ROS 图像话题；
   - `Master/ROS/ros2_ws/src/iir_vision_rknn/iir_vision_rknn/node.py` 调用 RKNN NPU 后端（`backends.py`、`preprocess.py`、`postprocess.py`）完成缺陷检测并产出标注结果。
2. **Gateway 抓拍与归档**：
   - `Master/Gateway/app/main.py` 暴露 `/api/inspection/*`、`/ws/inspection` 与 `/captures/*`；
   - `Master/Gateway/app/backends.py` 封装 ROS/本地抓拍后端，`history.py` 负责 JSONL 持久化与有界内存索引，归档完成后经 `/ws/inspection` 向浏览器与 Android 广播缺陷告警。
3. **跨服务状态桥接**：
   - `Master/Gateway/app/ota_state.py` 仅在回环地址暴露 `/internal/ota/state`，按 `Master/iir_common/ota_telemetry.py` 的时效规则向 OTA Agent 提供电量、运动与固件版本快照。

---

## 主线三：现场无网环境下的 BLE 首次配网

1. **独立配网守护进程**：`deploy/run-ble-prov.sh` 启动 `Master/BLE/app/main.py`，通过 BlueZ D-Bus 注册 GATT 服务（`gatt.py`），不依赖 ROS 2 或 Web 服务。
2. **跨端分片协议**：`Master/BLE/app/protocol.py` 与 Android 端 `ble/BleUuids.kt`、`ble/ChunkProcessor.kt` 共享同一套 GATT UUID 与分片重组契约（协议细则见 [`docs/Web/BLE_GATT_PROTOCOL.md`](../Web/BLE_GATT_PROTOCOL.md)）。
3. **网络切换与状态回传**：`Master/BLE/app/wifi.py` 通过 NetworkManager 扫描周边 Wi-Fi、下发连接凭据，并把当前 IPv4 与连接状态返回给 Android 端；配网完成后 Android 切换为局域网 HTTPS/WS 访问 Caddy。

---

## 主线四：安全 OTA 升级与回滚闭环

1. **构建升级包**：`scripts/build_ota_package.py` 按目标平台生成包含 `manifest.json`（版本号、目标路径、尺寸、SHA-256）的升级包；GitHub Release 侧由 `scripts/write_release_metadata.py` 生成 `latest.json` 与 `SHA256SUMS`。
2. **接收与安全门控**：
   - 客户端（Web 控制台、Android `OtaCoordinator` 或车队脚本 `scripts/fleet_ota.py`）经 Caddy `/api/ota/*` 上传升级包到 `Master/OTA/app/main.py`（`:8090`）；
   - `manifest.py` 与 `archive.py` 校验清单与哈希；`interlocks.py` 通过 `telemetry.py` 读取 Gateway `/internal/ota/state`，确认机器人静止、电量达标等前置条件后才允许刷写。
3. **分目标执行与回滚**：
   - **STM32 固件**：`stm32_flasher.py` 先暂停 `iir-chassis.service` 释放 `/dev/iir_chassis`（因 `iir.target` 以 `Wants=` 挂载底盘桥，不会级联拉停 Gateway/HTTPS/OTA），发送 `CMD_ENTER_ISP` 后调用 `stm32flash` 刷写；
   - **主机软件与 RKNN 模型**：`backends.py` 维护版本目录及 `current` / `previous` 软链接，部署后若健康检查失败可原子回滚。

---

## 下一步建议

- 准备在本地改代码和跑测试：继续读 **[本地开发与测试教程](DEVELOPMENT.md)**。
- 准备上 OrangePi 5 Pro 部署或排查现场问题：继续读 **[实车部署与运维教程](DEPLOYMENT.md)**。
