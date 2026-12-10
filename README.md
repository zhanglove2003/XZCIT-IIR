# XZCIT-IIR

基于 **STM32F407VET6 + OrangePi 5 Pro + ROS 2 Humble** 的智能巡检机器人 monorepo，集成差速底盘实时固件、ROS 2 感知与自主导航、RKNN NPU 视觉巡检、Rust/Python 上位机服务、原生 Android 伴生应用、BLE 现场配网以及安全 OTA 与车队交付体系。

## 核心特性

- **双故障域安全底盘**：STM32F407 侧运行 FreeRTOS 与独立 `safety_manager`（SOS / ESTOP / 欠压锁存），上位机 `c50c_uart3` 负责运动仲裁与避障；底层驱动采用 PWM + INA/INB 驱动板，核心 C 逻辑支持宿主机 CTest 离线单测。
- **ROS 2 Humble 感知与导航栈**：覆盖差速里程计（`c50c_odom`）、激光雷达几何与 Nav2/EKF 自主导航（`iir_navigation`、`iir_lidar_geometry`）、RKNN NPU 缺陷视觉推理（`iir_vision_rknn`）及离线语音交互（`iir_interaction`）。
- **轻量统一控制台与媒体链路**：Caddy 统一提供 HTTPS（`:8443`）/ HTTP（`:8080`）入口；Rust Axum（`Master/Web-Next`）内嵌原生 JS 控制台并通过 `ros_bridge_shim.py` 隔离 ROS 运行环境；MediaMTX 提供 RTSP/WebRTC 低延迟视频流。
- **现场首次配网与独立 OTA**：Android App（Kotlin + Jetpack Compose）支持 BLE GATT 分片配网与手机中转 OTA；`Master/OTA` 独立于 `iir.target` 运行，支持安全门控、STM32 ISP 刷写与 `current`/`previous` 原子回滚。
- **机器强制质量门禁**：CI 与本地统一执行 UTF-8/LF 编码门禁（`check_encoding.py`）、R1–R6 架构边界门禁（`check_architecture.py`）与跨语言协议契约测试。

## 全景代码图谱

![XZCIT-IIR 全景代码图谱](docs/architecture.svg)

> 交互缩放与一键导出 PNG / PDF：[docs/architecture.html](docs/architecture.html) · 权威架构与状态所有权说明：[docs/architecture/overview.md](docs/architecture/overview.md)

## 端到端数据链路

```mermaid
flowchart TB
    WEB["Web 控制台（浏览器）"] --> CADDY["Caddy · HTTPS :8443 / HTTP :8080"]
    APP["Android App（Kotlin/Compose）"] --> CADDY
    APP <-->|"BLE GATT 分片配网"| BLE["Master/BLE（BlueZ D-Bus + NM）"]

    CADDY --> WN["Web-Next :8088（Rust Axum）"]
    CADDY --> GW["Gateway :8089（FastAPI）"]
    CADDY --> OTA["OTA Agent :8090（独立故障域）"]
    CADDY --> MEDIA["MediaMTX · WebRTC :8889 / RTSP :8554"]
    OTA -. "loopback /internal/ota/state" .-> GW

    subgraph HOST["OrangePi 5 Pro · ROS 2 Humble"]
        SHIM["ros_bridge_shim.py"] <--> BUS["DDS 话题总线（ROS_LOCALHOST_ONLY=1）"]
        BUS <--> UART3["c50c_uart3 · c50c_odom"]
        BUS <--> NAV["iir_navigation · iir_lidar_geometry"]
        BUS <--> VIS["iir_vision_rknn · iir_interfaces"]
        BUS <--> VOICE["iir_interaction :8095 · opi_robot"]
    end

    WN <-->|"HTTP 帧与命令"| SHIM
    GW <-->|"抓拍与遥测"| BUS

    subgraph MCU["STM32F407VET6 固件（FreeRTOS）"]
        FW["protocol_v3 → safety_manager → diff_kinematics + motor_control"] --> BSP["Drivers/BSP（PWM + INA/INB · 编码器 · IMU）"]
    end

    UART3 <-->|"UART3 · /dev/iir_chassis · protocol_v3 50B 帧"| FW
    OTA -. "停 iir-chassis 释放串口 · CMD_ENTER_ISP + stm32flash" .-> FW
```

## 仓库目录结构

| 路径 | 说明 |
|---|---|
| `App/` | STM32 固件业务层：`protocol_v3`（UART3 50B 帧状态机）、`safety_manager`（SOS/ESTOP/UV 硬门控）、`diff_kinematics` + `motor_control`（差速运动学/PID）、`app_tasks`（FreeRTOS 任务） |
| `Core/` & `Drivers/` | STM32 HAL 入口（`Core/Src/main.c`）、中断与 `Drivers/BSP/` 板级外设驱动（实车为 PWM + INA/INB 驱动板，扩展帧 `byte[8]` 保留恒 0） |
| `Master/ROS/ros2_ws/` | ROS 2 工作区：`c50c_uart3`、`c50c_odom`、`iir_lidar_geometry`、`iir_navigation`、`iir_vision_rknn`、`iir_interaction`、`iir_interfaces`、`opi_robot` |
| `Master/Web-Next/` | Rust Axum Web 服务（`:8088`）与内嵌原生 JS 控制台（`web/`），经 `deploy/ros_bridge_shim.py` 对接 ROS 2 |
| `Master/Gateway/` | Python FastAPI 巡检网关（`:8089`）：手动/自动抓拍、归档历史、告警 WS 与本机 `/internal/ota/state` |
| `Master/OTA/` | 独立 OTA Agent（`:8090`）：升级包清单校验、安全门控（`interlocks.py`）、STM32 ISP 刷写与主机/模型原子回滚 |
| `Master/BLE/` | 独立 BLE 配网进程（BlueZ D-Bus + NetworkManager），负责现场首次 Wi-Fi 扫描与配网 |
| `Master/Android/` | 原生 Android 伴生应用（Kotlin + Jetpack Compose，Gradle `:app`），支持遥控、巡检查看、BLE 配网与手机中转 OTA |
| `Master/iir_common/` | Gateway / OTA / BLE 共享的轻量公共库（管理员鉴权 `auth.py`、OTA 遥测时效规则、偏好设置读取） |
| `deploy/` | systemd 单元（`iir.target`）、`Caddyfile`、MediaMTX 渲染、装机/现场脚本、`PORT_MAP.md`、`ENV_SCHEMA.md` 与 `fleet_mcp/` 车队离线部署工具 |
| `scripts/` | 门禁与发布脚本：`check_encoding.py`、`check_architecture.py`（R1–R6）、`build_ota_package.py`、`fleet_ota.py` |
| `tests/` | 仓库级门禁测试、固件宿主 CTest 单测（`tests/firmware_unit/`）与 C/Python 协议互操作测试 |
| `docs/` | 架构文档、代码图谱、新队员教程与模块参考手册（总索引见 [`docs/README.md`](docs/README.md)） |

> 遗留 `Master/Web`、`Master/ROS/ros2_ws/src/iir_navigation_vision` 及 D50A RS485 监控已退役（详见 `docs/00_Global/ADR-001_SIMPLIFICATION_AND_RETIREMENT.md`）。

## 5 分钟快速上手

```bash
# 1. 运行仓库编码与 R1–R6 架构门禁（仅需 Python 3，约 3 秒）
python3 scripts/check_encoding.py
python3 scripts/check_architecture.py

# 2. 编译并运行 STM32 固件纯 C 逻辑宿主单测（无需开发板）
cmake --preset host-test
cmake --build --preset host-test
ctest --preset host-test

# 3. 运行 Rust Web-Next 单元测试与前端语法检查
cd Master/Web-Next && cargo test --locked -- --test-threads=1

# 4. 运行仓库级 pytest 门禁测试
python3 -m pytest tests --ignore=tests/firmware_unit -q
```

更完整的分模块环境搭建、ROS 2 / Python / Android 构建测试命令，见 **[本地开发与测试教程](docs/guides/DEVELOPMENT.md)**。

## 文档与教程中心

| 文档 | 适合场景 |
|---|---|
| **[docs/README.md](docs/README.md)** | 全仓库文档总导航（区分现役手册与历史归档） |
| **[docs/guides/CODE_TOUR.md](docs/guides/CODE_TOUR.md)** | **新人首读**：按 4 条端到端业务主线串读核心源码 |
| **[docs/guides/DEVELOPMENT.md](docs/guides/DEVELOPMENT.md)** | 本地开发、6 大子系统编译/测试命令与 R1–R6 门禁避坑 |
| **[docs/guides/DEPLOYMENT.md](docs/guides/DEPLOYMENT.md)** | OrangePi 5 Pro 实车部署、`iir.target` 编排、现场配置与排障 |
| **[docs/architecture/overview.md](docs/architecture/overview.md)** | 系统架构、模块边界、状态持久化所有权与交付契约 |
| **[deploy/PORT_MAP.md](deploy/PORT_MAP.md)** · **[deploy/ENV_SCHEMA.md](deploy/ENV_SCHEMA.md)** | 端口路由映射与环境变量权威清单 |
