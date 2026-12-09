# XZCIT-IIR

基于 **STM32F407 + ROS 2 + OrangePi 5 Pro** 的巡检机器人 monorepo：STM32 底盘固件、ROS 2 感知导航栈、Web/网关服务与 OTA 运维一体的完整源码。

## 🗺️ 代码图谱

![XZCIT-IIR 代码图谱](docs/architecture.svg)

> 交互版（可缩放、一键导出 PNG / PDF）：[docs/architecture.html](docs/architecture.html)

## 代码结构

| 路径 | 说明 |
|---|---|
| `App/` | STM32 固件业务层：`protocol_v3`（UART3 帧状态机）· `safety_manager`（SOS/ESTOP/UV 门控）· `motor_control` + `diff_kinematics`（PID/差速运动学）· FreeRTOS 任务 |
| `Core/` | HAL 入口（`main.c`）与中断处理 |
| `Master/ROS/ros2_ws/` | ROS 2 包：`c50c_uart3`（底盘串口桥）· `c50c_odom`（里程计）· `iir_lidar_geometry`（雷达扫描几何）· `iir_navigation`（Nav2 导航）· `iir_vision_rknn`（RKNN 视觉）· `iir_interaction`（语音交互）· `opi_robot` · `iir_interfaces` |
| `Master/Web-Next/` | Rust axum Web 服务（:8088）：ros / audio / mic / speaker / safety |
| `Master/Gateway/` | Python 巡检 Gateway（:8089） |
| `Master/OTA/` | OTA 代理：STM32 ISP 刷写（stm32flash）、整机/模型更新、interlocks 回滚门控 |
| `Master/iir_common/` | Gateway/OTA 共享的轻依赖公共模块（管理员 Bearer 鉴权 `auth.py` 等） |
| `deploy/` | systemd 单元（`iir.target` 以 Requires 编排核心服务、Wants 编排外设服务）、Caddy HTTPS、安装与运维脚本、环境变量权威清单 `ENV_SCHEMA.md` |
| `scripts/` | 门禁与工具脚本：`check_encoding.py`、`check_architecture.py`（R1–R6 架构门禁）、`build_ota_package.py` |
| `tests/` | 门禁负向测试（`test_check_architecture.py`）与固件逻辑 pytest 单元测试 |

> 遗留 `Master/Web`、`Master/ROS/ros2_ws/src/iir_navigation_vision` 已于 Wave 1 退役（见 ADR-001）；本表不再列其现役描述。

> 注：实车电机驱动为 **PWM + INA/INB 驱动板**；D50A RS485 监控已退役（驱动目录 `Drivers/BSP/d50a_rs485/` 已删除，扩展帧 `byte[8]` 保留为 reserved 恒 0 以保持 50 字节线协议兼容）。

## 数据链路

```mermaid
flowchart TB
    USER["用户 / 浏览器"] --> CADDY["Caddy · HTTPS :443"]
    CADDY --> WN["Web-Next :8088（Rust axum）"]
    CADDY --> GW["Gateway :8089（Python）"]
    GW -. ota_state .-> OTA["OTA Agent"]

    subgraph HOST["OrangePi 5 Pro · ROS 2"]
        BUS["DDS 话题总线：manual/auto_cmd_vel · odom · scan · tf · image_raw/compressed"]
        UART3["c50c_uart3 底盘串口桥"]
        NAV["Nav2 + EKF 导航定位"]
        VIS["iir_vision_rknn RKNN 视觉"]
        VOICE["iir_interaction 语音交互"]
    end

    WN -- "ros.rs / WebSocket" --> BUS
    BUS <--> UART3
    BUS <--> NAV
    BUS <--> VIS
    BUS <--> VOICE

    subgraph MCU["STM32F407 固件（FreeRTOS）"]
        FW["protocol_v3 · safety_manager · motor_control"] --> MOTOR["电机驱动板（PWM + INA/INB）"]
    end

    UART3 <-->|"UART3 · /dev/iir_chassis · protocol_v3 帧"| FW
    OTA -.->|"停 iir-chassis 释放串口，CMD_ENTER_ISP + stm32flash 刷写"| FW
```

## 部署

- `deploy/install.sh`：整机部署到 OrangePi 5 Pro
- `deploy/systemd/iir.target`：Requires 核心服务（nav/gateway/web/web-bridge/https），Wants 外设服务（chassis/pulse/audio/mic/asr/aec/vision/mediamtx）
- `scripts/build_ota_package.py`：构建 OTA 升级包
- `deploy/ensure-site-env.sh`：现场级 `wp5.env` 守护（多车 DDS 隔离 `ROS_LOCALHOST_ONLY=1`、相机 udev 别名 `IIR_CAMERA_DEVICE=/dev/iir_camera`）。OTA 覆盖配置后执行一遍即可恢复；`--check` 可做验收，仅补缺失项、不改动已有值、不回显令牌

---
*代码图谱由 architecture-diagram 生成，更新于 2026-11-28*
