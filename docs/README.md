# XZCIT-IIR 文档中心

本页汇总 `XZCIT-IIR` 仓库中的所有文档，按「新人上手教程 → 架构与契约 → 分模块参考 → 历史归档」分层索引，方便快速定位现役权威资料。

## 1. 新队员上手教程（推荐按顺序阅读）

| 文档 | 内容摘要 |
|---|---|
| [代码导读（CODE_TOUR）](guides/CODE_TOUR.md) | 按角色给出阅读路线，沿遥控/导航、视觉巡检、BLE 配网、OTA 升级 4 条主线直达关键源码文件 |
| [本地开发与测试（DEVELOPMENT）](guides/DEVELOPMENT.md) | 编码规范、R1–R6 架构门禁避坑指南、STM32/ROS 2/Rust/Python/Android 构建与测试命令 |
| [实车部署与运维（DEPLOYMENT）](guides/DEPLOYMENT.md) | OrangePi 5 Pro 装机、`iir.target` 故障域、`wp5.env` 现场守护、车队部署与常见故障排查 |

## 2. 架构与权威契约（现役）

| 文档 | 内容摘要 |
|---|---|
| [全景代码图谱（交互版 HTML）](architecture.html) / [SVG](architecture.svg) | 5 层全景架构、模块路径、协议与端口拓扑，支持缩放与导出 PNG/PDF |
| [架构与所有权总览](architecture/overview.md) | 生产入口、依赖方向、状态持久化所有权、发布与部署数据契约、验证入口 |
| [架构决策记录](architecture/decisions.md) | 已采纳的跨模块边界与治理决策 |
| [治理进度与任务池](architecture/progress.md) | 架构治理批次状态与待确认边界 |
| [ADR-001 简化与退役决策](00_Global/ADR-001_SIMPLIFICATION_AND_RETIREMENT.md) | 遗留 `Master/Web`、`iir_navigation_vision` 等模块退役背景 |
| [ADR-002 网关边界决策](00_Global/ADR-002_GATEWAY_BOUNDARY.md) | Web-Next、Gateway、OTA 与 Caddy 之间的职责边界 |
| [端口与职责映射](../deploy/PORT_MAP.md) | Caddy `:8443`/`:8080` 与各回环服务的路由和访问边界 |
| [环境变量权威清单](../deploy/ENV_SCHEMA.md) | 所有受支持 `IIR_*` 与受控遗留环境变量说明 |

## 3. 分模块技术参考

### STM32 底盘固件
- [固件说明（README_firmware）](STM32/README_firmware.md)：MCU 引脚、编译构建与外设说明
- [UART3 扩展协议（protocol_v3_ext）](STM32/protocol_v3_ext.md)：50 字节扩展帧定义、CRC 校验与字段约定
- [编码器与安全审计](STM32/CHASSIS_ENCODER_AND_SAFETY_AUDIT_20261127.md)：编码器采样与安全门控核查记录

### ROS 2 感知、导航与语音
- [ROS 2 栈总览](ROS2/README_ros2_stack.md) · [`Master/ROS/README.md`](../Master/ROS/README.md)
- [底盘串口桥 `c50c_uart3`](ROS2/README_c50c_uart3.md)：串口仲裁、帧解析与里程计发布
- [语音交互 `iir_interaction`](ROS2/README_iir_interaction.md)：唤醒、ASR、Piper TTS 与音频控制

### Web、Gateway、OTA、BLE 与 Android
- [WP5 接口契约](Web/WP5_INTERFACES.md)：Web/Gateway REST 与 WebSocket 接口说明
- [ROS Bridge 协议](../Master/Web-Next/deploy/BRIDGE_PROTOCOL.md)：`Web-Next` 与 `ros_bridge_shim.py` 之间的 HTTP 帧格式
- [Gateway OTA 遥测契约](../Master/Gateway/OTA_STATE.md)：`/internal/ota/state` 本机观测数据结构
- [OTA 安全验收](../Master/OTA/SECURITY_ACCEPTANCE.md)：升级包签名/摘要校验与安全门控说明
- [BLE GATT 配网协议](Web/BLE_GATT_PROTOCOL.md)：UUID、分片重组与 Wi-Fi 配网状态机
- [Android 伴生应用](../Master/Android/README.md)：模块布局与 Gradle 构建说明

### 部署与车队运维
- [HTTPS 与证书配置](../deploy/HTTPS.md) · [Wi-Fi 热点配置](../deploy/WIFI_HOTSPOT.md)
- [车队离线部署 MCP](../deploy/fleet_mcp/README.md)：`inspect_robot` / `prepare_release` / `deploy_robot` 工具说明

## 4. 历史阶段记录与验收归档

> 以下文档记录了早期阶段（WP1–WP6、Stage 4 上机验证、重构交接）的现场快照，查阅现役接口与边界时请以上文「架构与权威契约」为准。

- `docs/00_Global/`：重构进度（`REFACTOR_PROGRESS.md`）、WP3/WP6 计划、Stage 4 实机验收与交接记录、`交接模板.md`
- `docs/WP4/`：视觉导航 WP4 阶段计划与实机验收记录（`docs/evidence/wp4-20261128/` 含探针脚本）
- `docs/ROS2/FIX-03_BASELINE_REVIEW.md`、`ORANGE_PI_SECTION3_RESULTS.md`、`docs/Web/HANDOVER.md`
