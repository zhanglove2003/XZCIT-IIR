# IIR 架构与所有权

本图以导入快照 `eef6402` 为基线，覆盖 STM32、Orange Pi、Web、Android 和交付链路。仓库只带有这次导入的 Git 历史，历史决策需结合 `AI_EXECUTION_PLAN.md`、现有测试和生产入口核对。

```mermaid
flowchart LR
    WEB[浏览器] --> PROXY[Caddy]
    APP[Android] --> PROXY
    APP <-->|BLE GATT| BLE[Ble 配网]
    PROXY --> HUB[Web-Next]
    PROXY --> GW[巡检 Gateway]
    PROXY --> OTA[OTA Agent]
    PROXY --> MEDIA[MediaMTX]
    OTA -->|loopback HTTP| GW
    HUB <-->|HTTP 帧与命令| SHIM[ROS Bridge Shim]
    SHIM <--> DDS[ROS 2 DDS]
    GW <-->|抓拍与遥测| DDS
    DDS <--> CHASSIS[c50c_uart3]
    DDS <--> NAV[Nav2 / EKF]
    DDS <--> VISION[视觉 / 雷达 / 语音]
    CHASSIS <-->|UART3| FW[STM32 / FreeRTOS]
    FW --> BSP[BSP / HAL / 外设]
    OTA -.->|独立升级路径| FW
```

## 生产入口与依赖方向

| 模块 | 入口和职责 | 对外契约与内部依赖 |
|---|---|---|
| STM32 | `Core/Src/main.c` 装配 HAL 与 FreeRTOS，`App/tasks/` 编排控制、IMU 和遥测 | `App/protocol/`、`safety/`、`kinematics/`、`control/` 为宿主测试可用的 C 逻辑。`Drivers/BSP/` 接设备，电机 BSP 注册控制输出。CMake 与 `C50C_HAL.ioc` 定义构建和板级约束。 |
| 底盘和 ROS | `run-chassis.sh`、`run-nav.sh`、`run-mapping.sh`、`run-vision.sh`、`run-ros.sh`。ROS 包在 `Master/ROS/ros2_ws/src/` | `c50c_uart3` 与 `opi_robot` 都依赖 `iir_lidar_geometry`。`c50c_uart3` 依赖 `c50c_odom`，`opi_robot.chassis_status` 使用 `c50c_uart3` 的帧解析器，`iir_vision_rknn` 依赖 `iir_interfaces`。其余跨包协作主要经 DDS、Nav2 插件与启动脚本。 |
| 语音交互 | `iir_interaction` 提供音频控制、ASR 和 ROS 接入，部署由相应 systemd 单元拉起。 | `iir_interaction/setup.py` 声明 HTTP 依赖和 `asr` 额外依赖。装机使用 `iir_interaction[asr]`，部署脚本提供板端 `piper` 命令。 |
| Web-Next | `Master/Web-Next/src/main.rs` 装配 axum REST、WebSocket 和 `/bridge`。`src/web_assets.rs` 负责内嵌资源和公开 URL | `web/index.html` 装配原生 JS，设计 token 在 `web/styles/tokens.css`。`deploy/ros_bridge_shim.py` 隔离 ROS 运行环境，HTTP 格式见 `Master/Web-Next/deploy/BRIDGE_PROTOCOL.md`。 |
| 巡检 Gateway | `run-gateway.sh` → `Master/Gateway/app` FastAPI + ROS 或本地后端。应用生命周期释放遥测采集器及抓拍后端。 | `/api/inspection/*`、`/ws/inspection`、媒体和 `/captures/*` 对应抓拍及归档。独立的本机 `/internal/ota/state` 为 OTA 提供带时间戳的观测，契约见 `Master/Gateway/OTA_STATE.md`。 |
| OTA Agent | `run-ota-agent.sh` → `Master/OTA/app`，独立 systemd 单元 | `/api/ota/*`、`/ws/ota/*` 管理升级。通过本机 HTTP 获取遥测，分别由板卡、主机和模型后端应用更新。`scripts/build_ota_package.py` 生成清单和载荷，OTA 按清单和部署约束校验。 |
| BLE 配网 | `run-ble-prov.sh` → `Master/BLE/app`，BlueZ D-Bus 适配器和 NetworkManager | `protocol.py` 与 Android `ble/BleUuids.kt`、`ble/ChunkProcessor.kt` 对应 GATT 和分片契约。独立配网进程只依赖共享 Python 包及系统工具。 |
| Android | `IirApplication` → `AppContainer` → HTTP/WS、BLE、OTA 客户端 | Compose 界面使用各页面 ViewModel。后端 HTTP 外观由 Caddy 暴露；BLE 为现场首次配网通道。 |
| 部署和交付 | `deploy/install.sh`、`deploy/systemd/iir.target`、`deploy/Caddyfile`、`deploy/mediamtx/render.py`、发布工作流 | systemd 定义启动和故障边界，Caddy 定义代理路由，MediaMTX 定义媒体流，`wp5.env.example` 提供装机模板，`ENV_SCHEMA.md` 索引受支持变量。`launch-python-service.sh` 统一 Python 服务的目录和导入路径，Gateway 通过 `ros-environment.sh` 加载 ROS。装机与 fleet staging 由 `build-ros-workspace.sh` 确定部署工作区的包和路径。 |
| 跨服务代码 | `Master/iir_common/`、ROS `iir_interfaces` 与跨语言协议契约测试 | Python 业务入口依赖共享代码，各服务通过 HTTP、WebSocket 与 GATT 契约对外协作。R4 阻止跨服务静态导入、共享代码对服务的反向依赖、生产代码中的顶层 `app` 导入，以及该范围内的静态导入环。 |

## 状态与持久化所有权

| 状态 | 写入权威 | 读取和派生 |
|---|---|---|
| 底盘会话、安全门控、执行输出与采样 | 固件 `App/protocol/`、`App/safety/`、`App/tasks/` 与对应 BSP | UART 帧经 `c50c_uart3` 解码发布。上位机运动仲裁/避障与 MCU 最终执行门控属于不同故障域。 |
| 串口命令仲裁、里程计、导航和电量 | `c50c_uart3` 持有会话与命令来路，`c50c_odom` 提供里程计模型，Nav2/EKF 提供导航定位，`nav_relay.py` 发布导航心跳 | Gateway 与 Web Bridge 是订阅者。OTA 消费 Gateway 的设备与版本快照，生产与消费两端共用 `iir_common/ota_telemetry.py` 的时效规则。 |
| 巡检记录与文件 | Gateway `main.py` 编排抓拍并提交记录，`history.py` 管理 JSONL 与有界内存集合，抓拍后端和视觉服务写媒体 | 归档成功后广播告警。浏览器和 Android 通过接口读取。 |
| OTA 应用任务与已激活版本 | OTA `main.py` 的 `OtaState` 管理进程内作业，`backends.py` 管理主机和模型的版本目录、`current`/`previous` 链接与回滚 | Web 和 Android 显示远端进度，Android `OtaCoordinator` 另持有手机中转任务。 |
| Web 原始观测、命令与公共状态 | `ros/model.rs` 持原始观测，`ros/queue.rs` 持命令、意图与确认，`state.rs` 持公共状态快照，`safety.rs` 持 Web 控制授权和 WS 日志 | `ros/status.rs` 或模拟器产出公共视图。`media.rs` 接收两种模式发布的图像、扫描、栅格和位姿，读方获取独立快照。浏览器 `store.js` 持显示层快照并接收 `ws.js` 转交的导航回执，`ws.js` 持媒体连接与重试。`app-camera.js` 持相机预览状态，`app-nav-map.js` 持导航和航点展示，`app-status.js` 展示系统状态，`app-logs.js` 持日志查询结果、筛选和刷新状态。遥控与地图各自持有按键、心跳和地图显示缓存。 |
| Web 音频状态 | `audio.rs` 判断 ALSA 设备在位性，`speaker.rs` 持音量缓存，`mic.rs` 持录音与播放状态 | `ros/status.rs` 持最后一次成功的设备与音量样本，叠加实时麦克风状态并输出 `status.audio`。 |
| 现场运行配置和用户设置 | systemd 读取 `wp5.env`；`prefs.rs` 写入 `robot_prefs.json`，`netcfg.rs` 协调 Web 设置与 Caddy 环境 | 相机桥与 BLE 通过 `iir_common/robot_preferences.py` 从磁盘读取偏好。有效记录由写入端、磁盘读取端和 HTTP 客户端共用[契约样例](../../Master/Web-Next/deploy/fixtures/robot-prefs/)。`ensure-site-env.sh` 补齐特定现场变量。浏览器主题与展示偏好在本机存储。 |
| 配网状态和移动端凭据 | BLE `Provisioner` 管理配网结果，`wifi.py` 处理配置、扫描和网络观测，NetworkManager 持网络连接，Android `SecureStore` 持加密主机凭据 | GATT 与 `Provisioner` 使用同一个 IPv4 查询。Android Home、Settings、Control 的 ViewModel 持页面状态。 |
| 鉴权和可观测性 | `iir_common/auth.py` 管理 Python 管理员令牌的配置来源和字节比较，`http_auth.py` 将 Bearer 失败映射为 HTTP 401。Web-Next 实现 HTTP、WS 与桥接授权。Rust `logging.rs` 与 Python `logging` 输出到服务日志 | 令牌格式、网络部署边界和真实调用方见 `deploy/ENV_SCHEMA.md`、`deploy/Caddyfile` 及邻近契约测试。 |

## 发布和部署的数据契约

| 契约 | 写入端 | 读取端 |
|---|---|---|
| `wp5.env` 实例与变量登记 | `provision-robot.sh` 基于站点配置写实例，Web 的 `netcfg.rs` 更新 Caddy 相关值。`wp5.env.example` 是模板，`ENV_SCHEMA.md` 登记受支持变量。 | systemd 与各服务的运行时设置。端口映射由 Caddy 路由和服务监听端点共同决定。 |
| Gateway 与 OTA 进程默认值 | 各自的 `app/settings.py` 持有默认值与环境变量解析规则。 | 两个服务的应用工厂和命令行入口调用各自的 `Settings.from_env()`。 |
| OTA 上传包内的 `manifest.json` | `scripts/build_ota_package.py` 记录目标平台、工件路径、版本、尺寸和哈希。 | `Master/OTA/app/manifest.py` 与 `models.py` 解包并校验，安装后端接收已解析的工件。 |
| GitHub Release 的 `latest.json` 与 `SHA256SUMS` | GitHub Release 工作流调用 `scripts/write_release_metadata.py` 生成下载元数据及发布文件的摘要。 | Android `LatestManifest.kt` 读取 `latest.json`，兼容扁平和嵌套格式。`bootstrap-github.sh` 依据 `SHA256SUMS` 验证下载。 |
| USB 部署包根目录的 `manifest.json` | 单文件 `bootstrap-github.sh` 与离线 `export-usb-bundle.sh` 分别记录发布树和运行时位置。 | `provision-robot.sh` 定义版本 1 接受规则。CI 将实际引导和导出产物交给该入口验证。 |
| Fleet 升级配置 | 运维提供机器人和升级包清单。 | `scripts/fleet_ota.py` 解析配置并调度升级，离线测试用本地 HTTP 服务模拟机器人。 |

## 验证入口

| 范围 | 现有验证 |
|---|---|
| 仓库 | `scripts/check_encoding.py`、`scripts/check_architecture.py`，`tests/test_check_architecture.py` 负责门禁负例。R5 检查遗留环境变量登记。R6 检查 OTA 单元与 `iir.target` 的直接生命周期关系及底盘弱依赖，覆盖两个单元的 `[Unit]` 和 `[Install]`。 |
| 固件 | `cmake --preset stm32-diff-release` 交叉构建，`host-test` 预设构建和运行 CTest。UART 跨语言测试由 CTest 把 `proto_bridge_cli` 路径传给 Python。 |
| ROS | Humble 环境下 `colcon build`、`colcon test`、七份预期报告的完整性检查和 `colcon test-result`。雷达几何、电量和心跳等测试可脱离 ROS。装机与 fleet 的构建命令用离线替身校验。 |
| Python | Gateway、OTA、BLE 的 pytest 套件同进程验证，使用各自的限定包名。完整 OTA 测试依赖 Linux TTY/PTY；部分部署测试也需要 Linux 路径和工具。 |
| Web | Cargo fmt、clippy、测试、aarch64 musl 构建，浏览器端 `node --test` 加 JS 语法检查。 |
| Android 与部署 | Android Gradle 构建工作流；Caddy 容器配置和路由验证；部署脚本、设备资产选择、升级与现场守护有 Python 测试。 |

UART 的 C/Python 帧互操作和 BLE 的 Python/Kotlin 分片共享样例均可离线验证。ROS shim 与 Web-Next 共用地图、雷达、相机和位姿桥接帧样例。DDS、BlueZ 真机配网、安装权限、串口刷写和传感器时序需在对应平台或实车验证。

治理批次与待确认边界见 [进度与任务池](progress.md)，已采纳方案见 [架构决策](decisions.md)。
