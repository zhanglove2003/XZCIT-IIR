# XZCIT-IIR · 智能巡检机器人

面向室内轻载巡检场景的移动机器人平台（`IIR` = **Intelligent Inspection Robot**）。以 **STM32F407VET6（FreeRTOS）** 作为实时安全底盘主控，结合 **OrangePi 5 Pro + ROS 2 Humble** 构筑自主导航、RKNN NPU 视觉巡检、Rust/Python 上位机服务、原生 Android 伴生应用、BLE 现场配网与独立 OTA 升级的完整整机系统。

## 一、系统亮点

- **双故障域安全底盘**：STM32F407 侧独立运行 FreeRTOS 与 `safety_manager`（SOS / 急停 ESTOP / 欠压锁存），所有电机输出收敛至单一安全出口；上位机负责运动仲裁、自主导航与避障，两者隔离互不替代。
- **ROS 2 Humble 感知与导航栈**：集成差速里程计、激光雷达几何、Nav2/EKF 自主导航、RKNN NPU 缺陷检测推理与离线语音交互。
- **统一控制台与低延迟媒体**：Caddy 统一提供 HTTPS（`:8443`）/ HTTP（`:8080`）入口；Rust Axum（`Web-Next`）承载管理控制台，FastAPI（`Gateway`）承载巡检抓拍与归档，MediaMTX 提供 RTSP/WebRTC 视频流。
- **现场首次配网与独立 OTA**：原生 Android 伴生应用（Kotlin + Jetpack Compose）支持 BLE GATT 分片配网与手机中转 OTA；独立 OTA Agent 支持安全门控、STM32 ISP 刷写与原子回滚。
- **双车型分支并行**：同一套硬件抽象分别支持四轮差速整机与麦克纳姆轮底盘，分支独立维护、互不干扰。

## 二、实车照片（V1 / V2 · 四电机差速轮）

### V2 实车（四电机差速轮）

V2 整机（车身丝印 `IIR-1`）为**四电机差速轮**底盘：4 路独立电机差速转向、顶部单线激光雷达、白色罩体。出厂铭牌已做马赛克打码处理。

| 前（车头方向） | 顶视 | 后（车尾方向） |
|---|---|---|
| <img src="docs/images/iir-v2-diff-front.jpg" width="300" alt="V2 四电机差速巡检整机 正面俯拍"> | <img src="docs/images/iir-v2-diff-top.jpg" width="300" alt="V2 四电机差速巡检整机 正顶视图"> | <img src="docs/images/iir-v2-diff-rear.jpg" width="300" alt="V2 四电机差速巡检整机 尾部视角"> |

### V1 实车（四电机差速轮样机）

V1 为裸架样机：铝型材框架 + 四轮差速，顶部圆柱激光雷达与天线，侧面多孔散热板，电池、驱动板与走线外露（照片水印已打码）。

| 左侧 | 右侧 | 正前 |
|---|---|---|
| <img src="docs/images/iir-v1-diff-left.jpg" width="300" alt="V1 四电机差速样机 左侧"> | <img src="docs/images/iir-v1-diff-right.jpg" width="300" alt="V1 四电机差速样机 右侧"> | <img src="docs/images/iir-v1-diff-front.jpg" width="300" alt="V1 四电机差速样机 正前"> |

> 原始分辨率照片与入库规范见 [docs/hardware/README.md](docs/hardware/README.md)。

## 三、项目全景导图与分支代码图谱

![XZCIT-IIR 项目全景导图与 5 分支拓扑](docs/project-mindmap.svg)

### 差速分支代码图谱（`feat/differential` & `dev/differential`）

![四电机差速分支代码图谱](docs/codemap-differential.svg)

### 麦克纳姆轮分支代码图谱（`feat/mecanum` & `dev/mecanum`）

![麦克纳姆轮分支代码图谱](docs/codemap-mecanum.svg)

### 整机分层架构（原图谱）

![XZCIT-IIR 全景代码图谱](docs/architecture.svg)

> 交互缩放与导出 PNG / PDF：[docs/architecture.html](docs/architecture.html) · 底盘固件分层说明：[docs/architecture.md](docs/architecture.md)

## 四、底盘形态与分支导航

`main` 分支作为仓库门面，仅保留项目总览、全景图谱、硬件引脚表与许可协议，不含业务源码与构建文件。各车型完整源码与操作教程请切换至对应分支：

| 底盘形态 | 正式分支 | 开发分支 | 技术栈与定位 |
|---|---|---|---|
| **四轮差速巡检整机** | [`feat/differential`](https://github.com/zhanglove2003/XZCIT-IIR/tree/feat/differential) | [`dev/differential`](https://github.com/zhanglove2003/XZCIT-IIR/tree/dev/differential) | STM32F407（CMake + 宿主单测）+ OrangePi 5 Pro（ROS 2 Humble · RKNN · Web-Next · Gateway · OTA · BLE）+ Android |
| **麦克纳姆轮底盘** | [`feat/mecanum`](https://github.com/zhanglove2003/XZCIT-IIR/tree/feat/mecanum) | [`dev/mecanum`](https://github.com/zhanglove2003/XZCIT-IIR/tree/dev/mecanum) | STM32F407 全向平移 + 原地旋转独立固件（Makefile + HAL/FreeRTOS） |

> 麦轮与差速的轮序、编码器映射与驱动配置不同，切换车型请直接切换分支，不要混用配置。

## 五、硬件摘要

完整引脚定义与禁用清单见 [knowledge/pinmap.md](knowledge/pinmap.md)。

| 项目 | 配置 |
|---|---|
| 实时主控 | STM32F407VET6（LQFP100，168 MHz，HSE 8 MHz，板卡 C50C-V1.0） |
| 定时器与驱动 | TIM8 四路 PWM 1 kHz（PWM + INA/INB 驱动板）；TIM2–TIM5 编码器模式 TI12 |
| 通信与外设 | UART 串口协议帧（上位机通信与 ISP 烧录）、I2C1（IMU）、ADC1_IN8（电池电压）、超声波 |
| 上位机算力板 | OrangePi 5 Pro（ARM64 Linux · RKNN NPU · ROS 2 Humble · BlueZ BLE · MediaMTX） |
| 时基分配 | HAL 使用 TIM6，FreeRTOS 使用 SysTick |

## 六、快速获取与构建

### 1. 四轮差速整机（`feat/differential`）

```bash
git clone -b feat/differential https://github.com/zhanglove2003/XZCIT-IIR.git
cd XZCIT-IIR

# 运行 STM32 纯 C 逻辑宿主机单测（无需开发板）
cmake --preset host-test && cmake --build --preset host-test && ctest --preset host-test

# 交叉编译 STM32 实车固件（需要 arm-none-eabi-gcc + Ninja）
cmake --preset stm32-diff-release && cmake --build --preset stm32-diff-release
```

完整的上位机（ROS 2 / Rust Web-Next / Python Gateway & OTA & BLE / Android）开发、测试与 OrangePi 5 Pro 部署教程见 `feat/differential` 分支内的 `docs/README.md` 与 `docs/guides/`。

### 2. 麦克纳姆轮底盘（`feat/mecanum`）

```bash
git clone -b feat/mecanum https://github.com/zhanglove2003/XZCIT-IIR.git
cd XZCIT-IIR
make -j8
# 产物：build/hal_f407_mecanum_4motor_src.{elf,hex,bin}
```

## 七、本分支结构与文档索引

| 路径 | 说明 |
|---|---|
| `README.md` | 项目门面介绍与分支入口 |
| [docs/project-mindmap.svg](docs/project-mindmap.svg) | 项目全景导图与 5 分支拓扑 |
| [docs/codemap-differential.svg](docs/codemap-differential.svg) | 四电机差速分支（`feat/differential` & `dev/differential`）代码图谱 |
| [docs/codemap-mecanum.svg](docs/codemap-mecanum.svg) | 麦克纳姆轮分支（`feat/mecanum` & `dev/mecanum`）代码图谱 |
| `docs/images/iir-v2-diff-front.jpg` · `docs/images/iir-v2-diff-top.jpg` · `docs/images/iir-v2-diff-rear.jpg` | V2 四电机差速实车照片（铭牌已打码） |
| `docs/images/iir-v1-diff-left.jpg` · `docs/images/iir-v1-diff-right.jpg` · `docs/images/iir-v1-diff-front.jpg` | V1 四电机差速样机照片（水印已打码） |
| [docs/hardware/README.md](docs/hardware/README.md) | 实车硬件要点与照片入库规范 |
| [docs/architecture.svg](docs/architecture.svg) · [docs/architecture.html](docs/architecture.html) | 整机 5 层全景代码图谱（静态 SVG 与交互导出页） |
| [docs/architecture.md](docs/architecture.md) | STM32 固件分层与任务模型 |
| [docs/workflow.md](docs/workflow.md) | 分支模型与 CI 协作规则 |
| [docs/roadmap.md](docs/roadmap.md) | 项目路线图 |
| [knowledge/pinmap.md](knowledge/pinmap.md) | STM32F407 引脚对照表与禁用清单 |
| [LICENSE](LICENSE) · [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) | MIT 开源许可与第三方组件声明 |
