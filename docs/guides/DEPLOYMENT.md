# 实车部署与运维教程（OrangePi 5 Pro）

本教程面向需要将 `XZCIT-IIR` 部署到 OrangePi 5 Pro 巡检机器人、维护现场配置或进行日常排障的同学。

## 1. 三种部署方式怎么选

| 场景 | 推荐入口 | 说明 |
|---|---|---|
| **单台板卡本机直接安装** | `deploy/install.sh` | 在 OrangePi 5 Pro 本机执行，安装 systemd 单元、Caddy、MediaMTX 与 Python/ROS 运行依赖 |
| **新机装机 / 离线 U 盘引导** | `deploy/bootstrap-github.sh` / `deploy/export-usb-bundle.sh` + `deploy/provision-robot.sh` | 通过 GitHub Release（按 `SHA256SUMS` 校验）或离线 USB 包一键初始化机器人与 `wp5.env` |
| **多台车队离线批量部署** | `deploy/fleet_mcp/`（见 [`deploy/fleet_mcp/README.md`](../../deploy/fleet_mcp/README.md)） | 部署机离线交叉编译 ARM64 Web-Next 并打包 Rockchip GStreamer 运行库，经 SSH 检查与部署指定小车 |

> 日常版本升级优先使用 OTA 通道：用 `scripts/build_ota_package.py` 构建带 `manifest.json` 的升级包，通过 Web 控制台、Android 手机中转或 `scripts/fleet_ota.py` 推送升级。

---

## 2. systemd 服务编排与故障域

所有上位机服务由 `deploy/systemd/iir.target` 编排，并按**故障域**明确划分：

- **核心服务（`Requires=`，纳入整机健康与回滚门控）**：
  - `iir-nav.service`（Nav2 / EKF 导航）
  - `iir-gateway.service`（巡检 Gateway `:8089`）
  - `iir-web.service`（Rust Web-Next `:8088`）
  - `iir-web-bridge.service`（`ros_bridge_shim.py`）
  - `iir-https.service`（Caddy `:8443` / `:8080`）
- **外设与增强服务（`Wants=`，故障不触发整机误回滚）**：
  - `iir-chassis.service`（底盘串口桥 `c50c_uart3`——使用 `Wants=` 使 OTA 刷写 STM32 时可安全停掉串口桥而不级联拉停 Gateway/HTTPS）
  - 视觉与媒体：`iir-vision-rknn.service`、`iir-camera.service`、`iir-camera-bridge.service`、`iir-mediamtx.service`
  - 语音与音频：`iir-pulse.service`、`iir-audio.service`、`iir-mic.service`、`iir-interaction-ros.service`、`iir-asr.service`、`iir-aec.service`、`iir-aec-watch.service`
  - 配网：`iir-ble-prov.service`（`Master/BLE`）
- **独立故障域（不挂入 `iir.target`）**：
  - `iir-ota-agent.service`（OTA Agent `:8090`），即使整机核心服务异常仍可保持在线完成救砖或回滚。

常用服务管理命令：

```bash
# 查看整体与核心服务状态
systemctl status iir.target
systemctl list-dependencies iir.target

# 查看单个服务实时日志（例如底盘桥或 Web-Next）
journalctl -u iir-chassis.service -f
journalctl -u iir-web.service -n 100 --no-pager

# 重启整套业务栈（不会重启独立 OTA Agent）
sudo systemctl restart iir.target
```

---

## 3. 端口与访问边界

完整路由表以 [`deploy/PORT_MAP.md`](../../deploy/PORT_MAP.md) 为准，核心速记如下：

- **对外访问统一走 Caddy**：HTTPS 默认 `:8443`，HTTP 默认 `:8080`（`IIR_FORCE_HTTPS=1` 时自动跳转 HTTPS）。
- **后端服务全部仅监听 `127.0.0.1`**：Web-Next（`:8088`）、Gateway（`:8089`）、OTA（`:8090`）、语音守护（`:8095`）、MediaMTX WebRTC（`:8889`）禁止浏览器跨端口直连。
- **局域网直连端口**：仅 MediaMTX RTSP（`:8554`）允许相机流免密读取。
- **麦克风限制**：浏览器安全策略要求**非 `localhost` 必须通过 HTTPS** 才能采集电脑麦克风，使用语音对讲时请务必访问 `:8443`。

---

## 4. 现场配置（`wp5.env`）与设备别名

1. **变量模板与清单**：装机模板在 `deploy/wp5.env.example`，所有受支持变量见 [`deploy/ENV_SCHEMA.md`](../../deploy/ENV_SCHEMA.md)。
2. **现场级配置守护**：OTA 覆盖配置或新机装机后，运行 `ensure-site-env.sh` 恢复关键现场变量（如多车 DDS 隔离 `ROS_LOCALHOST_ONLY=1`、相机别名 `IIR_CAMERA_DEVICE=/dev/iir_camera`）：

```bash
# 只读验收，不修改文件、不回显令牌
bash deploy/ensure-site-env.sh --check

# 仅补齐缺失的现场变量，不覆盖已有值
sudo bash deploy/ensure-site-env.sh
```

3. **硬件固定设备名**：底盘串口与相机分别通过 udev 规则（`deploy/generate-udev.py`）绑定为 `/dev/iir_chassis` 与 `/dev/iir_camera`，避免重启后 `/dev/ttyUSB*` 或 `/dev/video*` 编号漂移。

---

## 5. 上机自检与常见排障

### 快速自检命令

```bash
# 1. 一键健康检查与开机自检
bash deploy/health.sh
bash deploy/boot-selfcheck.sh

# 2. 检查串口与相机固定设备节点是否存在
ls -l /dev/iir_chassis /dev/iir_camera

# 3. 检查 OTA Agent 与 Gateway 内部遥测快照（仅本机回环）
curl -s http://127.0.0.1:8089/internal/ota/state
```

### 常见问题速查

| 现象 | 排查方向 |
|---|---|
| 浏览器打不开麦克风或语音对讲失效 | 确认访问的是 `https://<板卡IP>:8443` 而非 `http://...:8080`，并检查 `iir-audio` / `iir-mic` / `iir-pulse` 日志 |
| 遥控有心跳但车不动 | 先查 Web 控制台与 `c50c_uart3` 日志确认是否触发 MCU 侧 SOS / ESTOP / 欠压锁存，再检查 `/dev/iir_chassis` 连接 |
| 多台车在同一局域网互相串话题 | 运行 `deploy/ensure-site-env.sh --check` 确认 `ROS_LOCALHOST_ONLY=1` 已生效 |
| OTA 拒绝刷写 STM32 | 检查 `/internal/ota/state` 是否满足 `interlocks.py` 条件（静止、电量、状态时效），并确认 `iir-chassis` 可正常释放串口 |
| 现场无 Wi-Fi 无法找到板卡 IP | 使用 Android App 通过 BLE 配网通道连接 `iir-ble-prov.service`，扫描并配置现场 Wi-Fi 后读取返回的 IPv4 |
