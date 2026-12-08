# 环境变量权威清单（ENV_SCHEMA）

> 本文档是 IIS/XZCIT-IIR 整机部署的**唯一环境变量权威索引（SSOT）**。
> 所有服务通过 `deploy/systemd/*.service` 的 `EnvironmentFile=%h/.config/iir/wp5.env`
> 或 `Environment=` 行获取配置；本文件仅作索引与说明，**不改变任何服务实际的配置
> 解析行为**（真源仍是各服务 `settings.py::from_env` 与 `deploy/wp5.env.example`）。
>
> Env var authority index for the IIS/XZCIT-IIR deployment. This file is an index
> only; it does NOT change how any service parses configuration.

## 命名约定（现役 vs 遗留）

- **现役 `IIR_*`**：当前推荐使用的变量前缀。
- **遗留 `OPI_*`**：Gateway 与 Web-Next 仍沿用的历史前缀（保留以兼容既有部署脚本与
  板端 `wp5.env`，短期不重命名）。`OPI_GATEWAY_*` 由 `Master/Gateway` 消费，
  巡检桥读取 `OPI_GATEWAY_URL`。`OPI_WEB_*`/`OPI_BRIDGE_TOKEN` 由 `Master/Web-Next`
  消费，OTA 也读取 `OPI_WEB_PASSWORD_SHA256`。
- **兼容回退**：Gateway、OTA、BLE 和 Web-Next 先读取 `IIR_ADMIN_TOKEN`。去掉两端空白后为空时，
  回退读取旧名 `IIR_OTA_ADMIN_TOKEN`。三个 Python 服务共用 `Master/iir_common/auth.py`。

## 字段说明

`变量名 | 所属服务 | 默认值 | 是否必填 | 旧名兼容`

“默认值”取源码实测值（`settings.py::from_env` / systemd `Environment=` / `wp5.env.example`）；
“无（必填）”表示源码无默认、缺失即报错或功能不可用。

---

## 1. 部署启动器（run-*.sh / install.sh / systemd）

| 变量名 | 所属服务 | 默认值 | 是否必填 | 旧名兼容 |
| --- | --- | --- | --- | --- |
| `IIR_DEPLOY_DIR` | 全部 run-*.sh / install.sh | 无（必填） | 是 | 无 |
| `IIR_PYTHON` | run-gateway.sh / run-ota-agent.sh / install*.sh | 无（必填） | 是 | 无 |
| `IIR_ROS_SETUP` | run-gateway.sh / install.sh | 无（必填） | 是 | 无 |
| `IIR_ROS_WS_SETUP` | run-gateway.sh | 无（必填） | 是 | 无 |
| `IIR_MEDIAMTX_BIN` | install.sh | 无（必填） | 是 | 无 |
| `IIR_MEDIAMTX_CONFIG` | mediamtx | `$CONFIG_DIR/mediamtx.json` | 否 | 无 |
| `IIR_KWS_KEYWORDS` | install.sh（install-keywords.sh） | 无（必填） | 是 | 无 |
| `IIR_WEB_BIN` | install.sh | 无（空时用预编译 web_next） | 否 | 无 |
| `IIR_WEB_BRIDGE` | run-bridge.sh | 空（空=不启用 ROS Web 桥接，单元正常退出） | 否 | 无 |
| `IIR_OTA_ROOT` | install.sh / `Master/OTA` | `/opt/iir` | 否 | 无 |
| `IIR_STRICT_FRESH_INSTALL` | install.sh | `0` | 否 | 无 |
| `IIR_CADDY_BIN` | iir-https 相关 | 无 | 否 | 无 |
| `IIR_LAN_DOMAIN` / `IIR_TLS_CERT` / `IIR_TLS_KEY` | iir-https | 无 | 否 | 无 |
| `PULSE_SERVER` | Web-Next speaker / 音频 | 无（走默认运行时套接字） | 否 | 无 |

## 2. 管理员鉴权（跨服务统一）

| 变量名 | 所属服务 | 默认值 | 是否必填 | 旧名兼容 |
| --- | --- | --- | --- | --- |
| `IIR_ADMIN_TOKEN` | Web-Next / Gateway / OTA / BLE | 空 | Gateway 抓拍写入与 BLE 配网需配置现役或旧名令牌，Web-Next 与 OTA 也接受已配置的 Web 口令 | 回退 `IIR_OTA_ADMIN_TOKEN` |
| `IIR_OTA_ADMIN_TOKEN` | Web-Next / Gateway / OTA / BLE（回退源） | 空 | 否（旧名） | 旧名，被 `IIR_ADMIN_TOKEN` 覆盖 |
| `OPI_WEB_PASSWORD_SHA256` | Web-Next / OTA | 空 | Web-Next 用户名和口令登录需要此项，Bearer 鉴权可以使用管理员令牌 | 遗留 `OPI_` 前缀 |
| `OPI_BRIDGE_TOKEN` | Web-Next（`/bridge` 端点） | 空（空=全部 401 fail-closed） | ros 模式必填 | 遗留 `OPI_` 前缀 |

## 3. Web-Next（Rust，:8088）

| 变量名 | 所属服务 | 默认值 | 是否必填 | 旧名兼容 |
| --- | --- | --- | --- | --- |
| `OPI_WEB_PORT` | Web-Next | `8088` | 否 | 遗留 `OPI_` 前缀 |
| `OPI_WEB_FAKE` | Web-Next | 未设置（`1`=fake 模式） | 否 | 遗留 `OPI_` 前缀 |
| `OPI_BOOT_MARKER` | Web-Next | 无 | 否 | 遗留 `OPI_` 前缀 |
| `OPI_BRIDGE_SERVER` | ROS Web Bridge Shim（`--server` 默认值） | `http://127.0.0.1:8088` | 否 | 遗留 `OPI_` 前缀 |
| `IIR_PREFS_FILE` | Web-Next 写入，相机桥和 BLE 读取 | `/opt/iir/shared/state/robot_prefs.json` | 否 | 无 |
| `OPI_GATEWAY_URL` | ROS Web Bridge 巡检抓拍客户端 | `http://127.0.0.1:8089` | 否 | 遗留 |
| `IIR_OTA_PROXY_ADDR` | Web-Next（自检 `POST /api/self-test` 的 OTA 可达性探测） | `127.0.0.1:8090` | 否 | 无 |
| `IIR_NMCLI_BIN` | Web-Next（网络设置 `nmcli` 调用） | `nmcli` | 否 | 无 |
| `IIR_ENV_FILE` | Web-Next（`PUT /api/settings/web` 写 Caddy 环境行） | `$HOME/.config/iir/wp5.env` | 否 | 无 |
| `IIR_WEB_PORT` | Caddy（对外服务端口） | `8443` | 否 | 无 |
| `IIR_FORCE_HTTPS` | Caddy（对外协议 `1`=HTTPS / `0`=HTTP） | `1` | 否 | 无 |
| `IIR_WEB_ORIGIN` | Web-Next（interaction/WP5） | 无（必填，否则 WP5 初始化失败） | 是（启用互动时） | 无 |
| `IIR_INTERACTION_TOKEN` | Web-Next（interaction/WP5） | 无 | 是（启用互动时） | 无 |
| `IIR_MEDIA_AUTH_SECRET` | Web-Next / 媒体 | 无 | 是（媒体鉴权时） | 无 |
| `IIR_AUDIO_SINK` | Web-Next speaker | 无（走默认 sink） | 否 | 无 |
| `RUST_LOG` | Web-Next 结构化日志 | `info` | 否 | 新增（Wave 3） |
| `DOCK_POSE_FILE` | Web-Next（回充位姿） | 无（回退内置位姿） | 否 | 无 |

## 4. Gateway（Python，:8089）

> 前缀为遗留 `OPI_GATEWAY_*`（保留兼容），管理员令牌走现役 `IIR_ADMIN_TOKEN`。

| 变量名 | 所属服务 | 默认值 | 是否必填 | 旧名兼容 |
| --- | --- | --- | --- | --- |
| `OPI_GATEWAY_BACKEND` | Gateway | `auto`（systemd 设 `ros`） | 否 | 遗留 |
| `OPI_GATEWAY_HOST` | Gateway | `0.0.0.0`（systemd 设 `127.0.0.1`） | 否 | 遗留 |
| `OPI_GATEWAY_PORT` | Gateway | `8089` | 否 | 遗留 |
| `OPI_GATEWAY_MEDIA_DIR` | Gateway | `~/.cache/iir/captures` | 否 | 遗留 |
| `OPI_GATEWAY_HISTORY_FILE` | Gateway | `<media_dir>/history.jsonl` | 否 | 遗留 |
| `OPI_GATEWAY_ALLOW_ORIGINS` | Gateway | `*` | 否 | 遗留 |
| `OPI_GATEWAY_REQUIRE_CHARGING_STATUS` | Gateway | `true`（fail-closed，仅 false/0/no 关闭） | 否 | 遗留 |
| `OPI_GATEWAY_CAPTURE_SERVICE` | Gateway | `/inspection/capture` | 否 | 遗留 |
| `OPI_GATEWAY_CAPTURE_TIMEOUT_S` | Gateway | `8.0` | 否 | 遗留 |
| `OPI_GATEWAY_MAX_HISTORY` | Gateway | `500` | 否 | 遗留 |

## 5. OTA Agent（Python，:8090，独立运行）

| 变量名 | 所属服务 | 默认值 | 是否必填 | 旧名兼容 |
| --- | --- | --- | --- | --- |
| `IIR_OTA_HOST` | OTA | `127.0.0.1`（unit 显式设） | 否 | 无 |
| `IIR_OTA_PORT` | OTA | `8090` | 否 | 无 |
| `IIR_OTA_PACKAGE_DIR` | OTA | `/var/lib/iir-ota/packages` | 否 | 无 |
| `IIR_OTA_WORK_DIR` | OTA | `/var/lib/iir-ota/work` | 否 | 无 |
| `IIR_OTA_FW_VERSION` / `IIR_OTA_MASTER_VERSION` / `IIR_OTA_MODEL_VERSION` | OTA | `0.0.0` | 否 | 无 |
| `IIR_OTA_TARGET_MCU` | OTA | `STM32F407VET6` | 否 | 无 |
| `IIR_OTA_CHASSIS_TYPE` | OTA | `DIFF` | 否 | 无 |
| `IIR_OTA_HOST_ARCH` | OTA | `aarch64` | 否 | 无 |
| `IIR_OTA_TELEMETRY_URL` | OTA | `http://127.0.0.1:8089/internal/ota/state` | 否 | 无 |
| `IIR_OTA_ROOT` | OTA | `/opt/iir` | 否 | 无 |
| `IIR_OTA_CHASSIS_DEVICE` | OTA | `/dev/iir_chassis` | 否 | 无 |
| `IIR_OTA_CHASSIS_SERVICE` | OTA | `iir-chassis.service` | 否 | 无 |
| `IIR_OTA_CHASSIS_SCOPE` | OTA | `user`（仅 system/user） | 否 | 无 |
| `IIR_OTA_HOST_RESTART_UNIT` | OTA | `iir.target` | 否 | 无 |
| `STM32FLASH_DEVICE` | OTA（stm32flash 烧录口） | `IIR_OTA_CHASSIS_DEVICE`（`/dev/iir_chassis`） | 否 | 无 |
| `STM32FLASH_INIT_SEQ` | OTA | `rts,-dtr,dtr,,` | 否 | 无 |
| `STM32FLASH_EXIT_SEQ` | OTA | 空 | 否 | 无 |

## 6. 视觉 / 底盘 / 导航 / 音频-ASR 子系统

| 变量名 | 所属服务 | 默认值 | 是否必填 | 旧名兼容 |
| --- | --- | --- | --- | --- |
| `IIR_RKNN_MODEL` | iir-vision-rknn | `/opt/iir/models/current/defect.rknn` | 否 | 无 |
| `IIR_RKNN_LABELS` | iir-vision-rknn | `/opt/iir/models/current/labels.txt` | 否 | 无 |
| `IIR_CAPTURE_DIR` | 相机/抓拍 | 无 | 否 | 无 |
| `IIR_CAMERA_UPSTREAM` | 相机桥 | 无 | 否 | 无 |
| `IIR_CHASSIS_DEVICE` | iir-chassis | `/dev/iir_chassis` | 否 | 无 |
| `IIR_CHASSIS_PROTOCOL` | iir-chassis | `v3` | 否 | 无 |
| `IIR_CHASSIS_MAX_LINEAR_MPS` | iir-chassis | `1.0` | 否 | 无 |
| `IIR_NAV_ENABLE_CMD_VEL` | 导航 | `true` | 否 | 无 |
| `IIR_NAV_VISION_ENABLE` | 导航 | `false` | 否 | 无 |
| `IIR_ASR_SOURCE` | iir-asr | 无（板端样例见 wp5.env.example） | 是（ASR 启用时） | 无 |
| `IIR_AUDIO_SINK` / `IIR_AUDIO_PORT` | iir-audio | 板端样例见 wp5.env.example | 否 | 无 |
| `IIR_RTSP_BASE` / `IIR_MEDIAMTX_HTTP_BASE` | 媒体（mediamtx） | `rtsp://127.0.0.1:8554` / `http://127.0.0.1:8889` | 否 | 无 |
| `IIR_PIPER_MODEL` / `IIR_ASR_ENCODER` / `IIR_ASR_DECODER` / `IIR_ASR_JOINER` / `IIR_ASR_TOKENS` / `IIR_ASR_VAD_MODEL` / `IIR_ASR_RECORD_DIR` / `IIR_ASR_MIN_SILENCE_SECONDS` | iir-asr | 板端样例见 wp5.env.example（min_silence `0.4`） | 否 | 无 |
| `IIR_KWS_ENCODER` / `IIR_KWS_DECODER` / `IIR_KWS_JOINER` / `IIR_KWS_TOKENS` / `IIR_KWS_EXTRA_KEYWORDS` / `IIR_WAKE_WORD` | iir-asr | 板端样例见 wp5.env.example | 否 | 无 |
| `IIR_KWS_THREADS` / `IIR_KWS_MAX_ACTIVE_PATHS` / `IIR_KWS_SCORE` / `IIR_KWS_THRESHOLD` / `IIR_KWS_TRAILING_BLANKS` / `IIR_WAKE_WINDOW_SECONDS` | iir-asr | `2` / `8` / `1.0` / `0.25` / `1` / `6` | 否 | 无 |
| `IIR_AEC_CHECK_SECONDS` | iir-aec-watch | `15` | 否 | 无 |

## 7. BLE 配网守护（Python，用户级 `iir-ble-prov.service`，非核心）

> 由 `iir.target` 以 `Wants=` 拉起；蓝牙/BlueZ 异常只影响本单元，不触发整机回滚。

| 变量名 | 所属服务 | 默认值 | 是否必填 | 旧名兼容 |
| --- | --- | --- | --- | --- |
| `IIR_BLE_ADAPTER` | `Master/BLE` | `hci0` | 否 | 无 |
| `IIR_BLE_NMCLI_BIN` | `Master/BLE`（Wi-Fi 扫描/连接） | `nmcli` | 否 | 无 |
| `IIR_BLE_MAX_PAYLOAD` | `Master/BLE`（分片重组上限，字节） | `2048` | 否 | 无 |
| `IIR_BLE_PROTO_VER` | `Master/BLE` | `1` | 否 | 无 |
| `IIR_BLE_NAME_PREFIX` | `Master/BLE`（广播名前缀） | `XZCIT-IIR-` | 否 | 无 |
| `IIR_BLE_FW_VERSION` | `Master/BLE`（状态摘要） | 空（空=不上报） | 否 | 无 |
| `IIR_BLE_BAND` | `Master/BLE` | `bg` | 否 | 无 |
| `IIR_BLE_CONNECT_TIMEOUT` | `Master/BLE`（nmcli 连接超时，秒） | `30` | 否 | 无 |

## 8. 现场守护项（deploy/ensure-site-env.sh）

由 `deploy/ensure-site-env.sh` 幂等保障（缺失才追加、已有值一律不动、不回显令牌），
随 OTA 包分发；OTA 重写 `wp5.env` 后执行一遍即可恢复。脚本本身不重启服务，只打印提示。

| 变量名 | 所属服务 | 默认值 | 是否必填 | 旧名兼容 |
| --- | --- | --- | --- | --- |
| `ROS_LOCALHOST_ONLY` | 所有 ROS 2 节点（DDS 发现域） | 未设置（ROS 默认跨主机发现） | 多车同 LAN 必须（守护写入 `1`） | 无 |
| `IIR_CAMERA_DEVICE` | run-camera.sh → camera_node `device` 参数 | `run-camera.sh` 内置默认（历史 by-id） | 否（`auto` 在只有一台 USB 摄像头时自动选择；多台时需指定路径） | 无 |
| `IIR_CAMERA_WIDTH` / `IIR_CAMERA_HEIGHT` | run-camera.sh → camera_node 分辨率 | `640` / `480` | 否 | 无 |

---

## 9. 遗留工具与诊断变量

| 变量名 | 所属服务 | 默认值 | 是否必填 | 旧名兼容 |
| --- | --- | --- | --- | --- |
| `OPI_MILEAGE_FILE` | `opi_robot.chassis_status` 里程记录 | `~/.cache/opi-robot/trip` | 否 | 遗留 `OPI_` 前缀 |
| `OPI_TEST_ISOLATED` | ROS QoS 与诊断工具 | 未设置（以 `1` 显式声明隔离，同时要求非零 `ROS_DOMAIN_ID`） | 否 | 遗留 `OPI_` 前缀 |
| `WEB_NEXT_BIN` | `Master/Web-Next/tools/shim_e2e.py` | 未设置（回退到 `target/debug/web_next`，文件缺失时执行 `cargo build`） | 否 | 遗留 `WEB_` 前缀 |

## 维护规则

- 新增/重命名环境变量时，须同时更新：对应服务 `settings.py::from_env`、`deploy/wp5.env.example`、
  相关 `*.service`，以及本文件。
- 新变量使用 `IIR_*`。R5 从顶层登记表的「变量名」列读取现有的 `OPI_*` 与 `WEB_*` 兼容项。
  同一单元格登记多项时，分别用反引号包住变量名并以 `/` 分隔。
- 令牌类变量禁止写入任何网页静态资源或提交进仓库。
