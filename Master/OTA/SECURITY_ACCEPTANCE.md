# Offline OTA security acceptance
# OTA 安全离线验收

## Authentication and runtime
## 认证与运行时

- Set `IIR_ADMIN_TOKEN` (or fallback `IIR_OTA_ADMIN_TOKEN`) before starting the agent. An empty credential prevents startup.
- 启动代理前设置 `IIR_ADMIN_TOKEN`（或兼容回退 `IIR_OTA_ADMIN_TOKEN`）。空凭证阻止启动。
- Each HTTP request requires `Authorization: Bearer <token>`. Missing/invalid credentials return 401.
- 每次 HTTP 请求必须携带有效 Bearer 令牌；缺失或无效凭证返回 401。
- The administrator enters the credential once in the unified console login dialog (`sessionStorage` scoped per tab); authenticated HTTP polling replaces browser WebSocket progress.
- 管理员在统一控制台登录弹窗输入凭证（按标签页保存在 `sessionStorage`）；认证 HTTP 轮询替代浏览器 WebSocket 进度。
- Production uses real subprocess backends and the local Gateway endpoint. Mock implementations exist only under tests.
- 生产使用真实子进程后端与本机 Gateway 端点。模拟实现仅位于测试目录。

## Fail-closed contract
## 失败关闭契约

- All motion, navigation, patrol, docking, battery, charging and SOS fields must exist. Source age must be within 0–2 seconds. Invalid or unreachable state returns 503; unsafe state returns 409.
- 速度、导航、巡逻、回充、电量、充电和 SOS 字段必须完整。源数据年龄必须在 0–2 秒内。无效或不可达状态返回 503；危险状态返回 409。
- A false backend success never becomes upgrade success. A successful recovery remains ROLLED_BACK, not SUCCESS.
- 后端 success 为 false 时不能升级成功。恢复成功仅为 ROLLED_BACK，不是 SUCCESS。
- After verified flashing, start iir-chassis.service and wait at most 15 seconds for a new real version frame. Compare the firmware artifact version, not the release label or requested flash version. Timeout or mismatch yields FAILED_VERSION_VERIFY.
- 刷写校验后启动底盘服务，在 15 秒窗口内等待新的真实版本帧。比较固件产物版本，不比较发布标签或刷写请求值。超时或不匹配产生 FAILED_VERSION_VERIFY。

## Deployment gates and remaining hardware checks
## 部署门禁与剩余上机检查

- c50c_uart3 publishes real BatteryState percentage from the chassis status frame voltage using the configured `battery_empty_v`..`battery_full_v` span. Missing, invalid or older-than-2-seconds voltage publishes nothing; Gateway returns 503 and never substitutes a simulated value.
- c50c_uart3 依据底盘状态帧电压和配置的 `battery_empty_v`..`battery_full_v` 区间发布真实 BatteryState 百分比。电压缺失、非法或超过 2 秒未更新时不发布，Gateway 返回 503，绝不使用模拟值替代。
- nav_relay publishes a 1 Hz `/nav/heartbeat` with `IDLE/NAVIGATING/PATROLLING/DOCKING/CHARGING` and a Unix timestamp. Gateway renews idle liveness from it and blocks OTA on a busy state or a heartbeat older than two seconds.
- nav_relay 发布 1 Hz `/nav/heartbeat`，携带 `IDLE/NAVIGATING/PATROLLING/DOCKING/CHARGING` 与 Unix 时间戳。Gateway 据此续期空闲存活，忙碌态或心跳超过 2 秒时拦截 OTA。
- Host installation accepts only a `.tar.gz`, verifies SHA256, safely extracts to `releases/.staging-<ver>`, validates `deploy/health.sh`, atomically renames to `releases/<ver>` and switches `current`. Model installation accepts one `.rknn` or a `.tar.gz` with `defect.rknn` plus `labels.txt`, stages under `models/.staging-<ver>`, switches `models/current` and restarts the vision service with automatic symlink rollback. A failed first install removes the new `current` symlink because there is no previous release; services fail closed instead of running the failed artifact.
- 主机安装只接受 `.tar.gz`，校验 SHA256，安全解包到 `releases/.staging-<ver>`，校验 `deploy/health.sh`，原子重命名为 `releases/<ver>` 后切换 `current`。模型安装接受单个 `.rknn` 或含 `defect.rknn` 与 `labels.txt` 的 `.tar.gz`，落到 `models/.staging-<ver>`，切换 `models/current` 并重启视觉服务，失败自动回滚软链接。首次安装失败时删除新的 `current` 软链接（没有上一发布可回滚），服务失败关闭而不是继续运行失败产物。
- CI validates `deploy/Caddyfile` with `caddy:2-alpine`. Real HTTPS proxy curl acceptance remains an Orange Pi hardware-stage check. System service control, deployment, SSH, flashing and motion were not performed in this change.
- CI 使用 `caddy:2-alpine` 校验 `deploy/Caddyfile`。真实 HTTPS 代理的 curl 验收仍留待香橙派真机阶段。本轮没有执行系统服务控制、部署、SSH、烧录或运动。
