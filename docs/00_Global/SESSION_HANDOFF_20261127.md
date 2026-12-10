# Session Handoff 2026-11-27 / 2026-11-27 会话交接

## Device Access / 设备访问

- Target / 目标机: Orange Pi 5 Pro (`orangepi5pro`), `192.168.1.106`, `aarch64`.
- SSH user / SSH 用户: `orangepi`.
- SSH key / SSH 密钥: `/home/snow/.ssh/keys/orangepi.pem` (RSA; load with Paramiko `RSAKey`).
- sudo: the user-provided credential is kept only in the local private memory store; never commit the secret to this repository or paste it into logs. / sudo 凭据仅保存在本机私有记忆，禁止写入仓库或日志。
- The obsolete address `192.168.31.148` in older documents is no longer reachable. / 旧文档中的 `192.168.31.148` 已不可达。
- The local OpenSSH client cannot start because uid 1000 has no passwd entry; use Paramiko over the RSA key. / 本机 OpenSSH 因 uid 1000 无 passwd 条目无法启动，改用 Paramiko + RSA 密钥。
- OTA HTTP endpoints listen on `127.0.0.1:8090` only; invoke them over SSH. / OTA HTTP 仅监听回环地址，需经 SSH 在目标机本地调用。

## Firmware 1.0.5 Fixes / 1.0.5 固件修复

1. `Drivers/BSP/can_auto_dock/bsp_can_dock.c`
   - `motion_revoked` only latches while auto-dock is active (`allow_recharge` or a valid permission).
   - A plain remote-control session is not latched by CAN 0x182 silence or stale IR targets.
   - An active dock session still performs an immediate safety stop on permission expiry, IR target jump, or CAN status loss.
   - Explicit STOP / `SET_AUTO_DOCK(false)` clears the latch.
   - The global state machine (`ApplyStatusFrame`, `ApplyStatusTimeout`, `GetState`, `GlobalOutputCurrent`) is host-testable without HAL.
2. `Drivers/BSP/motor/bsp_motor.c`
   - `BSP_Motor_ReadCcr()` now returns wheel order A=CCR4, B=CCR3, C=CCR2, D=CCR1, matching the write mapping.
3. Observability / 可观测性
   - `charging_state` bit4 carries the latched `motion_revoked` flag without changing the 11-byte ext frame layout.
   - `c50c_uart3` source adds `motion_revoked` parsing and a `chassis_dock` diagnostic field.
   - The live `/opt/iir/current` host release still runs the older parser; the new field becomes visible after a host-code deployment. / 生产 `/opt/iir/current` 仍运行旧解析，需主机代码部署后才会显示新字段。

## Offline Verification / 离线验收

- Encoding/line ending gate: `python3 scripts/check_encoding.py` PASSED (527 files).
- Whitespace gate: `git diff --check` exit 0.
- Host C tests: `ctest --preset host-test --output-on-failure` 7/7 passed.
- New C coverage: dock revoke recovery, plain-mode CAN silence, and real `bsp_motor.c` CCR readback order under a minimal HAL mock.
- Affected Python tests: 18 passed (`test_protocol_v3_ext.py`, `test_wp3_dock_safety.py`, `test_wp3_uplink_stream.py`).
- Build: clean `build/stm32-diff-release` configured with `-DIIR_FW_VERSION=1.0.5`.
- Version header: `IIR_FW_VERSION_MAJOR=1`, `MINOR=0`, `PATCH=5`.
- `arm-none-eabi-size`: text 41428, data 100, bss 38728, dec 80256.
- Firmware bin SHA256: `0e069b9804976cdf8b85c4ec96c373d8a086f2512e2cc4bc5c05c254f6748c04`.
- OTA package: `/tmp/iir_fw_1.0.5_ota.tar.gz`.
- OTA package SHA256: `52279e8ef07446ecea39eb305d8817c94bde63e5c009f8984b2890b82b5b92fd`.

## Live OTA Evidence / 实机 OTA 证据

- Package upload: `package_id=acac556788c14f9d`, release `1.0.5`.
- Apply: `scope=firmware`, job `c4094fb5d7fd`, status `SUCCESS`.
- Flasher result: `stm32flash verified and reset (soft ISP)`.
- Before upgrade, Gateway reported `fw_version=1.0.4`; after upgrade it reported `1.0.5`.
- `/api/ota/status` top-level `versions.firmware` was updated from stale `1.0.3` to `1.0.5` via `IIR_OTA_FW_VERSION` in `~/.config/iir/wp5.env`; backup: `~/.config/iir/wp5.env.bak-fw105-20261127`.
- `health.sh`: exit 0, all six core units active.
- `/diagnostics` chassis status: `stop_flag=32` (host stopped), `pwm_ch1..4=0`.
- `/chassis/version` JSON: `version=1.0.5`, major/minor/patch `1/0/5`.
- At OTA verification time `IIR_CHASSIS_MAX_LINEAR_MPS` was `0.4`; motion was deferred to Stage 3 after explicit lift confirmation.
- Stage 3 later used a temporary `1.5` bridge limit and restored `0.4` at cleanup.
- **2026-11-27 authoritative follow-up**: the user set `IIR_CHASSIS_MAX_LINEAR_MPS=1.0` (1.0 m/s); `AI_EXECUTION_PLAN.md` §2.3 now records 1.0 as the normal bridge cap and 1.3 m/s as the firmware/Tender hard cap. The old 0.4 cleanup value is superseded. Live `wp5.env` was updated to 1.0 and `iir-chassis.service` restarted; see §2.3 of the authoritative plan.

## Stage 3 Bench Motion Results / 阶段 3 台架轮转结果

Vehicle was confirmed lifted at least 3 cm by the user before the first speed command. / 首条速度指令前已由用户确认整车架空离地至少 3 cm。

| Command / 指令 | Peak body vx / 峰值车体 vx | Peak wheel encoders A/B/C/D (mm/s) | Peak PWM A/B/C/D (counts) | Notes |
| --- | ---: | --- | --- | --- |
| 0.05 m/s | 60 mm/s | 51 / 75 / 62 / 50 | 683 / 690 / 662 / 682 | Four wheels non-zero; low-speed feedforward active. |
| 0.4 m/s | 397 mm/s | 396 / 397 / 395 / 399 | 2921 / 2985 / 2810 / 2862 | Used for the 500 ms link-loss test. |
| 0.8 m/s | 799 mm/s | 799 / 798 / 794 / 804 | 5637 / 5611 / 5429 / 5335 | 20 Hz max PWM delta ≈1634 counts, below 3500/50 ms. |
| 1.3 m/s | 1303 mm/s | 1303 / 1308 / 1299 / 1303 | 8876 / 8847 / 8617 / 8539 | Guard unlatched; steady `vx≈1297 mm/s`. |
| 1.5 m/s target | 1302 mm/s | 1302 / 1296 / 1306 / 1306 | 8846 / 8892 / 8555 / 8504 | Firmware `max_linear_speed_mps=1.3` hard clamp; +2 mm/s is telemetry quantization. |

- PWM peak was ≈8900 counts, below `IIR_MOTOR_MAX_PWM=16000`; the 16000 ceiling and 700 count/10 ms slew are covered by `test_control`.
- Max observed 20 Hz slew ≈232 counts per 10 ms, below the configured 700 count/10 ms limit.
- The wheel encoder order matched the intended A/B/C/D mapping at every plateau; the 1.0.5 CCR readback remap is effective.

### 500 ms Link-Loss / 500 ms 断链刹停

- At 0.4 m/s, the serial node child was `SIGKILL`ed at `t_kill=121299.594804`.
- Last non-zero raw status frame: `dt=0.482 s`, PWM `2954/2999/2828/2860`, `stop_flag=0`.
- First all-zero raw status frame: `dt=0.532 s`, PWM `0/0/0/0`, `stop_flag=36` (UART timeout + host stop).
- Status frames are 20 Hz (50 ms); the actual transition is bounded between 0.482 s and 0.532 s. The strict first-zero sample is 0.532 s, i.e. 32 ms above 500 ms; the firmware watchdog threshold itself is `IIR_PROTO_DEFAULT_WATCHDOG_MS=500`. Acceptance must decide whether the 20 Hz telemetry quantization is included. / 状态帧为 20 Hz（50 ms）；实际关断被限制在 0.482~0.532 s 之间。严格按首帧全零采样为 0.532 s，比 500 ms 多 32 ms；固件看门狗阈值为 500 ms。验收需确认是否计入 20 Hz 遥测量化。

### Webpage Global Stop / 网页全局停止

- A 1.5 m/s target was ramped from a 0.3 m/s warm-up until `vx=1259 mm/s`, PWM `8656/8653/8411/8332`, guard `latched=false`.
- `motion_stop` was sent through the real WebSocket page path; the license heartbeat was stopped first.
- First all-zero PWM sample after the stop: **63.6 ms**, `stop_flag=32`, guard `latched=true/global_stop`.
- All subsequent 2.5 s samples remained PWM zero; the four wheels coasted down (`vx=0` at 2.49 s).
- The 1.5 no-stop run reached a platform of `1302 mm/s`, confirming the firmware 1.3 m/s clamp.

## Cleanup State / 收尾状态

- Stage-3 cleanup restored `IIR_CHASSIS_MAX_LINEAR_MPS=0.4` in `~/.config/iir/wp5.env` (backup: `wp5.env.bak-stage3-20261127`).
- **Later authoritative change (2026-11-27)**: `IIR_CHASSIS_MAX_LINEAR_MPS=1.0` was applied to the live `wp5.env` (backup: `wp5.env.bak-speed1-20261127`), and `iir-chassis.service` was restarted; `drive_max_linear_mps=1.0`.
- `health.sh` exit 0; `iir-chassis`, `iir-nav`, `iir-gateway`, `iir-web`, `iir-web-bridge`, `iir-https` active.
- `/diagnostics` chassis: `pwm_ch1..4=0`, `vx_mm_s=0`, encoder fields 0, `stop_flag=32`.
- `/chassis/version`: `1.0.5`.
- Temporary ultrasonic relay stopped; no background test process remains.
- The SSH link to `192.168.1.106` was briefly unreachable at the end of Stage 3; it was restored for the 1.0 m/s authoritative update. The 1.0 health/PWM values above were captured after the `iir-chassis.service` restart with `IIR_CHASSIS_MAX_LINEAR_MPS=1.0`. / SSH 链路在阶段 3 末尾短暂不可达，随后恢复并完成 1.0 m/s 权威更新；上面的 health/PWM 值是 1.0 重启后采集的。

## Known Issues / 已知问题

1. **Fusion ultrasonic QoS mismatch**: the fusion node uses a default reliable subscription for `/ultrasonic_front`, while `c50c_uart3` publishes with sensor/best-effort QoS. The gate was stale for 3342 s and `drive_safety` denied motion with `ultrasonic_invalid`. A temporary reliable relay of the real `/diagnostics` distance plus `/ultrasonic_rearm` restored `allowed=true` for the bench test; the relay was stopped at cleanup. Production needs a QoS fix (subscribe with `qos_profile_sensor_data` or publish reliably). / 融合节点对 `/ultrasonic_front` 使用默认可靠订阅，底盘使用 best-effort，导致超声波门陈旧 3342 s 并拒绝运动。台架用真实距离做可靠中继并 rearm 才恢复；中继已停止，生产需修 QoS。
2. **Gateway OTA state 503 after host restart**: `/internal/ota/state` depends on `/charging/status` (`require_charging_status=true`); the publisher count became 0 after the host Web-Next/nav restart, so the endpoint returned 503. `health.sh` remains green; `fw_version` is still visible directly on `/chassis/version` as 1.0.5. / 主机重启后 `/charging/status` 无发布者，Gateway OTA 状态接口 503；health 仍绿，`fw_version` 可直接从 `/chassis/version` 读到 1.0.5。
3. **Live `c50c_uart3` parser not deployed**: the `motion_revoked` bit4 and diagnostic field are in the repository only; `/opt/iir/current` still runs the older parser. Firmware bit4 is backward-compatible. / 上位机 `motion_revoked` 解析仅在仓库，生产 `/opt/iir/current` 仍为旧解析；固件 bit4 向后兼容。