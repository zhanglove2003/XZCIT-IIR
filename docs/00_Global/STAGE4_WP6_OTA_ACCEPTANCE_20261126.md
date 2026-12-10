# Stage 4 / Order 2 (WP6) Real-Hardware OTA Closed-Loop Acceptance Report
# 阶段四 / 顺序 2（WP6）真机 OTA 闭环验收记录

- Date / 日期: 2026-11-26
- Target Host / 目标上位机: Orange Pi 5 Pro (`orangepi@192.168.1.106`, `aarch64`)
- Target Chassis / 目标底盘: C50C-V4.3 STM32F407VET6 (`DIFF`), vehicle jacked up stationary, 4 wheel encoders connected, `drive_enable:=false` (read-only telemetry mode)
- Note / 说明: All live HTTP OTA drills (`127.0.0.1:8090`) were executed in a staged isolated environment (`/home/orangepi/iir-wp5/stage4-ota-state-20261126`, root `/home/orangepi/iir-wp5/stage4-ota-root`) without modifying `/opt/iir`, `/home/orangepi/web_next_deploy/`, or `/home/orangepi/iir-wp5/src/`.

## 1. Serial udev & CH9102F ISP Calibration / 串口固定命名与 CH9102F ISP 标定

| Purpose / 用途 | udev Symlink / 固定设备名 | Underlying Device / 实际节点 | Verified Hardware Evidence / 实测证据 |
|---|---|---|---|
| USART3 telemetry bridge | `/dev/iir_chassis` | `ttyACM0` | `iir-stage4-readonly.service` active (read-only) |
| USART1 CH9102F ISP flasher | `/dev/iir_chassis_isp` | `ttyACM1` | `ID_VENDOR_ID=1a86`, `ID_MODEL_ID=55d4`, `ID_USB_INTERFACE_NUM=00` (`usb-WCH.CN_USB_Single_Serial_0002-if00`) |

- Verified `stm32flash` CH9102F sequence:
  - `STM32FLASH_INIT_SEQ=rts,-dtr,dtr,,`
  - `STM32FLASH_EXIT_SEQ=-rts,-dtr,dtr`
- Verified `iir-stage4-readonly.service` stop/flash/restart transitions across live firmware OTA cycles return STM32 cleanly to normal execution without spurious resets or ISP lockup.

## 2. Real-Hardware Issues Diagnosed & Fixed / 真机联调发现与修复的问题

1. **`Core/Src/main.c` (`MX_Encoder_Init`)**: Configured hardware encoder input capture filter (`TIM_CLOCKDIVISION_DIV4`, `IC1Filter=15u`, `IC2Filter=15u`), eliminating `encoder_a_reported` spurious idle counts.
2. **`App/tasks/app_tasks.c` (`v1.0.3` lossless 100 Hz -> 20 Hz encoder accumulator)**:
   - **Root cause / 根因**: `control_task` (100 Hz / 10 ms) previously overwrote `s_telemetry_snapshot` (`vx_mm_s`, `vz_mrad_s`, `encoder_counts`) every 10 ms while `telemetry_task` sent at 20 Hz (50 ms), dropping 4 of every 5 encoder delta buckets and aliasing stationary `±1` Hall-edge chatter on wheels B/C into `±74 mrad/s` bursts (`LOCK-1` flaked 2/40 on `v1.0.2` with `vz_rad_s=-0.02225`).
   - **Fix / 修复**: Added `s_telem_enc_accum` and `s_telem_ticks_accum` to sum all 100 Hz `deltas[i]` over the full telemetry period while leaving the 100 Hz PI closed loop untouched.
   - **Measured before vs. after / 修复前后实测对比**:
     - `v1.0.2` (100 raw `/diagnostics` frames over 5 s): `vx_mm_s` histogram `[('0', 63), ('-21', 23), ('21', 12), ('43', 1), ('-43', 1)]`; `yaw_rate_mrad_s` histogram `[('0', 63), ('74', 18), ('-74', 17), ('-149', 1), ('149', 1)]`; `/internal/ota/state` 40-poll (`0.25 s`) passed **38/40** (2 failures at `-0.02225 rad/s`, `max_abs_vx=0.007048 m/s`).
     - `v1.0.3` (49 raw `/diagnostics` frames over 5 s): `vx_mm_s` histogram `[('0', 18), ('-4', 15), ('4', 13), ('9', 2), ('-9', 1)]`; `yaw_rate_mrad_s` histogram `[('0', 17), ('-15', 16), ('15', 12), ('30', 3), ('-30', 1)]`; `enc_A=0` (49/49), `enc_D=0` (49/49), `enc_B` symmetric (`0`: 39, `±17`: 5/5), `enc_C` symmetric (`0`: 17, `±17`: 16/16); `/internal/ota/state` 40-poll (`0.25 s`) passed **40/40 (`failed=0`)**, `max_abs_vx=0.0004 m/s`, `max_abs_vz=0.0014285714285714286 rad/s`.
3. **`Master/Gateway/app/ota_state.py`**: Added a 1.0 s sliding window on `motion` diagnostics (`_motion_samples`) with ROS clock regression reset and `invalidate('motion')` clearing, while keeping instant fail-closed bypass when `|vx| >= 0.05 m/s` or `|vz| >= 0.16 rad/s`.
4. **`Master/OTA/app/archive.py` (`safe_extract_tar`)**: Restored `(member.mode & 0o755) | 0o600` on extracted regular files so `deploy/health.sh` and executable binaries retain `0755` (previously extracted as `0664`, causing `rc=126 Permission denied` in initial Drill D) while stripping SUID/SGID/sticky and group/world write bits.
5. **`Master/OTA/app/settings.py` & `Master/OTA/app/runtime.py`**: Added configurable `IIR_OTA_CHASSIS_SERVICE`, `IIR_OTA_CHASSIS_SCOPE` (`system`/`user`), and `IIR_OTA_HOST_RESTART_UNIT`, plus `command_runner` injection for `build_version_verifier`.
6. **CMake Version Flag & Live `LOCK-5` Catch / 版本参数及真机 `LOCK-5` 拦截实证**: `CMakeLists.txt` reads `-DIIR_FW_VERSION=x.y.z` (rather than split `MAJOR/MINOR/PATCH` overrides). Uploading an earlier `1.0.3`-manifest bundle built with cached `1.0.2` triggered live `LOCK-5` protection (`HTTP 500 FAILED_VERSION_VERIFY: firmware version mismatch: expected 1.0.3, got 1.0.2`); rebuilding cleanly with `-DIIR_FW_VERSION=1.0.3` (`sha256: b54b8e57a9925a1a4ab42bac206a2e3fe494c5db409031b2c4c1a961f142d9df`) resolved it.

## 3. Live WP6 Drills Results (A–D) / 真机 WP6 四项演练实测结果

| Drill / 演练 | Package / Target | Result / HTTP | Timing & State Verification / 耗时与状态校验 |
|---|---|---|---|
| **Drill A**: Auth + `LOCK-4` rejection | `GET /api/ota/status` (no token / `student`), `ota-bad-target.tar.gz` (`MECANUM`) | `401` / `403` / `409` (`OTA_INTERLOCK_BLOCKED`) | `LOCK-1..3` passed, `LOCK-4` blocked (`manifest target mismatch`); live `fw_version` remained `1.0.1` |
| **Drill B1**: Firmware OTA (`1.0.1 -> 1.0.2`) | `ota-fw-1.0.2.tar.gz` (`scope="firmware"`) | `200` (`SUCCESS`) | Elapsed `26.55 s`; `firmware.version="1.0.2"`; `/internal/ota/state` echoed `fw_version="1.0.2"` |
| **Drill B2**: Firmware OTA (`1.0.2 -> 1.0.3`) | `ota-fw-1.0.3.tar.gz` (`scope="firmware"`) | `200` (`SUCCESS`) | Elapsed `27.90 s`; `firmware.version="1.0.3"`; 40/40 `LOCK-1` polls passed (`failed=0`) |
| **Drill C**: Host bad bundle auto-rollback | `ota-host-1.0.2-bad.tar.gz` (`health.sh` `exit 1`, `scope="master"`) | `500` (`ROLLED_BACK`) | Elapsed `0.31 s` (< 30 s limit); `releases/1.0.2-bad/deploy/health.sh` mode `755`; `current -> releases/1.0.1`; `rollback={"success": true, "version": "1.0.1"}`; both units active; Gateway HTTP 200 recovered in `2.78 s` |
| **Drill D**: Host valid bundle atomic switch | `ota-host-1.0.2-ok.tar.gz` (`scope="master"`) | `200` (`SUCCESS`) | Elapsed `0.26 s`; `releases/1.0.2/deploy/health.sh` mode `755`; `current -> releases/1.0.2`; Gateway HTTP 200 recovered in `3.53 s`; both units active; `/api/ota/status` `200` (`LOCK-1..3` green) |

## 4. Offline Regression Verification / 离线回归测试结果

- `python3 scripts/check_encoding.py`: **PASS** (`520 file(s) verified`, UTF-8 without BOM, LF only).
- `ctest --preset host-test --output-on-failure`: **7/7 passed** (`test_kinematics`, `test_control`, `test_protocol_v3`, `test_safety_and_wp2`, `test_protocol_interop`, `test_ros_equivalence`, `test_version_frame`).
- `Master/Gateway/tests`: **38 passed**.
- `Master/OTA/tests`: **113 passed**.

## 5. Rollback & `/opt/iir` Production Cutover Notes / 回退与正式部署说明

- **Rollback staged drop-in / 回退当前暂存环境**: Remove `~/.config/systemd/user/iir-ota-agent.service.d/stage4-ota-state.conf` and `~/.config/systemd/user/iir-gateway.service.d/stage4-ota-state.conf`, run `systemctl --user daemon-reload && systemctl --user restart iir-gateway.service iir-ota-agent.service`, and stop `iir-stage4-readonly.service` as needed.
- **Note on systemd `EnvironmentFile` precedence / 环境变量优先级提示**: Because `iir-ota-agent.service` uses `EnvironmentFile=%h/.config/iir/wp5.env` which defines `IIR_OTA_ROOT=/opt/iir`, staged overrides of `IIR_OTA_ROOT` must be exported inside `ExecStart` (or updated in `/home/orangepi/.config/iir/wp5.env` during final cutover) rather than relying solely on systemd `Environment=` lines.
- **Production cutover / 正式切换**: When ready to deploy `/opt/iir`, run the approved production install flow (including `sudo` `/opt/iir` provisioning, production `deploy/health.sh`, and production service unit names) before switching away from the staged units.

## 6. Production `/opt/iir` Cutover Executed / 正式路径切换执行记录

- Date / 时间: 2026-11-26 18:13–18:25 CST. `sudo` provisioning was executed with the operator-provided credential; the password itself is not stored in this repository.
- **Layout / 目录布局**: `/opt/iir/{bin,models,shared/state,releases,venv}`, `current -> releases/v1.0.1`, `previous -> releases/1.0.1-drill`.
- **Initial release `v1.0.0`**: full `Master/` + `deploy/`, plus `iir_navigation`, `iir_navigation_vision`, `iir_vision_rknn` sources; `iir_interfaces / iir_interaction / iir_navigation / iir_navigation_vision / iir_vision_rknn` rebuilt under `/opt/iir/current/Master/ROS/ros2_ws` (`5 packages finished`, 21.7 s).
- **Runtime / 运行时**: production venv `/opt/iir/venv` reuses the verified `iir-wp5/venv` site-packages (`fastapi 0.162.5`, `uvicorn 0.54.0`, `sherpa_onnx`, `piper`, `iir_interaction` imports OK).
- **Source correction / 源码版本修正**: the first `v1.0.0` copy came from `/home/orangepi/iir-wp5/src` and carried an older Gateway/OTA. It was replaced with the current `Master/Gateway` and `Master/OTA` (including `require_charging_status`, the 1.0 s motion window, `IIR_OTA_CHASSIS_SERVICE`, and `IIR_OTA_HOST_RESTART_UNIT`). The resulting `/internal/ota/state` returned `200` with `fw_version="1.0.3"`, `vx=0.0`, `vz=0.0`, `battery_pct=58.3`, and `/api/ota/status` returned `200` with `LOCK-1..3` green.
- **Environment / 生产环境**: `~/.config/iir/wp5.env` switched to `/opt/iir` paths (`IIR_DEPLOY_DIR=/opt/iir/current/deploy`, `IIR_PYTHON=/opt/iir/venv/bin/python`, `IIR_ROS_WS_SETUP=/opt/iir/current/Master/ROS/ros2_ws/install/setup.bash`, `IIR_OTA_ROOT=/opt/iir`, model paths under `/opt/iir/models`). `OPI_GATEWAY_REQUIRE_CHARGING_STATUS=false` is configured because no charging coordinator publishes `/charging/status` on this vehicle; the firmware `allow_recharge` evidence remains mandatory. Staged drop-ins for `iir-ota-agent` and `iir-gateway` were removed (backups: `*.bak-wp6-prod-20261126`).
- **Production host OTA drills / 生产 host OTA 演练**:
  - `1.0.1-drill`: `200 SUCCESS`; `current` switched to `releases/1.0.1-drill`; Gateway restarted from the new release; `/internal/ota/state` `200`.
  - `1.0.2-drill-bad` (`deploy/health.sh` `exit 1`): `500 ROLLED_BACK`; `rolled_back=true`, `rollback.version="1.0.1-drill"`; `current` restored, Gateway/OTA active, healthz `200`, `/internal/ota/state` `200`.
  - The drill master bundles carried the complete `Master/` + `deploy/` and a **minimal** health probe (`iir-gateway` + `iir-ota-agent`). The repository `deploy/health.sh` keeps the full 13-service check; the full stack is not yet enabled on this vehicle (`iir-web`/`iir-https`/`iir-aec` are inactive while the legacy `c50c-*` stack still owns 8088/8443). Production host apply against the full probe is therefore expected to fail closed until the IIR full stack is cut over.
- **Final state / 最终状态**: `current -> releases/v1.0.1` (copy of the successful drill release), `previous -> releases/1.0.1-drill`; `iir-gateway` and `iir-ota-agent` active; Gateway `healthz` `200`; `/internal/ota/state` `200` (`fw_version="1.0.3"`, stationary, battery 58.8 %); `/api/ota/status` `200` (`LOCK-1..3` green). OTA still reports `versions.firmware/master/model = 0.0.0` because no release-version environment override exists; this does not affect the interlock evidence.
- **Open production follow-ups / 生产遗留**: install/enable `iir-vision-rknn.service` after the real `.rknn` model arrives; cut the IIR full stack over from the legacy `c50c-*` units and switch `IIR_OTA_HOST_RESTART_UNIT` to `iir.target`; keep `previous` as the rollback target during acceptance.
