# Stage 4 OTA State Chain Closure and Live Verification (2026-11-26)
# 阶段四 OTA 状态链收口与真机验证记录（2026-11-26）

## Scope & Changes
## 范围与改动

- Closed the two remaining telemetry contract gaps causing `GET http://127.0.0.1:8089/internal/ota/state` to return HTTP 503 on `orangepi@192.168.1.106`:
  - **Patrol & Nav readiness (`Master/Web-Next`)**:
    - `Master/Web-Next/deploy/ros_bridge_shim.py`: Added `BridgeShim.nav_action_ready()` querying `NavigateToPose` `ActionClient.server_is_ready()`, included `nav_ready` in `hello_frame()` and `probe_nodes()`, and added `_publish_patrol_frame()` so `/patrol_status` publishes fresh Hub snapshots immediately on command arrival (in addition to 10 Hz resend) while preserving `ota_timestamp` verbatim without client-side clock rewriting.
    - `Master/Web-Next/src/ros.rs` & `Master/Web-Next/src/safety.rs`: Reduced `PATROL_FRAME_PERIOD_MS` from `1000` to `500` ms, tracked `nav_ready`/`nav_ready_t` in `Raw` with `ota_nav_evidence(now_ms)` (locking `raw_slot()` only, avoiding `Hub.control`/`intent_slot` deadlocks), updated `apply_bridge_hello()` and `apply_probe()` to refresh `nav_ready` and trigger immediate `patrol_status` emission, replaced hardcoded `"client": true` with `ota_nav_evidence(now).1` in both `ros.rs` and `safety.rs`, and included `"nav"`, `"ota_valid"`, and Unix-epoch `"ota_timestamp"` in `Hub::patrol_status_frame()`.
  - **Disabled Autonomous Charging Mode (`Master/Gateway`)**:
    - `Master/Gateway/app/settings.py`, `Master/Gateway/app/ota_state.py`, `Master/Gateway/app/main.py`, `Master/Gateway/OTA_STATE.md`: Added `Settings.require_charging_status` (parsed from `OPI_GATEWAY_REQUIRE_CHARGING_STATUS`, defaulting fail-closed to `True`). When explicitly set to `False`, `StateCollector`/`RosStateCollector` accepts missing `/charging/status` only if `/chassis/dock_status` carries a valid firmware `allow_recharge` (`'true'`/`'false'`) within the 2 s window; if `/charging/status` is ever observed (`_seen_charging_coordinator`), coordinator presence latches so stale/missing `/charging/status` still fails closed with HTTP 503.

## Local Verification
## 本机离线与交叉编译验证

- `python3 scripts/check_encoding.py`: `ENCODING CHECK PASSED: 518 file(s) verified (UTF-8 without BOM, LF only).`
- `Master/Web-Next`:
  - `cargo fmt --check`: passed.
  - `cargo clippy --all-targets`: passed.
  - `cargo test -- --test-threads 1`: 54/54 passed (including `ros::tests::test_patrol_status_ota_contract_and_nav_readiness`).
  - `cargo build --release --target aarch64-unknown-linux-musl`: passed, producing static ARM aarch64 ELF `Master/Web-Next/target/aarch64-unknown-linux-musl/release/web_next`.
- Web-Next JS: `node --check Master/Web-Next/web/js/*.js` passed; `node --test Master/Web-Next/web/test/interaction.test.cjs` 10/10 passed.
- Pytest (`uv run --offline`):
  - `Master/Gateway/tests`: 35 passed (1 Starlette deprecation warning).
  - `Master/OTA/tests`: 111 passed (1 Starlette deprecation warning).
  - `deploy/test/test_deployment.py` & `deploy/test/test_integration_contract.py`: 32 passed, 2 subtests passed.

## Staged Orange Pi Deployment (Non-Destructive)
## 香橙派隔离暂存部署（未覆盖原目录）

- Staged under `/home/orangepi/iir-wp5/stage4-ota-state-20261126/` (`web_next`, `ros_bridge_shim.py`, `relocalize.py`, `Master/Gateway/app/*.py`). Existing `/home/orangepi/web_next_deploy/` and `/home/orangepi/iir-wp5/src/` were left untouched.
- Wired via reversible systemd user drop-ins under `~/.config/systemd/user/`:
  - `c50c-web-next.service.d/stage4-ota-state.conf`
  - `c50c-web-bridge.service.d/stage4-ota-state.conf`
  - `iir-gateway.service.d/stage4-ota-state.conf` (sets `Environment=OPI_GATEWAY_REQUIRE_CHARGING_STATUS=false`)
- Rollback command on Orange Pi / 香橙派回滚命令:
  ```bash
  rm -f ~/.config/systemd/user/c50c-web-next.service.d/stage4-ota-state.conf \
        ~/.config/systemd/user/c50c-web-bridge.service.d/stage4-ota-state.conf \
        ~/.config/systemd/user/iir-gateway.service.d/stage4-ota-state.conf
  systemctl --user daemon-reload
  systemctl --user restart c50c-web-next.service c50c-web-bridge.service iir-gateway.service
  ```

## Live Read-Only & Fail-Closed Observations
## 真机只读与失败关闭实测结果

- Running user services after restart (`active (running)`): `c50c-web-next.service`, `c50c-web-bridge.service`, `iir-gateway.service`, `iir-ota-agent.service`, `iir-stage4-readonly.service`, `iir-stage4-nav-state.service`. No motion command, velocity enable, autonomous charging enable, or STM32 flash was issued.
- `/patrol_status` two consecutive samples:
  - `ota_valid: true`, `status: "idle"`, `nav.state: "idle"`, `nav.client: true`, with advancing Hub `ota_timestamp` (`1795681702.8201163` -> `1795681703.3207204`, +0.501 s).
- `GET http://127.0.0.1:8089/internal/ota/state`: **HTTP 200 OK**
  - Observed payload: `{"timestamp":1795681702.6834376,"fw_version_timestamp":1795681702.810026,"vx_mps":0.021,"vz_rad_s":-0.074,"sos_active":false,"fw_version":"1.0.0","patrol_active":false,"nav_active":false,"charging":true,"battery_pct":100.0,"dock_active":false,"nav_updated_at":1795681702.6834376}`.
- `GET http://127.0.0.1:8090/api/ota/status`:
  - Unauthenticated: **HTTP 401**
  - Valid token + `X-IIR-Role: student`: **HTTP 403**
  - Valid token + `X-IIR-Role: admin`: **HTTP 200**
  - Live interlock evaluation:
    - `LOCK-1` (`stationary`): `passed: false` (`vehicle must be stationary and outside navigation/patrol`), because live chassis diagnostics reported nonzero `vx_mps=0.021` (>= 0.01) and `vz_rad_s=-0.074` (|vz| >= 0.02).
    - `LOCK-2` (`safety_state`): `passed: true` (`no active SOS`).
    - `LOCK-3` (`battery`): `passed: true` (`battery/charging sufficient`).
    - `LOCK-4` (`manifest_target`): `passed: false` (`manifest target mismatch` — expected on status check before package upload/apply).
    - `LOCK-5` (`version_echo`): `passed: true` (`checked after flashing`).
- Live fail-closed drill (`c50c-web-bridge.service` stop/start):
  - Pre-stop: Gateway `/internal/ota/state` = `200`, OTA `/api/ota/status` (admin) = `200`.
  - Stopped `c50c-web-bridge.service` + 3 s wait: Gateway = **HTTP 503** (`OTA telemetry unavailable or stale`), OTA = **HTTP 503** (`OTA_TELEMETRY_UNAVAILABLE`).
  - Restarted `c50c-web-bridge.service`: both recovered to **HTTP 200** in `3.72 s`.

## Remaining Stage 4 / Hardware Items
## 阶段四与硬件联调剩余项

1. **Encoder / velocity offset investigation**: Investigate why STM32 chassis status frames report nonzero `vx_mm_s` / `yaw_rate_mrad_s` while stationary with PWM = 0, so `LOCK-1` passes honestly when the vehicle is at rest.
2. **CH9102F DTR/RTS polarity calibration**: Run `stm32flash` probe on `/dev/iir_chassis_isp` (or dedicated ISP serial port) with `iir-stage4-readonly.service` stopped and write verified `-i` sequences into OTA settings.
3. **End-to-end flash & rollback drills**: Generate test OTA packages with `scripts/build_ota_package.py` and execute live interlock rejection (nonzero velocity, SOS active, low battery), real STM32 firmware flash + 15 s version echo verification, and host `health.sh` failure auto-rollback drills.
4. **Autonomous charging field calibration**: Populate the 11 `.nan` parameters in `wp3_charging.yaml` on site before enabling `enable_autonomous_charging` and removing `OPI_GATEWAY_REQUIRE_CHARGING_STATUS=false`.
