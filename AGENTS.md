# XZCIT-IIR Agent Router

Keep prose minimal: let code, types, tests, and static gates enforce behavior. Do **not** add version-controlled plan/progress/handoff/archive files or PR screenshots (blocked by `R7`).

## Mandatory Local Gates (Run Before Every Commit)

- `python3 scripts/check_encoding.py` — UTF-8 (no BOM), LF only.
- `python3 scripts/check_architecture.py` — enforces `R1`–`R7`:
  - `R1`: retired paths (`Master/Web`, `iir_navigation_vision`, `d50a_rs485`) must stay deleted.
  - `R2`: `deploy/test/` holds test files only; no host-specific paths in tests.
  - `R3`: no raw `println!`/`eprintln!` in `Master/Web-Next/src/` prod code; no `print()` in Python services/ROS/`iir_common`.
  - `R4`: `Gateway`/`OTA`/`BLE` are independent; `iir_common` never imports services; no bare `import app`; `ros/*.rs` & `web/js/*.js` <= 800 lines.
  - `R5`: new env vars use `IIR_*` and must be registered in [`deploy/ENV_SCHEMA.md`](deploy/ENV_SCHEMA.md).
  - `R6`: `iir-ota-agent.service` stays decoupled from `iir.target`; `iir.target` pulls `iir-chassis.service` via `Wants=`.
  - `R7`: blocks plan/archive/handoff/screenshot paths and broken relative links in `AGENTS.md` / `docs/README.md`.
- `python3 -m pytest tests --ignore=tests/firmware_unit -q` — repository & CI gate contracts.

## Non-Obvious Gotchas

- **TestClient dependency**: install `httpx2` (not `httpx`) for Python service tests (`pytest.ini`).
- **Dual safety fault domains**: `App/safety/safety_manager.c` (MCU hard latch) and `c50c_uart3/motion_guard.py` (host arbitration) are separate fault domains; never remove MCU checks because host checks exist.
- **Locked Rust builds**: CI & release enforce `cargo ... --locked` (`tests/test_ci_gate.py`).
- **Branch policy**: push daily work to `dev/*`; PRs into `feat/*` must originate from `dev` or `dev/*`.

## Authoritative Domain Contracts (Read On Demand)

- System ownership & state authority: [`docs/architecture/overview.md`](docs/architecture/overview.md) · ADRs: [`docs/architecture/decisions.md`](docs/architecture/decisions.md) · [`docs/00_Global/ADR-002_GATEWAY_BOUNDARY.md`](docs/00_Global/ADR-002_GATEWAY_BOUNDARY.md)
- Ports & env vars (test-enforced): [`deploy/PORT_MAP.md`](deploy/PORT_MAP.md) · [`deploy/ENV_SCHEMA.md`](deploy/ENV_SCHEMA.md)
- Wire protocols: [`docs/STM32/protocol_v3_ext.md`](docs/STM32/protocol_v3_ext.md) · [`Master/Web-Next/deploy/BRIDGE_PROTOCOL.md`](Master/Web-Next/deploy/BRIDGE_PROTOCOL.md) · [`Master/Gateway/OTA_STATE.md`](Master/Gateway/OTA_STATE.md) · [`docs/Web/BLE_GATT_PROTOCOL.md`](docs/Web/BLE_GATT_PROTOCOL.md)
- External ops & hardware boundaries: [`Master/OTA/SECURITY_ACCEPTANCE.md`](Master/OTA/SECURITY_ACCEPTANCE.md) · [`Master/ROS/ros2_ws/src/opi_robot/docs/device-paths.md`](Master/ROS/ros2_ws/src/opi_robot/docs/device-paths.md) · [`deploy/HTTPS.md`](deploy/HTTPS.md) · [`deploy/WIFI_HOTSPOT.md`](deploy/WIFI_HOTSPOT.md) · [`deploy/fleet_mcp/README.md`](deploy/fleet_mcp/README.md)
- Full documentation index: [`docs/README.md`](docs/README.md)
