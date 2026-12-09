//! C50C Web 控制台重写（方案 B）——Rust axum 后端装配。
//!
//! 蓝图：§4.1 启动参数与环境变量、§4.2 HTTP 端点、§4.3 双通道 WebSocket。
//! 前端静态资源构建期经 include_str! 编进单一可执行文件，运行时零外部
//! 网络依赖、离线局域网直开。

mod audio;
mod interaction;
mod logging;
mod mapping;
mod media;
mod mic;
mod netcfg;
mod netinfo;
mod prefs;
mod ros;
mod safety;
mod selftest;
mod speaker;
mod state;
mod sysinfo;
mod ws_control;
mod ws_video;

#[cfg(test)]
mod test_support;

use std::path::PathBuf;
use std::sync::Arc;

use axum::Router;
use axum::body::Bytes;
use axum::http::{HeaderMap, StatusCode, header};
use axum::response::{IntoResponse, Redirect};
use axum::routing::{get, post};

/// `OPI_WEB_PORT` 默认端口（蓝图 §4.1）。
const DEFAULT_PORT: u16 = 8088;
/// `OPI_BOOT_MARKER` 默认路径（蓝图 §4.1：开机 20 秒静止倒计时标记文件）。
const DEFAULT_BOOT_MARKER: &str = ".cache/opi-robot/boot_hold";

/// 装配配置：CLI 参数与环境变量合并后的最终值。
#[derive(Debug, Clone)]
pub struct Config {
    /// `--fake` 或 `OPI_WEB_FAKE=1`：启用内置合成数据源，不连接 ROS 2。
    pub fake: bool,
    /// `--port` 或 `OPI_WEB_PORT`，默认 8088。
    pub port: u16,
    /// `OPI_WEB_PASSWORD_SHA256`：admin 密码的 SHA-256 小写十六进制摘要。
    /// 未设置时拒绝一切登录（蓝图 §4.1）。
    pub password_sha256: Option<String>,
    /// Unified admin token (`IIR_ADMIN_TOKEN`, falling back to `IIR_OTA_ADMIN_TOKEN`).
    /// 统一管理员令牌（优先读取 `IIR_ADMIN_TOKEN`，兼容回退 `IIR_OTA_ADMIN_TOKEN`）。
    pub admin_token: Option<String>,
    /// `OPI_BRIDGE_TOKEN`：/bridge 两端点的共享令牌（≥32 hex 随机）。
    /// 未设置时 ros 模式端点 fail-closed（全部 401）——Web-Next 绑
    /// 0.0.0.0，无令牌的裸端点会被同网段任意主机伪造（上行注入假
    /// scan/pose/chassis，下行偷走 nav_goal 命令驱动实车）。
    pub bridge_token: Option<String>,
    /// `OPI_BOOT_MARKER`：开机静止倒计时标记文件路径。
    pub boot_marker: PathBuf,
}

impl Config {
    fn from_env_and_args() -> Config {
        let mut fake = std::env::var("OPI_WEB_FAKE").is_ok_and(|v| v == "1");
        let mut port = std::env::var("OPI_WEB_PORT")
            .ok()
            .and_then(|v| v.parse::<u16>().ok())
            .unwrap_or(DEFAULT_PORT);
        // CLI 参数覆盖环境变量：--fake 只置位，--port 只在合法时生效。
        let args: Vec<String> = std::env::args().collect();
        let mut i = 1;
        while i < args.len() {
            match args[i].as_str() {
                "--fake" => fake = true,
                "--port" => {
                    i += 1;
                    if let Some(v) = args.get(i) {
                        match v.parse::<u16>() {
                            Ok(p) => port = p,
                            Err(_) => crate::log_warn!("--port: 非法端口 {v:?}，忽略"),
                        }
                    }
                }
                other => crate::log_warn!("未知参数 {other:?}，忽略（支持：--fake --port <n>）"),
            }
            i += 1;
        }
        let password_sha256 = std::env::var("OPI_WEB_PASSWORD_SHA256")
            .ok()
            .filter(|v| !v.is_empty());
        // Prefer unified IIR_ADMIN_TOKEN and fall back to legacy IIR_OTA_ADMIN_TOKEN.
        // 优先读取统一令牌 IIR_ADMIN_TOKEN，未设置时兼容回退读取 IIR_OTA_ADMIN_TOKEN。
        let admin_token = std::env::var("IIR_ADMIN_TOKEN")
            .ok()
            .map(|v| v.trim().to_string())
            .filter(|v| !v.is_empty())
            .or_else(|| {
                std::env::var("IIR_OTA_ADMIN_TOKEN")
                    .ok()
                    .map(|v| v.trim().to_string())
                    .filter(|v| !v.is_empty())
            });
        let bridge_token = std::env::var("OPI_BRIDGE_TOKEN")
            .ok()
            .filter(|v| !v.is_empty());
        let boot_marker = std::env::var("OPI_BOOT_MARKER")
            .map(PathBuf::from)
            .unwrap_or_else(|_| {
                let home = std::env::var("HOME").unwrap_or_default();
                PathBuf::from(home).join(DEFAULT_BOOT_MARKER)
            });
        Config {
            fake,
            port,
            password_sha256,
            admin_token,
            bridge_token,
            boot_marker,
        }
    }
}

// ---------------------------------------------------------------------------
// 内置静态资源：构建期经 include_str! 编进单一可执行文件，离线局域网直开。
// ---------------------------------------------------------------------------

const INDEX_HTML: &str = include_str!("../web/index.html");
const TOKENS_CSS: &str = include_str!("../web/styles/tokens.css");
const LAYOUT_CSS: &str = include_str!("../web/styles/layout.css");
const MICRO_CSS: &str = include_str!("../web/styles/micro.css");
const APP_JS: &str = include_str!("../web/js/app.js");
const STORE_JS: &str = include_str!("../web/js/store.js");
const SCHEDULER_JS: &str = include_str!("../web/js/scheduler.js");
const WS_JS: &str = include_str!("../web/js/ws.js");
const CANVAS_MAP_JS: &str = include_str!("../web/js/canvas-map.js");
const CANVAS_RADAR_JS: &str = include_str!("../web/js/canvas-radar.js");
const SPOTLIGHT_JS: &str = include_str!("../web/js/spotlight.js");
// WP4 inspection centre assets (unified single-page console).
// WP4 巡检中心资源（统一单页控制台）。
const INSPECTION_CSS: &str = include_str!("../web/styles/inspection.css");
const INSPECTION_JS: &str = include_str!("../web/js/inspection.js");
// WP6 OTA management page assets.
// WP6 OTA 管理页面资源。
const OTA_CSS: &str = include_str!("../web/styles/ota.css");
const OTA_JS: &str = include_str!("../web/js/ota.js");
// Web-Next feature-domain frontend modules (zero-build, IIFE + C50C.App.*).
// Web-Next 功能域前端模块（零构建，IIFE + C50C.App.*）。
const APP_TELEOP_JS: &str = include_str!("../web/js/app-teleop.js");
const APP_NAV_MAP_JS: &str = include_str!("../web/js/app-nav-map.js");
const APP_AUDIO_JS: &str = include_str!("../web/js/app-audio.js");
const APP_STATUS_JS: &str = include_str!("../web/js/app-status.js");
const APP_SETTINGS_JS: &str = include_str!("../web/js/app-settings.js");

const NO_STORE: &str = "no-store";

const CSS_TYPE: &str = "text/css; charset=utf-8";
const JS_TYPE: &str = "text/javascript; charset=utf-8";
const FONT_TYPE: &str = "font/woff2";

// 主字体 HarmonyOS Sans SC（免费商用）：全量 woff2 构建期编进二进制，
// 经 /fonts/*.woff2 下发（内容随版本走，URL 不变 → immutable 长缓存）。
const FONT_REGULAR: &[u8] = include_bytes!("../web/fonts/HarmonyOSSansSC-Regular.woff2");
const FONT_MEDIUM: &[u8] = include_bytes!("../web/fonts/HarmonyOSSansSC-Medium.woff2");
const FONT_BOLD: &[u8] = include_bytes!("../web/fonts/HarmonyOSSansSC-Bold.woff2");

async fn index() -> impl IntoResponse {
    (
        [
            (header::CONTENT_TYPE, "text/html; charset=utf-8"),
            (header::CACHE_CONTROL, NO_STORE),
        ],
        INDEX_HTML,
    )
}

/// Redirect legacy `/student` entry points to the unified console `/`.
/// 将旧 `/student` 入口统一重定向到单页控制台 `/`。
async fn student_redirect() -> Redirect {
    Redirect::temporary("/")
}

/// Extract an admin token from `Authorization: Bearer <token>` or JSON `{"token":"..."}`.
/// 从 `Authorization: Bearer <token>` 请求头或 JSON `{"token":"..."}` 请求体中提取管理员令牌。
fn extract_verify_token(headers: &HeaderMap, body: &[u8]) -> Option<String> {
    if let Some(auth) = headers
        .get(header::AUTHORIZATION)
        .and_then(|v| v.to_str().ok())
    {
        if let Some(token) = auth.strip_prefix("Bearer ") {
            let trimmed = token.trim();
            if !trimmed.is_empty() {
                return Some(trimmed.to_string());
            }
        }
    }
    if !body.is_empty() && body.len() <= 4096 {
        if let Ok(val) = serde_json::from_slice::<serde_json::Value>(body) {
            if let Some(token) = val.get("token").and_then(serde_json::Value::as_str) {
                let trimmed = token.trim();
                if !trimmed.is_empty() {
                    return Some(trimmed.to_string());
                }
            }
        }
    }
    None
}

/// Verify an administrator token for the frontend login dialog (`POST /api/auth/verify`).
/// 供前端登录弹窗校验管理员令牌是否有效（`POST /api/auth/verify`）。
async fn api_auth_verify(headers: HeaderMap, body: Bytes) -> impl IntoResponse {
    let ok = extract_verify_token(&headers, &body)
        .is_some_and(|token| safety::global().verify_admin_token(&token));
    if ok {
        (
            StatusCode::OK,
            [
                (header::CONTENT_TYPE, "application/json"),
                (header::CACHE_CONTROL, NO_STORE),
            ],
            r#"{"ok":true}"#,
        )
    } else {
        (
            StatusCode::UNAUTHORIZED,
            [
                (header::CONTENT_TYPE, "application/json"),
                (header::CACHE_CONTROL, NO_STORE),
            ],
            r#"{"ok":false,"error":"unauthorized"}"#,
        )
    }
}

async fn favicon() -> impl IntoResponse {
    ([(header::CACHE_CONTROL, NO_STORE)], StatusCode::NO_CONTENT)
}

fn static_asset(body: &'static str, content_type: &'static str) -> impl IntoResponse {
    (
        [
            (header::CONTENT_TYPE, content_type),
            (header::CACHE_CONTROL, NO_STORE),
        ],
        body,
    )
}

/// 字体等版本化产物：immutable 长缓存（二进制更新 = 内容更新，浏览器按
/// 强刷兜底即可）。
fn static_bytes(body: &'static [u8], content_type: &'static str) -> impl IntoResponse {
    (
        [
            (header::CONTENT_TYPE, content_type),
            (header::CACHE_CONTROL, "public, max-age=31536000, immutable"),
        ],
        body,
    )
}

/// `/api/state`：返回当前 `status_payload` 快照（与 `/ws` 推送的 `{t:"status"}` 同构）。
async fn api_state() -> impl IntoResponse {
    let payload = state::global().snapshot();
    let body = serde_json::to_string(&payload).unwrap_or_else(|_| "{}".into());
    (
        [
            (header::CONTENT_TYPE, "application/json"),
            (header::CACHE_CONTROL, NO_STORE),
        ],
        body,
    )
}

/// `/api/wslog`：最近 50 条控制帧收发环形日志（`{last_frame_age, items}`，
/// 脱敏密码字段；web_debug.py::ws_log_snapshot）。
/// Requires administrator Bearer authentication because logs are part of the Control section.
/// 因日志已并入受控区域，接口强制校验管理员 Bearer 令牌（未登录返回 401）。
async fn api_wslog(headers: HeaderMap) -> impl IntoResponse {
    let authed = extract_verify_token(&headers, &[])
        .is_some_and(|token| safety::global().verify_admin_token(&token));
    if !authed {
        return (
            StatusCode::UNAUTHORIZED,
            [
                (header::CONTENT_TYPE, "application/json"),
                (header::CACHE_CONTROL, NO_STORE),
            ],
            r#"{"ok":false,"error":"unauthorized"}"#.to_string(),
        );
    }
    let body = safety::global().ws_log_snapshot().to_string();
    (
        StatusCode::OK,
        [
            (header::CONTENT_TYPE, "application/json"),
            (header::CACHE_CONTROL, NO_STORE),
        ],
        body,
    )
}

/// Shared admin authentication for settings endpoints (fail-closed).
/// 设置接口共享的管理员鉴权辅助（fail-closed）。
fn require_admin(headers: &HeaderMap, body: &[u8]) -> bool {
    extract_verify_token(headers, body).is_some_and(|t| safety::global().verify_admin_token(&t))
}

/// JSON + no-store response headers reused by the settings endpoints.
/// 设置接口复用的 JSON + no-store 响应头。
const JSON_HEADERS: [(header::HeaderName, &str); 2] = [
    (header::CONTENT_TYPE, "application/json"),
    (header::CACHE_CONTROL, NO_STORE),
];

async fn mapping_response(headers: HeaderMap, action: &str) -> impl IntoResponse {
    if !require_admin(&headers, &[]) {
        return (
            StatusCode::UNAUTHORIZED,
            JSON_HEADERS,
            r#"{"ok":false,"error":"unauthorized"}"#.to_string(),
        );
    }
    let _guard = mapping::operation_lock().await;
    if action == "start" {
        let active = {
            let ctl = safety::global().control.lock().unwrap();
            matches!(ctl.nav.state, "active" | "sending")
                || ctl.nav.rid.is_some()
                || matches!(ctl.patrol.status, "running" | "holding_goal" | "cancelling")
                || ctl.patrol.sending_rid.is_some()
                || ctl.patrol.pending_rid.is_some()
                || ctl.patrol.cancel_request.is_some()
                || ctl.cruise_on
        };
        if active {
            return (
                StatusCode::CONFLICT,
                JSON_HEADERS,
                serde_json::json!({"ok": false, "message": "导航或巡航正在运行，无法开始地图录入"})
                    .to_string(),
            );
        }
    }
    match mapping::control(action).await {
        Ok(output) => {
            let body = match action {
                "status" => serde_json::json!({"ok": true, "state": output}),
                "start" => serde_json::json!({"ok": true, "state": "recording"}),
                "stop" => serde_json::json!({"ok": true, "state": "idle", "map": output}),
                _ => unreachable!(),
            };
            (StatusCode::OK, JSON_HEADERS, body.to_string())
        }
        Err(message) => (
            StatusCode::SERVICE_UNAVAILABLE,
            JSON_HEADERS,
            serde_json::json!({"ok": false, "message": message}).to_string(),
        ),
    }
}

async fn api_mapping_status(headers: HeaderMap) -> impl IntoResponse {
    mapping_response(headers, "status").await
}

async fn api_mapping_start(headers: HeaderMap) -> impl IntoResponse {
    mapping_response(headers, "start").await
}

async fn api_mapping_stop(headers: HeaderMap) -> impl IntoResponse {
    mapping_response(headers, "stop").await
}

/// `GET /api/settings/prefs`: return the current preference snapshot.
/// `GET /api/settings/prefs`：返回当前偏好快照。
async fn api_prefs_get(headers: HeaderMap) -> impl IntoResponse {
    if !require_admin(&headers, &[]) {
        return (
            StatusCode::UNAUTHORIZED,
            JSON_HEADERS,
            r#"{"ok":false,"error":"unauthorized"}"#.to_string(),
        );
    }
    let prefs = prefs::global().snapshot();
    let body = serde_json::json!({ "ok": true, "prefs": prefs }).to_string();
    (StatusCode::OK, JSON_HEADERS, body)
}

/// `PUT /api/settings/prefs`: validate, persist, and smooth-reload the camera
/// bridge when rotation or publish URL changed.
/// `PUT /api/settings/prefs`：校验并持久化，相机旋转/推流地址变更时平滑重载相机桥。
async fn api_prefs_put(headers: HeaderMap, body: Bytes) -> impl IntoResponse {
    if !require_admin(&headers, &body) {
        return (
            StatusCode::UNAUTHORIZED,
            JSON_HEADERS,
            r#"{"ok":false,"error":"unauthorized"}"#.to_string(),
        );
    }
    let patch: prefs::PrefsPatch = match serde_json::from_slice(&body) {
        Ok(p) => p,
        Err(_) => {
            return (
                StatusCode::BAD_REQUEST,
                JSON_HEADERS,
                r#"{"ok":false,"error":"invalid_body","message":"请求体格式错误"}"#.to_string(),
            );
        }
    };
    let before = prefs::global().snapshot();
    let updated = match prefs::global().update(patch) {
        Ok(p) => p,
        Err(code) => {
            let message = match code.as_str() {
                "invalid_rotation" => "摄像头旋转角度必须为 0/90/180/270",
                "invalid_web_port" => "Web 端口必须在 1024-65535 之间",
                "invalid_rtsp_url" => "RTSP 推流地址非法",
                _ => "参数非法",
            };
            let body = serde_json::json!({
                "ok": false, "error": code, "message": message,
            })
            .to_string();
            return (StatusCode::BAD_REQUEST, JSON_HEADERS, body);
        }
    };
    let camera_changed = before.camera_rotation_deg != updated.camera_rotation_deg
        || before.rtsp_publish_url != updated.rtsp_publish_url;
    let mut payload = serde_json::json!({ "ok": true, "prefs": updated });
    if camera_changed {
        let reload = match std::process::Command::new("systemctl")
            .args(["--user", "try-restart", "iir-camera-bridge.service"])
            .status()
        {
            Ok(status) if status.success() => "ok",
            _ => "failed",
        };
        payload["camera_reload"] = serde_json::Value::String(reload.to_string());
    }
    (StatusCode::OK, JSON_HEADERS, payload.to_string())
}

/// `POST /api/self-test`: run the four-item self-test in a blocking task.
/// Never drives motors; per-item failures are reported in `items`, not as 500.
/// `POST /api/self-test`：在阻塞任务中执行四项自检。绝不驱动电机；单项失败
/// 体现在 `items` 中，不作为 500 返回。
async fn api_self_test(headers: HeaderMap, body: Bytes) -> impl IntoResponse {
    if !require_admin(&headers, &body) {
        return (
            StatusCode::UNAUTHORIZED,
            JSON_HEADERS,
            r#"{"ok":false,"error":"unauthorized"}"#.to_string(),
        );
    }
    let report = tokio::task::spawn_blocking(move || {
        let deps = selftest::RealDeps;
        selftest::run_with(&deps)
    })
    .await;
    match report {
        Ok(report) => {
            let body = serde_json::to_string(&report)
                .unwrap_or_else(|_| r#"{"ok":false,"items":[],"total_ms":0}"#.to_string());
            (StatusCode::OK, JSON_HEADERS, body)
        }
        Err(_) => (
            StatusCode::INTERNAL_SERVER_ERROR,
            JSON_HEADERS,
            r#"{"ok":false,"error":"internal"}"#.to_string(),
        ),
    }
}

/// `GET /api/settings/wifi/scan`: list nearby Wi-Fi networks via nmcli.
/// `GET /api/settings/wifi/scan`：经 nmcli 列出附近 Wi-Fi 网络。
async fn api_wifi_scan(headers: HeaderMap) -> impl IntoResponse {
    if !require_admin(&headers, &[]) {
        return (
            StatusCode::UNAUTHORIZED,
            JSON_HEADERS,
            r#"{"ok":false,"error":"unauthorized"}"#.to_string(),
        );
    }
    let (status, body) = netcfg::api_scan().await;
    (status, JSON_HEADERS, body)
}

/// `GET /api/settings/network`: report current connection state / IPv4 / gateway / DNS.
/// `GET /api/settings/network`：返回当前连接状态 / IPv4 / 网关 / DNS。
async fn api_network_status(headers: HeaderMap) -> impl IntoResponse {
    if !require_admin(&headers, &[]) {
        return (
            StatusCode::UNAUTHORIZED,
            JSON_HEADERS,
            r#"{"ok":false,"error":"unauthorized"}"#.to_string(),
        );
    }
    let (status, body) = netcfg::api_network().await;
    (status, JSON_HEADERS, body)
}

/// `POST /api/settings/wifi/connect`: validate then connect via nmcli (no shell).
/// The password is never echoed in responses or logs.
/// `POST /api/settings/wifi/connect`：校验后经 nmcli 连接（无 shell）。密码绝不
/// 在响应或日志中回显。
async fn api_wifi_connect(headers: HeaderMap, body: Bytes) -> impl IntoResponse {
    if !require_admin(&headers, &body) {
        return (
            StatusCode::UNAUTHORIZED,
            JSON_HEADERS,
            r#"{"ok":false,"error":"unauthorized"}"#.to_string(),
        );
    }
    let params: netcfg::ConnectParams = match serde_json::from_slice(&body) {
        Ok(p) => p,
        Err(_) => {
            return (
                StatusCode::BAD_REQUEST,
                JSON_HEADERS,
                r#"{"ok":false,"error":"invalid_body"}"#.to_string(),
            );
        }
    };
    let (status, response) = netcfg::api_connect(&params).await;
    (status, JSON_HEADERS, response)
}

/// Request body for `PUT /api/settings/web` (web port is the Caddy public port).
/// `PUT /api/settings/web` 请求体（web 端口即 Caddy 对外端口）。
#[derive(serde::Deserialize)]
struct WebSettingsBody {
    web_port: u16,
    force_https: bool,
}

/// `PUT /api/settings/web`: validate, persist prefs + Caddy env, validate Caddy,
/// and on success schedule an async delayed reload; on failure roll back both.
/// Web-Next still listens on 127.0.0.1:8088; only Caddy's public port changes.
/// `PUT /api/settings/web`：校验、持久化偏好与 Caddy 环境、校验 Caddy，成功则异步
/// 延迟重载，失败则同时回滚两者。Web-Next 仍监听 127.0.0.1:8088，仅改变 Caddy 对外端口。
async fn api_web_settings_put(headers: HeaderMap, body: Bytes) -> impl IntoResponse {
    if !require_admin(&headers, &body) {
        return (
            StatusCode::UNAUTHORIZED,
            JSON_HEADERS,
            r#"{"ok":false,"error":"unauthorized"}"#.to_string(),
        );
    }
    let req: WebSettingsBody = match serde_json::from_slice(&body) {
        Ok(r) => r,
        Err(_) => {
            return (
                StatusCode::BAD_REQUEST,
                JSON_HEADERS,
                r#"{"ok":false,"error":"invalid_body"}"#.to_string(),
            );
        }
    };
    match netcfg::apply_web_settings(req.web_port, req.force_https).await {
        Ok(()) => {
            let body = serde_json::json!({
                "ok": true, "web_port": req.web_port, "force_https": req.force_https,
                "caddy": "ok", "reload": "scheduled",
            })
            .to_string();
            (StatusCode::OK, JSON_HEADERS, body)
        }
        Err(netcfg::WebApplyError::InvalidPort) => (
            StatusCode::BAD_REQUEST,
            JSON_HEADERS,
            r#"{"ok":false,"error":"invalid_web_port","message":"Web 端口必须在 1024-65535 之间"}"#
                .to_string(),
        ),
        Err(netcfg::WebApplyError::CaddyValidate(message)) => {
            let body = serde_json::json!({
                "ok": false, "error": "caddy_validate_failed", "message": message,
            })
            .to_string();
            (StatusCode::BAD_REQUEST, JSON_HEADERS, body)
        }
        Err(_) => (
            StatusCode::INTERNAL_SERVER_ERROR,
            JSON_HEADERS,
            r#"{"ok":false,"error":"apply_failed"}"#.to_string(),
        ),
    }
}

#[tokio::main]
async fn main() {
    logging::init_from_env();
    let cfg = Arc::new(Config::from_env_and_args());
    interaction::init().expect("WP5 configuration is invalid / WP5 配置无效");
    // Fail closed if neither token nor SHA-256 password is configured.
    // 若管理员令牌与 SHA-256 密码均未配置，则严格拒绝一切登录请求。
    if cfg.admin_token.is_none() && cfg.password_sha256.is_none() {
        crate::log_warn!(
            "警告：IIR_ADMIN_TOKEN / IIR_OTA_ADMIN_TOKEN 与 OPI_WEB_PASSWORD_SHA256 均未设置，登录通道将拒绝一切请求"
        );
    }
    let mode: &'static str = if cfg.fake { "fake" } else { "ros" };
    let store = state::init_global(mode);
    // 控制中枢（许可/手动/锁停/巡逻/导航/环形日志）先于数据源装配。
    safety::init_hub(&cfg);
    crate::log_info!(
        "srv_epoch={} mode={mode} port={}",
        store.snapshot().srv_epoch,
        cfg.port
    );

    // --fake 时启动 FakeEngine 仿真源（20Hz 底盘 / 10Hz 雷达 / 5Hz 相机 /
    // 1Hz 地图 / 5Hz 位姿）；ros 模式启动 /bridge 桥接层与 20Hz 看护装配
    // 任务（蓝图 §3 实线：ROS 2 Bridge 经垫片上报帧）。
    #[path = "fake.rs"]
    mod fake;
    fake::maybe_start(&cfg).await;
    ros::maybe_start(&cfg).await;
    // WiFi/网络信息采集器（ros 模式启动后台任务，fake 模式内部跳过）。
    netinfo::maybe_start(&cfg).await;
    // 音频设备探测（喇叭/板载麦克风挂 es8388 编解码器；同 netinfo，fake 跳过）。
    audio::maybe_start(&cfg).await;
    // 系统占用采集（CPU/GPU/内存/磁盘；同 netinfo，fake 跳过）。
    sysinfo::maybe_start(&cfg).await;

    let mut app = Router::new()
        .route("/", get(index))
        .route("/index.html", get(index))
        .route("/student", get(student_redirect))
        .route("/student/", get(student_redirect))
        .route("/api/auth/verify", post(api_auth_verify))
        .route("/api/state", get(api_state))
        .route("/api/mapping", get(api_mapping_status))
        .route("/api/mapping/start", post(api_mapping_start))
        .route("/api/mapping/stop", post(api_mapping_stop))
        .route("/api/wslog", get(api_wslog))
        .route("/api/settings/prefs", get(api_prefs_get).put(api_prefs_put))
        .route("/api/self-test", post(api_self_test))
        .route("/api/settings/wifi/scan", get(api_wifi_scan))
        .route("/api/settings/network", get(api_network_status))
        .route("/api/settings/wifi/connect", post(api_wifi_connect))
        .route(
            "/api/settings/web",
            axum::routing::put(api_web_settings_put),
        )
        .route("/favicon.ico", get(favicon))
        .route(
            "/styles/tokens.css",
            get(|| async { static_asset(TOKENS_CSS, CSS_TYPE) }),
        )
        .route(
            "/styles/layout.css",
            get(|| async { static_asset(LAYOUT_CSS, CSS_TYPE) }),
        )
        .route(
            "/styles/micro.css",
            get(|| async { static_asset(MICRO_CSS, CSS_TYPE) }),
        )
        .route(
            "/styles/inspection.css",
            get(|| async { static_asset(INSPECTION_CSS, CSS_TYPE) }),
        )
        .route(
            "/styles/ota.css",
            get(|| async { static_asset(OTA_CSS, CSS_TYPE) }),
        )
        .route(
            "/js/app.js",
            get(|| async { static_asset(APP_JS, JS_TYPE) }),
        )
        .route(
            "/js/store.js",
            get(|| async { static_asset(STORE_JS, JS_TYPE) }),
        )
        .route(
            "/js/scheduler.js",
            get(|| async { static_asset(SCHEDULER_JS, JS_TYPE) }),
        )
        .route("/js/ws.js", get(|| async { static_asset(WS_JS, JS_TYPE) }))
        .route(
            "/js/interaction.js",
            get(|| async { static_asset(include_str!("../web/js/interaction.js"), JS_TYPE) }),
        )
        .route(
            "/js/canvas-map.js",
            get(|| async { static_asset(CANVAS_MAP_JS, JS_TYPE) }),
        )
        .route(
            "/js/canvas-radar.js",
            get(|| async { static_asset(CANVAS_RADAR_JS, JS_TYPE) }),
        )
        .route(
            "/js/spotlight.js",
            get(|| async { static_asset(SPOTLIGHT_JS, JS_TYPE) }),
        )
        .route(
            "/js/inspection.js",
            get(|| async { static_asset(INSPECTION_JS, JS_TYPE) }),
        )
        .route(
            "/js/ota.js",
            get(|| async { static_asset(OTA_JS, JS_TYPE) }),
        )
        .route(
            "/js/app-teleop.js",
            get(|| async { static_asset(APP_TELEOP_JS, JS_TYPE) }),
        )
        .route(
            "/js/app-nav-map.js",
            get(|| async { static_asset(APP_NAV_MAP_JS, JS_TYPE) }),
        )
        .route(
            "/js/app-audio.js",
            get(|| async { static_asset(APP_AUDIO_JS, JS_TYPE) }),
        )
        .route(
            "/js/app-status.js",
            get(|| async { static_asset(APP_STATUS_JS, JS_TYPE) }),
        )
        .route(
            "/js/app-settings.js",
            get(|| async { static_asset(APP_SETTINGS_JS, JS_TYPE) }),
        )
        .route(
            "/fonts/HarmonyOSSansSC-Regular.woff2",
            get(|| async { static_bytes(FONT_REGULAR, FONT_TYPE) }),
        )
        .route(
            "/fonts/HarmonyOSSansSC-Medium.woff2",
            get(|| async { static_bytes(FONT_MEDIUM, FONT_TYPE) }),
        )
        .route(
            "/fonts/HarmonyOSSansSC-Bold.woff2",
            get(|| async { static_bytes(FONT_BOLD, FONT_TYPE) }),
        )
        .route("/ws", get(ws_control::endpoint))
        .route("/ws/video", get(ws_video::endpoint));
    // /bridge 两端点仅 ros 模式挂载：fake 模式路由零变化（契约
    // endpointContract：两 endpoint 挂既有 Router，仅 ros 模式暴露）。
    if !cfg.fake {
        app = app.merge(ros::router(&cfg));
    }

    // WP5 is reached through the HTTPS proxy; do not expose its login over HTTP.
    // WP5 通过 HTTPS 代理访问，不通过明文 HTTP 暴露其登录入口。
    let bind_host = if interaction::enabled() {
        "127.0.0.1"
    } else {
        "0.0.0.0"
    };
    let listener = tokio::net::TcpListener::bind((bind_host, cfg.port))
        .await
        .unwrap_or_else(|e| {
            panic!(
                "监听 {bind_host}:{} 失败：{e}（8088 被旧服务占用时用 --port 换端口）",
                cfg.port
            )
        });
    crate::log_info!(
        "C50C Web-Next 监听 http://{bind_host}:{}（Ctrl-C 退出）",
        cfg.port
    );
    axum::serve(listener, app).await.expect("HTTP 服务异常退出");
}

#[cfg(test)]
mod tests {
    use super::*;
    use axum::http::header;

    #[test]
    fn test_extract_verify_token_accepts_bearer_or_json() {
        let mut h = HeaderMap::new();
        h.insert(header::AUTHORIZATION, "Bearer abc-123".parse().unwrap());
        assert_eq!(extract_verify_token(&h, b""), Some("abc-123".to_string()));

        let empty = HeaderMap::new();
        assert_eq!(
            extract_verify_token(&empty, br#"{"token":"body-456"}"#),
            Some("body-456".to_string())
        );
        assert_eq!(extract_verify_token(&empty, br#"{"token":"  "}"#), None);
    }

    #[tokio::test]
    async fn test_student_redirect_points_to_root() {
        let resp = student_redirect().await.into_response();
        assert_eq!(resp.status(), StatusCode::TEMPORARY_REDIRECT);
        assert_eq!(resp.headers().get(header::LOCATION).unwrap(), "/");
    }

    // The global test lock is a std Mutex intentionally held across `.await`;
    // tokio::test uses a single-threaded runtime, so it cannot deadlock and it
    // serializes this global-state test against other modules' tests.
    // 全局测试锁为 std Mutex，故意跨 `.await` 持有；tokio::test 采用单线程
    // 运行时，不会死锁，并让此全局态用例与其他模块用例串行。
    #[tokio::test]
    #[allow(clippy::await_holding_lock)]
    async fn test_api_auth_verify_enforces_token() {
        let _guard = crate::test_support::lock_globals();
        let cfg = Config {
            fake: true,
            port: 0,
            password_sha256: None,
            admin_token: Some("verify-secret".into()),
            bridge_token: None,
            boot_marker: PathBuf::from("/tmp/c50c-main-test-boot"),
        };
        let hub = safety::init_hub(&cfg);
        let prev = {
            let mut ctl = hub.control.lock().unwrap();
            ctl.admin_token.replace("verify-secret".into())
        };

        let mut ok_headers = HeaderMap::new();
        ok_headers.insert(
            header::AUTHORIZATION,
            "Bearer verify-secret".parse().unwrap(),
        );
        let ok_resp = api_auth_verify(ok_headers, Bytes::new())
            .await
            .into_response();
        assert_eq!(ok_resp.status(), StatusCode::OK);

        let bad_resp = api_auth_verify(HeaderMap::new(), Bytes::from_static(br#"{"token":"bad"}"#))
            .await
            .into_response();
        assert_eq!(bad_resp.status(), StatusCode::UNAUTHORIZED);

        let wslog_unauth = api_wslog(HeaderMap::new()).await.into_response();
        assert_eq!(wslog_unauth.status(), StatusCode::UNAUTHORIZED);

        let mut log_headers = HeaderMap::new();
        log_headers.insert(
            header::AUTHORIZATION,
            "Bearer verify-secret".parse().unwrap(),
        );
        let wslog_ok = api_wslog(log_headers).await.into_response();
        assert_eq!(wslog_ok.status(), StatusCode::OK);

        hub.control.lock().unwrap().admin_token = prev;
    }
}
