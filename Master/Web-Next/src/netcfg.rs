//! Network and web-service settings module.
//!
//! Builds and parses `nmcli` invocations, validates Wi-Fi/port parameters, and
//! applies Caddy web settings with validate-then-rollback semantics. Every
//! external command is executed as an argument array (never through a shell)
//! and only after strict whitelist validation, so untrusted input cannot inject
//! commands. Wi-Fi passwords and admin tokens are never logged or echoed.
//!
//! 网络与 Web 服务设置模块。构建/解析 `nmcli` 调用、校验 Wi-Fi 与端口参数，并以
//! “先校验后回滚”语义应用 Caddy Web 设置。所有外部命令均以参数数组执行（绝不经过
//! shell）且仅在校验通过后运行，杜绝命令注入。Wi-Fi 密码与管理员令牌绝不落日志或回显。

use std::path::PathBuf;
use std::process::Command;

use axum::http::StatusCode;
use serde::{Deserialize, Serialize};

/// `nmcli` executable, overridable via `IIR_NMCLI_BIN`.
/// `nmcli` 可执行路径，可用 `IIR_NMCLI_BIN` 覆盖。
pub fn nmcli_bin() -> String {
    std::env::var("IIR_NMCLI_BIN")
        .ok()
        .filter(|v| !v.trim().is_empty())
        .unwrap_or_else(|| "nmcli".to_string())
}

/// Deploy directory holding the `Caddyfile`, overridable via `IIR_DEPLOY_DIR`.
/// 存放 `Caddyfile` 的部署目录，可用 `IIR_DEPLOY_DIR` 覆盖。
fn deploy_dir() -> String {
    std::env::var("IIR_DEPLOY_DIR")
        .ok()
        .filter(|v| !v.trim().is_empty())
        .unwrap_or_else(|| "deploy".to_string())
}

/// `Caddy` executable, overridable via `IIR_CADDY_BIN`.
/// `Caddy` 可执行路径，可用 `IIR_CADDY_BIN` 覆盖。
fn caddy_bin() -> String {
    std::env::var("IIR_CADDY_BIN")
        .ok()
        .filter(|v| !v.trim().is_empty())
        .unwrap_or_else(|| "caddy".to_string())
}

// ---------------------------------------------------------------------------
// Wi-Fi scan
// ---------------------------------------------------------------------------

/// Fixed argument vector for listing nearby Wi-Fi networks.
/// 列出附近 Wi-Fi 网络的固定参数数组。
pub fn build_scan_args() -> Vec<String> {
    [
        "-t",
        "-f",
        "SSID,SIGNAL,SECURITY,IN-USE",
        "dev",
        "wifi",
        "list",
    ]
    .iter()
    .map(|s| s.to_string())
    .collect()
}

/// One scanned Wi-Fi network entry.
/// 单个扫描到的 Wi-Fi 网络条目。
#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct WifiScanEntry {
    pub ssid: String,
    pub signal: i32,
    pub security: String,
    pub in_use: bool,
}

/// Split one `nmcli -t` line honoring backslash escapes for `:` and `\`.
/// 按反斜杠转义规则拆分一行 `nmcli -t` 输出（`:` 与 `\\` 被转义）。
fn split_tty_line(line: &str) -> Vec<String> {
    let mut fields = Vec::new();
    let mut cur = String::new();
    let mut chars = line.chars();
    while let Some(c) = chars.next() {
        match c {
            '\\' => {
                if let Some(n) = chars.next() {
                    cur.push(n);
                }
            }
            ':' => {
                fields.push(std::mem::take(&mut cur));
            }
            _ => cur.push(c),
        }
    }
    fields.push(cur);
    fields
}

/// Parse `nmcli -t -f SSID,SIGNAL,SECURITY,IN-USE dev wifi list` stdout.
/// 解析 `nmcli -t -f SSID,SIGNAL,SECURITY,IN-USE dev wifi list` 的标准输出。
pub fn parse_scan(stdout: &str) -> Vec<WifiScanEntry> {
    let mut entries = Vec::new();
    for line in stdout.lines() {
        if line.trim().is_empty() {
            continue;
        }
        let fields = split_tty_line(line);
        if fields.len() < 4 {
            continue;
        }
        let ssid = fields[0].clone();
        // Skip hidden networks (empty SSID): they cannot be selected by name.
        // 跳过隐藏网络（空 SSID）：无法按名称选择。
        if ssid.is_empty() {
            continue;
        }
        let signal = fields[1].trim().parse::<i32>().unwrap_or(0);
        let security = fields[2].clone();
        let in_use = fields[3].trim() == "*";
        entries.push(WifiScanEntry {
            ssid,
            signal,
            security,
            in_use,
        });
    }
    entries
}

/// Execute a Wi-Fi scan and parse the result.
/// 执行 Wi-Fi 扫描并解析结果。
pub fn scan_wifi() -> Result<Vec<WifiScanEntry>, String> {
    let output = Command::new(nmcli_bin())
        .args(build_scan_args())
        .output()
        .map_err(|_| "nmcli_failed".to_string())?;
    if !output.status.success() {
        return Err(sanitize_stderr(&output.stderr));
    }
    Ok(parse_scan(&String::from_utf8_lossy(&output.stdout)))
}

// ---------------------------------------------------------------------------
// Network status
// ---------------------------------------------------------------------------

/// Fixed argument vector for reading connection state / IPv4 / gateway / DNS.
/// 读取连接状态 / IPv4 / 网关 / DNS 的固定参数数组。
pub fn build_network_args() -> Vec<String> {
    [
        "-t",
        "-f",
        "GENERAL.STATE,IP4.ADDRESS,IP4.GATEWAY,IP4.DNS,DHCP4.OPTION",
        "device",
        "show",
    ]
    .iter()
    .map(|s| s.to_string())
    .collect()
}

/// Current network status snapshot.
/// 当前网络状态快照。
#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct NetworkStatus {
    pub state: String,
    pub ipv4: Option<String>,
    pub gateway: Option<String>,
    pub dns: Vec<String>,
    pub mode: String,
}

/// Extract the human-readable state from `100 (connected)`-style values.
/// 从 `100 (connected)` 形式的值中提取可读状态。
fn parse_state(value: &str) -> String {
    if let (Some(start), Some(end)) = (value.find('('), value.find(')')) {
        if start < end {
            return value[start + 1..end].trim().to_string();
        }
    }
    value.trim().to_string()
}

/// Parse `nmcli device show` stdout into a `NetworkStatus`.
/// 解析 `nmcli device show` 标准输出为 `NetworkStatus`。
pub fn parse_network_status(stdout: &str) -> NetworkStatus {
    let mut state = "unknown".to_string();
    let mut ipv4: Option<String> = None;
    let mut gateway: Option<String> = None;
    let mut dns: Vec<String> = Vec::new();
    let mut has_address = false;
    let mut saw_dhcp = false;
    for line in stdout.lines() {
        let Some((key, value)) = line.split_once(':') else {
            continue;
        };
        match key {
            "GENERAL.STATE" => state = parse_state(value),
            "IP4.GATEWAY" => gateway = Some(value.trim().to_string()),
            k if k.starts_with("IP4.ADDRESS") => {
                has_address = true;
                if ipv4.is_none() {
                    ipv4 = Some(value.trim().to_string());
                }
            }
            k if k.starts_with("IP4.DNS") => dns.push(value.trim().to_string()),
            k if k.starts_with("DHCP4.OPTION") => saw_dhcp = true,
            _ => {}
        }
    }
    let mode = if saw_dhcp {
        "dhcp".to_string()
    } else if has_address {
        "static".to_string()
    } else {
        "unknown".to_string()
    };
    NetworkStatus {
        state,
        ipv4,
        gateway,
        dns,
        mode,
    }
}

/// Execute a network status query.
/// 执行网络状态查询。
pub fn network_status() -> Result<NetworkStatus, String> {
    let output = Command::new(nmcli_bin())
        .args(build_network_args())
        .output()
        .map_err(|_| "nmcli_failed".to_string())?;
    if !output.status.success() {
        return Err(sanitize_stderr(&output.stderr));
    }
    Ok(parse_network_status(&String::from_utf8_lossy(
        &output.stdout,
    )))
}

// ---------------------------------------------------------------------------
// Wi-Fi connect
// ---------------------------------------------------------------------------

/// Parameters for connecting to a Wi-Fi network.
/// 连接 Wi-Fi 网络的参数。
#[derive(Debug, Clone, Deserialize)]
pub struct ConnectParams {
    pub ssid: String,
    pub password: String,
    pub ip_cidr: Option<String>,
    pub gateway: Option<String>,
    pub dns: Option<String>,
}

/// True when `s` contains any ASCII/Unicode control character.
/// `s` 含任意控制字符时返回真。
fn has_control_chars(s: &str) -> bool {
    s.chars().any(|c| c.is_control())
}

/// Validate a dotted-quad IPv4 address.
/// 校验点分十进制 IPv4 地址。
fn is_ipv4(s: &str) -> bool {
    let parts: Vec<&str> = s.split('.').collect();
    parts.len() == 4
        && parts
            .iter()
            .all(|p| !p.is_empty() && p.len() <= 3 && p.parse::<u8>().is_ok())
}

/// Validate `a.b.c.d/nn` CIDR notation.
/// 校验 `a.b.c.d/nn` CIDR 表示法。
fn is_ipv4_cidr(s: &str) -> bool {
    let Some((addr, prefix)) = s.split_once('/') else {
        return false;
    };
    is_ipv4(addr) && prefix.parse::<u8>().is_ok_and(|p| p <= 32)
}

/// Validate Wi-Fi connection parameters against the whitelist rules.
/// 按白名单规则校验 Wi-Fi 连接参数。
pub fn validate_connect(p: &ConnectParams) -> Result<(), String> {
    if p.ssid.is_empty()
        || p.ssid.chars().count() > 64
        || p.ssid.starts_with('-')
        || has_control_chars(&p.ssid)
    {
        return Err("invalid_ssid".to_string());
    }
    if p.password.chars().count() > 128 || has_control_chars(&p.password) {
        return Err("invalid_password".to_string());
    }
    if let Some(ip) = p.ip_cidr.as_deref().filter(|s| !s.is_empty()) {
        if !is_ipv4_cidr(ip) {
            return Err("invalid_ip".to_string());
        }
    }
    if let Some(gw) = p.gateway.as_deref().filter(|s| !s.is_empty()) {
        if !is_ipv4(gw) {
            return Err("invalid_gateway".to_string());
        }
    }
    if let Some(dns) = p.dns.as_deref().filter(|s| !s.is_empty()) {
        if !is_ipv4(dns) {
            return Err("invalid_dns".to_string());
        }
    }
    Ok(())
}

/// Build the `nmcli` argument array for connecting (never through a shell).
/// 构建连接所用的 `nmcli` 参数数组（绝不经过 shell）。
pub fn build_connect_args(p: &ConnectParams) -> Vec<String> {
    let mut args: Vec<String> = vec![
        "dev".into(),
        "wifi".into(),
        "connect".into(),
        p.ssid.clone(),
        "password".into(),
        p.password.clone(),
    ];
    if let Some(ip) = p.ip_cidr.as_deref().filter(|s| !s.is_empty()) {
        args.push("ip4".into());
        args.push(ip.to_string());
    }
    if let Some(gw) = p.gateway.as_deref().filter(|s| !s.is_empty()) {
        args.push("gw4".into());
        args.push(gw.to_string());
    }
    if let Some(dns) = p.dns.as_deref().filter(|s| !s.is_empty()) {
        args.push("ipv4.dns".into());
        args.push(dns.to_string());
    }
    args
}

/// Execute a Wi-Fi connection; the password never enters the returned error.
/// 执行 Wi-Fi 连接；密码绝不会进入返回的错误信息。
pub fn connect_wifi(p: &ConnectParams) -> Result<(), String> {
    let output = Command::new(nmcli_bin())
        .args(build_connect_args(p))
        .output()
        .map_err(|_| "nmcli_failed".to_string())?;
    if output.status.success() {
        Ok(())
    } else {
        // Do not surface stderr verbatim: keep any accidental echo of arguments
        // (including the password) out of responses and logs.
        // 不原样回传 stderr：避免任何意外回显的参数（含密码）进入响应与日志。
        Err("nmcli_failed".to_string())
    }
}

// ---------------------------------------------------------------------------
// Web port / HTTPS settings
// ---------------------------------------------------------------------------

/// Validate the externally-facing Caddy port range.
/// 校验 Caddy 对外端口范围。
pub fn validate_web_port(port: u16) -> Result<(), String> {
    if (1024..=65535).contains(&port) {
        Ok(())
    } else {
        Err("invalid_web_port".to_string())
    }
}

/// Truncate and flatten stderr into a single safe line.
/// 将 stderr 截断并压平为单行安全文本。
fn sanitize_stderr(stderr: &[u8]) -> String {
    let text = String::from_utf8_lossy(stderr);
    let flat = text.split_whitespace().collect::<Vec<_>>().join(" ");
    flat.chars().take(400).collect()
}

/// Validate the Caddyfile, optionally injecting the candidate web env values.
/// 校验 Caddyfile，可选注入候选 Web 环境变量。
pub fn caddy_validate_with(web_port: Option<u16>, force_https: Option<bool>) -> Result<(), String> {
    let config = format!("{}/Caddyfile", deploy_dir());
    let mut cmd = Command::new(caddy_bin());
    cmd.args([
        "validate",
        "--config",
        config.as_str(),
        "--adapter",
        "caddyfile",
    ]);
    if let Some(port) = web_port {
        cmd.env("IIR_WEB_PORT", port.to_string());
    }
    if let Some(force) = force_https {
        cmd.env("IIR_FORCE_HTTPS", if force { "1" } else { "0" });
    }
    let output = cmd
        .output()
        .map_err(|_| "caddy_validate_failed".to_string())?;
    if output.status.success() {
        Ok(())
    } else {
        Err(sanitize_stderr(&output.stderr))
    }
}

/// Validate the Caddyfile using the current process environment.
/// 使用当前进程环境校验 Caddyfile。
#[allow(dead_code)] // Contract C-NET-SETTINGS@1 surface; used by callers that inject env.
pub fn caddy_validate() -> Result<(), String> {
    caddy_validate_with(None, None)
}

/// Best-effort reload of the user-level HTTPS service (never panics).
/// 尽力重载用户级 HTTPS 服务（永不 panic）。
pub fn reload_https() {
    let status = Command::new("systemctl")
        .args(["--user", "reload", "iir-https.service"])
        .status();
    match status {
        Ok(s) if s.success() => crate::log_info!("iir-https.service 重载完成"),
        _ => crate::log_warn!("iir-https.service 重载失败（已记录，不改变已返回结果）"),
    }
}

/// Path of the Caddy environment file, overridable via `IIR_ENV_FILE`.
/// Caddy 环境文件路径，可用 `IIR_ENV_FILE` 覆盖。
fn env_file_path() -> PathBuf {
    std::env::var("IIR_ENV_FILE")
        .ok()
        .filter(|v| !v.trim().is_empty())
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            let home = std::env::var("HOME").unwrap_or_default();
            PathBuf::from(home).join(".config/iir/wp5.env")
        })
}

/// Previous environment lines captured before a web-settings write, for rollback.
/// Web 设置写入前捕获的旧环境行，用于回滚。
pub struct WebEnvBackup {
    path: PathBuf,
    old_port: Option<String>,
    old_force: Option<String>,
}

/// Replace (or append) one `key=value` line, returning the previous full line.
/// 替换（或追加）一行 `key=value`，返回先前的完整行。
fn set_line(lines: &mut Vec<String>, key: &str, value: &str) -> Option<String> {
    let prefix = format!("{key}=");
    let new_line = format!("{key}={value}");
    for line in lines.iter_mut() {
        if line.starts_with(&prefix) {
            let old = std::mem::replace(line, new_line);
            return Some(old);
        }
    }
    lines.push(new_line);
    None
}

/// Atomically write the environment file (temp file + rename).
/// 原子写入环境文件（临时文件 + rename）。
fn write_env_file(path: &PathBuf, lines: &[String]) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent).map_err(|_| "env_write_failed".to_string())?;
        }
    }
    let tmp = path.with_extension("tmp");
    let mut content = lines.join("\n");
    content.push('\n');
    {
        use std::io::Write;
        let mut file = std::fs::File::create(&tmp).map_err(|_| "env_write_failed".to_string())?;
        file.write_all(content.as_bytes())
            .map_err(|_| "env_write_failed".to_string())?;
        file.sync_all()
            .map_err(|_| "env_write_failed".to_string())?;
    }
    std::fs::rename(&tmp, path).map_err(|_| "env_write_failed".to_string())
}

/// Write `IIR_WEB_PORT` / `IIR_FORCE_HTTPS` to the env file, capturing old lines.
/// 将 `IIR_WEB_PORT` / `IIR_FORCE_HTTPS` 写入环境文件，并捕获旧行。
pub fn apply_web_env(web_port: u16, force_https: bool) -> Result<WebEnvBackup, String> {
    let path = env_file_path();
    let text = std::fs::read_to_string(&path).unwrap_or_default();
    let mut lines: Vec<String> = text.lines().map(|l| l.to_string()).collect();
    let old_port = set_line(&mut lines, "IIR_WEB_PORT", &web_port.to_string());
    let old_force = set_line(
        &mut lines,
        "IIR_FORCE_HTTPS",
        if force_https { "1" } else { "0" },
    );
    write_env_file(&path, &lines)?;
    Ok(WebEnvBackup {
        path,
        old_port,
        old_force,
    })
}

/// Restore the environment lines captured by `apply_web_env` (best-effort).
/// 恢复 `apply_web_env` 捕获的环境行（尽力而为）。
pub fn rollback_web_env(backup: &WebEnvBackup) -> Result<(), String> {
    let text = std::fs::read_to_string(&backup.path).unwrap_or_default();
    let mut lines: Vec<String> = text.lines().map(|l| l.to_string()).collect();
    restore_line(&mut lines, "IIR_WEB_PORT", backup.old_port.as_deref());
    restore_line(&mut lines, "IIR_FORCE_HTTPS", backup.old_force.as_deref());
    write_env_file(&backup.path, &lines)
}

/// Restore a single line: replace when a previous line exists, drop otherwise.
/// 恢复单行：有旧行则替换，否则删除。
fn restore_line(lines: &mut Vec<String>, key: &str, old: Option<&str>) {
    let prefix = format!("{key}=");
    match old {
        Some(prev) => {
            for line in lines.iter_mut() {
                if line.starts_with(&prefix) {
                    *line = prev.to_string();
                    return;
                }
            }
            lines.push(prev.to_string());
        }
        None => {
            lines.retain(|line| !line.starts_with(&prefix));
        }
    }
}
// ---------------------------------------------------------------------------
// Async HTTP-facing helpers (thin axum glue kept out of main.rs).
// 面向 HTTP 的异步辅助（薄 axum 胶水，置于 main.rs 之外以控制其行数）。
// ---------------------------------------------------------------------------

/// Outcome of applying a web-settings change.
/// 应用 Web 设置变更的结果。
pub enum WebApplyError {
    InvalidPort,
    PrefsWrite,
    EnvWrite,
    CaddyValidate(String),
}

/// Restore the full prefs snapshot after a failed web-settings apply.
/// Web 设置应用失败后恢复完整偏好快照。
fn restore_prefs(old: &crate::prefs::Prefs) {
    let _ = crate::prefs::global().update(crate::prefs::PrefsPatch {
        manual_steer_invert: Some(old.manual_steer_invert),
        camera_rotation_deg: Some(old.camera_rotation_deg),
        rtsp_publish_url: Some(old.rtsp_publish_url.clone()),
        web_port: Some(old.web_port),
        force_https: Some(old.force_https),
    });
}

/// Validate, persist prefs + Caddy env, validate Caddy, and schedule a delayed
/// reload; on any failure roll back prefs and env so they stay consistent.
/// 校验、持久化偏好与 Caddy 环境、校验 Caddy，并调度延迟重载；失败时回滚偏好与
/// 环境，保证二者一致。
pub async fn apply_web_settings(web_port: u16, force_https: bool) -> Result<(), WebApplyError> {
    if validate_web_port(web_port).is_err() {
        return Err(WebApplyError::InvalidPort);
    }
    let old = crate::prefs::global().snapshot();
    let patch = crate::prefs::PrefsPatch {
        manual_steer_invert: None,
        camera_rotation_deg: None,
        rtsp_publish_url: None,
        web_port: Some(web_port),
        force_https: Some(force_https),
    };
    if crate::prefs::global().update(patch).is_err() {
        return Err(WebApplyError::PrefsWrite);
    }
    let backup = match apply_web_env(web_port, force_https) {
        Ok(b) => b,
        Err(_) => {
            restore_prefs(&old);
            return Err(WebApplyError::EnvWrite);
        }
    };
    if let Err(message) = caddy_validate_with(Some(web_port), Some(force_https)) {
        let _ = rollback_web_env(&backup);
        restore_prefs(&old);
        return Err(WebApplyError::CaddyValidate(message));
    }
    // Reload after the response so the current connection is not dropped mid-call.
    // 在响应后延迟重载，避免当前连接在调用中途被断开。
    tokio::spawn(async move {
        tokio::time::sleep(std::time::Duration::from_secs(2)).await;
        reload_https();
    });
    Ok(())
}

/// Run a Wi-Fi scan and render the JSON response.
/// 执行 Wi-Fi 扫描并构造 JSON 响应。
pub async fn api_scan() -> (StatusCode, String) {
    match tokio::task::spawn_blocking(scan_wifi).await {
        Ok(Ok(networks)) => (
            StatusCode::OK,
            serde_json::json!({ "ok": true, "networks": networks }).to_string(),
        ),
        Ok(Err(message)) => (
            StatusCode::INTERNAL_SERVER_ERROR,
            serde_json::json!({ "ok": false, "error": "nmcli_failed", "message": message })
                .to_string(),
        ),
        Err(_) => (
            StatusCode::INTERNAL_SERVER_ERROR,
            r#"{"ok":false,"error":"nmcli_failed"}"#.to_string(),
        ),
    }
}

/// Run a network status query and render the JSON response.
/// 执行网络状态查询并构造 JSON 响应。
pub async fn api_network() -> (StatusCode, String) {
    match tokio::task::spawn_blocking(network_status).await {
        Ok(Ok(network)) => (
            StatusCode::OK,
            serde_json::json!({ "ok": true, "network": network }).to_string(),
        ),
        Ok(Err(message)) => (
            StatusCode::INTERNAL_SERVER_ERROR,
            serde_json::json!({ "ok": false, "error": "nmcli_failed", "message": message })
                .to_string(),
        ),
        Err(_) => (
            StatusCode::INTERNAL_SERVER_ERROR,
            r#"{"ok":false,"error":"nmcli_failed"}"#.to_string(),
        ),
    }
}

/// Validate and connect to a Wi-Fi network, rendering the JSON response.
/// The password never appears in the response body.
/// 校验并连接 Wi-Fi 网络，构造 JSON 响应。密码绝不出现于响应体。
pub async fn api_connect(params: &ConnectParams) -> (StatusCode, String) {
    if let Err(code) = validate_connect(params) {
        return (
            StatusCode::BAD_REQUEST,
            serde_json::json!({ "ok": false, "error": code }).to_string(),
        );
    }
    let owned = params.clone();
    match tokio::task::spawn_blocking(move || connect_wifi(&owned)).await {
        Ok(Ok(())) => (StatusCode::OK, r#"{"ok":true}"#.to_string()),
        Ok(Err(message)) => (
            StatusCode::INTERNAL_SERVER_ERROR,
            serde_json::json!({ "ok": false, "error": message }).to_string(),
        ),
        Err(_) => (
            StatusCode::INTERNAL_SERVER_ERROR,
            r#"{"ok":false,"error":"nmcli_failed"}"#.to_string(),
        ),
    }
}
#[cfg(test)]
mod tests {
    use super::*;

    fn cp(
        ssid: &str,
        password: &str,
        ip: Option<&str>,
        gw: Option<&str>,
        dns: Option<&str>,
    ) -> ConnectParams {
        ConnectParams {
            ssid: ssid.into(),
            password: password.into(),
            ip_cidr: ip.map(str::to_string),
            gateway: gw.map(str::to_string),
            dns: dns.map(str::to_string),
        }
    }

    #[test]
    fn build_scan_args_is_fixed_whitelist() {
        let expected: Vec<String> = [
            "-t",
            "-f",
            "SSID,SIGNAL,SECURITY,IN-USE",
            "dev",
            "wifi",
            "list",
        ]
        .iter()
        .map(|s| s.to_string())
        .collect();
        assert_eq!(build_scan_args(), expected);
    }

    #[test]
    fn parse_scan_handles_escapes_hidden_and_malformed() {
        let stdout = "HomeNet:70:WPA2:*\n\
Caf\u{e9}\\:Guest:55:WPA2:\n\
:40:open:\n\
Broken:only3\n\
Office:abc:WPA3:\n";
        let entries = parse_scan(stdout);
        assert_eq!(entries.len(), 3, "hidden and malformed lines are skipped");
        assert_eq!(entries[0].ssid, "HomeNet");
        assert_eq!(entries[0].signal, 70);
        assert_eq!(entries[0].security, "WPA2");
        assert!(entries[0].in_use);
        assert_eq!(
            entries[1].ssid, "Caf\u{e9}:Guest",
            "escaped colon unescaped"
        );
        assert!(!entries[1].in_use);
        assert_eq!(entries[2].ssid, "Office");
        assert_eq!(entries[2].signal, 0, "unparsable signal falls back to 0");
    }

    #[test]
    fn build_network_args_is_fixed() {
        let expected: Vec<String> = [
            "-t",
            "-f",
            "GENERAL.STATE,IP4.ADDRESS,IP4.GATEWAY,IP4.DNS,DHCP4.OPTION",
            "device",
            "show",
        ]
        .iter()
        .map(|s| s.to_string())
        .collect();
        assert_eq!(build_network_args(), expected);
    }

    #[test]
    fn parse_network_status_full_dhcp() {
        let out = "GENERAL.STATE:100 (connected)\n\
IP4.ADDRESS[1]:192.168.1.20/24\n\
IP4.GATEWAY:192.168.1.1\n\
IP4.DNS[1]:192.168.1.1\n\
IP4.DNS[2]:8.8.8.8\n\
DHCP4.OPTION[1]:dhcp_server_identifier = 192.168.1.1\n";
        let status = parse_network_status(out);
        assert_eq!(status.state, "connected");
        assert_eq!(status.ipv4.as_deref(), Some("192.168.1.20/24"));
        assert_eq!(status.gateway.as_deref(), Some("192.168.1.1"));
        assert_eq!(
            status.dns,
            vec!["192.168.1.1".to_string(), "8.8.8.8".to_string()]
        );
        assert_eq!(status.mode, "dhcp");
    }

    #[test]
    fn parse_network_status_static_and_unknown() {
        let stat = "GENERAL.STATE:100 (connected)\n\
IP4.ADDRESS[1]:10.0.0.5/24\n\
IP4.GATEWAY:10.0.0.1\n";
        let status = parse_network_status(stat);
        assert_eq!(status.mode, "static");
        assert_eq!(status.ipv4.as_deref(), Some("10.0.0.5/24"));

        let empty = parse_network_status("");
        assert_eq!(empty.mode, "unknown");
        assert_eq!(empty.state, "unknown");
        assert!(empty.ipv4.is_none());
        assert!(empty.dns.is_empty());
    }

    #[test]
    fn validate_connect_accepts_valid_and_rejects_injection() {
        assert!(validate_connect(&cp("HomeNet", "s3cret", None, None, None)).is_ok());
        assert!(
            validate_connect(&cp(
                "HomeNet",
                "",
                Some("192.168.1.10/24"),
                Some("192.168.1.1"),
                Some("8.8.8.8")
            ))
            .is_ok()
        );
        let exactly_64 = "a".repeat(64);
        assert!(validate_connect(&cp(&exactly_64, "x", None, None, None)).is_ok());

        assert_eq!(
            validate_connect(&cp("", "x", None, None, None)).unwrap_err(),
            "invalid_ssid"
        );
        assert_eq!(
            validate_connect(&cp("-evil", "x", None, None, None)).unwrap_err(),
            "invalid_ssid"
        );
        assert_eq!(
            validate_connect(&cp("bad\nssid", "x", None, None, None)).unwrap_err(),
            "invalid_ssid"
        );
        let too_long = "a".repeat(65);
        assert_eq!(
            validate_connect(&cp(&too_long, "x", None, None, None)).unwrap_err(),
            "invalid_ssid"
        );

        let long_pw = "p".repeat(129);
        assert_eq!(
            validate_connect(&cp("ok", &long_pw, None, None, None)).unwrap_err(),
            "invalid_password"
        );
        assert_eq!(
            validate_connect(&cp("ok", "p\tq", None, None, None)).unwrap_err(),
            "invalid_password"
        );

        assert_eq!(
            validate_connect(&cp("ok", "p", Some("192.168.1.10"), None, None)).unwrap_err(),
            "invalid_ip"
        );
        assert_eq!(
            validate_connect(&cp("ok", "p", Some("192.168.1.10/40"), None, None)).unwrap_err(),
            "invalid_ip"
        );
        assert_eq!(
            validate_connect(&cp("ok", "p", None, Some("999.1.1.1"), None)).unwrap_err(),
            "invalid_gateway"
        );
        assert_eq!(
            validate_connect(&cp("ok", "p", None, None, Some("not-an-ip"))).unwrap_err(),
            "invalid_dns"
        );
    }

    #[test]
    fn build_connect_args_uses_non_shell_array() {
        let minimal: Vec<String> = ["dev", "wifi", "connect", "HomeNet", "password", "pw"]
            .iter()
            .map(|s| s.to_string())
            .collect();
        assert_eq!(
            build_connect_args(&cp("HomeNet", "pw", None, None, None)),
            minimal
        );

        let full: Vec<String> = [
            "dev",
            "wifi",
            "connect",
            "Home",
            "password",
            "pw",
            "ip4",
            "192.168.1.10/24",
            "gw4",
            "192.168.1.1",
            "ipv4.dns",
            "8.8.8.8",
        ]
        .iter()
        .map(|s| s.to_string())
        .collect();
        assert_eq!(
            build_connect_args(&cp(
                "Home",
                "pw",
                Some("192.168.1.10/24"),
                Some("192.168.1.1"),
                Some("8.8.8.8")
            )),
            full
        );

        // Empty optional strings are omitted from the argument array.
        let empty_opts: Vec<String> = ["dev", "wifi", "connect", "H", "password", "p"]
            .iter()
            .map(|s| s.to_string())
            .collect();
        assert_eq!(
            build_connect_args(&cp("H", "p", Some(""), Some(""), Some(""))),
            empty_opts
        );
    }

    #[test]
    fn validate_web_port_range() {
        assert!(validate_web_port(1024).is_ok());
        assert!(validate_web_port(8443).is_ok());
        assert!(validate_web_port(65535).is_ok());
        assert_eq!(validate_web_port(1023).unwrap_err(), "invalid_web_port");
        assert_eq!(validate_web_port(0).unwrap_err(), "invalid_web_port");
    }

    #[test]
    fn set_and_restore_env_lines() {
        let mut lines = vec!["IIR_WEB_PORT=8443".to_string(), "OTHER=1".to_string()];
        let old = set_line(&mut lines, "IIR_WEB_PORT", "9000");
        assert_eq!(old.as_deref(), Some("IIR_WEB_PORT=8443"));
        assert!(lines.contains(&"IIR_WEB_PORT=9000".to_string()));

        // Append when the key is absent.
        assert_eq!(set_line(&mut lines, "IIR_FORCE_HTTPS", "0"), None);
        assert!(lines.contains(&"IIR_FORCE_HTTPS=0".to_string()));

        // Restore an existing key, and drop one whose previous line was absent.
        restore_line(&mut lines, "IIR_WEB_PORT", Some("IIR_WEB_PORT=8443"));
        assert!(lines.contains(&"IIR_WEB_PORT=8443".to_string()));
        restore_line(&mut lines, "IIR_FORCE_HTTPS", None);
        assert!(!lines.iter().any(|l| l.starts_with("IIR_FORCE_HTTPS=")));
    }

    #[test]
    fn sanitize_stderr_flattens_and_truncates() {
        assert_eq!(
            sanitize_stderr(b"error:\n  bad\tthing "),
            "error: bad thing"
        );
        let long = "x".repeat(500);
        assert_eq!(sanitize_stderr(long.as_bytes()).chars().count(), 400);
    }

    /// Exercise the env-dependent web/nmcli/caddy paths end to end using
    /// temporary overrides and deliberately missing binaries (error branches).
    /// 使用临时环境覆盖与故意缺失的可执行文件，端到端覆盖依赖环境的
    /// Web/nmcli/caddy 路径（错误分支）。
    #[tokio::test]
    #[allow(clippy::await_holding_lock)]
    async fn env_dependent_web_paths_roundtrip() {
        let _guard = crate::test_support::lock_globals();
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let tmp = std::env::temp_dir().join(format!("iir_netcfg_{}_{}", std::process::id(), nanos));
        std::fs::create_dir_all(&tmp).unwrap();
        let env_file = tmp.join("wp5.env");
        let bad = "/nonexistent/iir-nonexistent-bin";
        // SAFETY: guarded by the process-wide test lock and this test is the
        // only one mutating these vars, so no concurrent env reader races.
        // 安全性：由进程级测试锁保护，且本用例是唯一修改这些变量的测试。
        unsafe {
            std::env::set_var("IIR_ENV_FILE", &env_file);
            std::env::set_var("IIR_CADDY_BIN", bad);
            std::env::set_var("IIR_NMCLI_BIN", bad);
            std::env::set_var("IIR_DEPLOY_DIR", &tmp);
        }

        // Executable/path overrides are honored.
        assert_eq!(nmcli_bin(), bad);

        // Apply then roll back env lines through the real file path.
        let _backup = apply_web_env(9000, false).expect("apply env");
        let text = std::fs::read_to_string(&env_file).unwrap();
        assert!(text.contains("IIR_WEB_PORT=9000"));
        assert!(text.contains("IIR_FORCE_HTTPS=0"));

        let backup2 = apply_web_env(8443, true).expect("apply env second");
        let text2 = std::fs::read_to_string(&env_file).unwrap();
        assert!(text2.contains("IIR_WEB_PORT=8443"));
        assert!(text2.contains("IIR_FORCE_HTTPS=1"));

        rollback_web_env(&backup2).expect("rollback env");
        let text3 = std::fs::read_to_string(&env_file).unwrap();
        assert!(text3.contains("IIR_WEB_PORT=9000"));
        assert!(text3.contains("IIR_FORCE_HTTPS=0"));

        // caddy validate fails with a missing binary, surfacing an error.
        assert!(caddy_validate().is_err());
        assert!(caddy_validate_with(Some(9000), Some(true)).is_err());

        // nmcli-backed helpers fail cleanly without leaking the password.
        assert!(scan_wifi().is_err());
        assert!(network_status().is_err());
        assert_eq!(
            connect_wifi(&cp("Home", "secret-pw", None, None, None)).unwrap_err(),
            "nmcli_failed"
        );

        // Async API wrappers surface failures as 500 without echoing secrets.
        let (scan_status, scan_body) = api_scan().await;
        assert_eq!(scan_status, StatusCode::INTERNAL_SERVER_ERROR);
        assert!(scan_body.contains("nmcli_failed"));

        let (net_status, _net_body) = api_network().await;
        assert_eq!(net_status, StatusCode::INTERNAL_SERVER_ERROR);

        let (conn_status, conn_body) =
            api_connect(&cp("Home", "secret-pw", None, None, None)).await;
        assert_eq!(conn_status, StatusCode::INTERNAL_SERVER_ERROR);
        assert!(!conn_body.contains("secret-pw"), "password must not leak");

        // Invalid connect params are rejected before any command runs.
        let (bad_status, bad_body) = api_connect(&cp("", "", None, None, None)).await;
        assert_eq!(bad_status, StatusCode::BAD_REQUEST);
        assert!(bad_body.contains("invalid_ssid"));

        unsafe {
            std::env::remove_var("IIR_ENV_FILE");
            std::env::remove_var("IIR_CADDY_BIN");
            std::env::remove_var("IIR_NMCLI_BIN");
            std::env::remove_var("IIR_DEPLOY_DIR");
        }
        let _ = std::fs::remove_dir_all(&tmp);
    }
}
