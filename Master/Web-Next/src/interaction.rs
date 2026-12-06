//! Proxy authenticated WP5 signaling to the loopback audio service.
//! 将已鉴权的 WP5 信令代理到本机音频服务。

use std::sync::OnceLock;
use std::time::Duration;

use axum::body::Bytes;
use axum::http::{HeaderMap, Method, Request};
use http_body_util::{BodyExt, Full, Limited};
use hyper_util::client::legacy::{Client, connect::HttpConnector};
use hyper_util::rt::TokioExecutor;
use serde_json::{Value, json};

struct Service {
    token: String,
    origin: String,
    epoch: u64,
    client: Client<HttpConnector, Full<Bytes>>,
}

static SERVICE: OnceLock<Service> = OnceLock::new();

#[derive(Debug)]
pub struct ServiceError {
    pub message: String,
    pub outcome_unknown: bool,
}

impl From<String> for ServiceError {
    fn from(message: String) -> Self {
        Self {
            message,
            outcome_unknown: true,
        }
    }
}

/// Enable WP5 only with an explicit token and browser origin.
/// 仅在显式提供令牌与浏览器来源时启用 WP5。
pub fn init() -> Result<(), String> {
    let Some(token) = std::env::var_os("IIR_INTERACTION_TOKEN") else {
        return Ok(());
    };
    let token = token
        .into_string()
        .map_err(|_| "IIR_INTERACTION_TOKEN must be UTF-8")?;
    let origin = std::env::var("IIR_WEB_ORIGIN").map_err(|_| "IIR_WEB_ORIGIN is required")?;
    if token.is_empty() || token.chars().any(char::is_control) {
        return Err("IIR_INTERACTION_TOKEN is invalid".into());
    }
    let uri = origin
        .parse::<axum::http::Uri>()
        .map_err(|e| e.to_string())?;
    if uri.scheme_str() != Some("https")
        || uri.authority().is_none()
        || uri.path_and_query().is_some_and(|p| p.as_str() != "/")
        || origin.ends_with('/')
    {
        return Err("IIR_WEB_ORIGIN must be an HTTPS origin without a trailing slash".into());
    }
    SERVICE
        .set(Service {
            token,
            origin,
            epoch: rand::random(),
            client: Client::builder(TokioExecutor::new()).build_http(),
        })
        .map_err(|_| "WP5 service already initialized".to_string())
}

/// Report whether the dedicated audio service owns the device paths.
/// 返回专用音频服务是否接管设备路径。
pub fn enabled() -> bool {
    SERVICE.get().is_some()
}

/// Enforce the configured browser origin before a WebSocket upgrade.
/// Accept same-origin requests (Origin authority == request Host) or the exact
/// configured `IIR_WEB_ORIGIN`. 在 WebSocket 升级前校验浏览器来源：允许同源
/// （Origin 授权部分等于请求 Host）或精确匹配配置的 `IIR_WEB_ORIGIN`。
pub fn origin_allowed(headers: &HeaderMap) -> bool {
    let origin = headers.get("origin").and_then(|v| v.to_str().ok());
    let host = headers.get("host").and_then(|v| v.to_str().ok());
    if let (Some(o), Some(h)) = (origin, host) {
        if origin_authority(o).is_some_and(|a| a.eq_ignore_ascii_case(h)) {
            return true;
        }
    }
    match SERVICE.get() {
        None => true,
        Some(service) => origin == Some(service.origin.as_str()),
    }
}

/// Extract the `host[:port]` authority from a browser `Origin` header value.
/// 从浏览器 `Origin` 头中提取 `host[:port]` 授权部分（去掉 `scheme://` 与 `/path`）。
fn origin_authority(origin: &str) -> Option<&str> {
    let (_scheme, rest) = origin.split_once("://")?;
    Some(rest.split('/').next().unwrap_or(rest))
}

fn required<'a>(msg: &'a Value, field: &str) -> Result<&'a str, String> {
    msg.get(field)
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .ok_or_else(|| format!("缺少字段：{field}"))
}

fn request_spec(owner: &str, msg: &Value) -> Result<(Method, String, Value), String> {
    match required(msg, "action")? {
        "status" => Ok((Method::GET, "/status".into(), Value::Null)),
        "microphone_status" => Ok((Method::GET, "/microphone".into(), Value::Null)),
        "microphone" => {
            let muted = msg
                .get("muted")
                .and_then(Value::as_bool)
                .ok_or("麦克风静音状态无效")?;
            Ok((Method::PUT, "/microphone".into(), json!({"muted": muted})))
        }
        "create" => {
            let mode = required(msg, "mode")?;
            if !matches!(
                mode,
                "intercom" | "remote_announcement" | "listen" | "video"
            ) {
                return Err("不支持的音频或视频模式".into());
            }
            Ok((
                Method::POST,
                "/sessions".into(),
                json!({"owner": owner, "mode": mode}),
            ))
        }
        action @ ("offer" | "delete" | "activate") => {
            let id = required(msg, "session_id")?;
            if id.len() != 32 || !id.bytes().all(|c| c.is_ascii_hexdigit()) {
                return Err("会话标识格式错误".into());
            }
            if action == "delete" {
                return Ok((
                    Method::DELETE,
                    format!("/sessions/{id}?owner={owner}"),
                    Value::Null,
                ));
            }
            if action == "activate" {
                return Ok((
                    Method::POST,
                    format!("/sessions/{id}/activate"),
                    json!({"owner": owner}),
                ));
            }
            let kind = required(msg, "kind")?;
            let sdp = required(msg, "sdp")?;
            if !matches!(kind, "publish" | "microphone" | "camera") || sdp.len() > 65536 {
                return Err("媒体信令格式错误".into());
            }
            Ok((
                Method::POST,
                format!("/sessions/{id}/offer"),
                json!({"owner": owner, "kind": kind, "sdp": sdp}),
            ))
        }
        _ => Err("不支持的交互操作".into()),
    }
}

async fn exchange(
    service: &Service,
    base: &str,
    method: Method,
    path: &str,
    body: Value,
) -> Result<Value, ServiceError> {
    let request = Request::builder()
        .method(method)
        .uri(format!("{base}{path}"))
        .header("Authorization", format!("Bearer {}", service.token))
        .header("Content-Type", "application/json")
        .body(Full::new(Bytes::from(body.to_string())))
        .map_err(|e| e.to_string())?;
    let work = async {
        let response = service
            .client
            .request(request)
            .await
            .map_err(|e| ServiceError {
                message: format!("音频服务不可用：{e}"),
                outcome_unknown: !e.is_connect(),
            })?;
        let status = response.status();
        let bytes = Limited::new(response.into_body(), 131072)
            .collect()
            .await
            .map_err(|e| format!("音频服务响应无效：{e}"))?
            .to_bytes();
        if status == axum::http::StatusCode::NO_CONTENT {
            return Ok(json!({}));
        }
        let data: Value =
            serde_json::from_slice(&bytes).map_err(|e| format!("音频服务 JSON 无效：{e}"))?;
        if !status.is_success() {
            return Err(ServiceError {
                message: format!("音频服务 {status}：{}", data.get("error").unwrap_or(&data)),
                outcome_unknown: status.is_server_error(),
            });
        }
        Ok(data)
    };
    tokio::time::timeout(Duration::from_secs(8), work)
        .await
        .map_err(|_| ServiceError::from("音频服务请求超时，执行结果未知".to_string()))?
}

/// Forward signaling with the server connection ID as the sole owner.
/// 使用服务端连接标识作为唯一所有者转发信令。
pub async fn execute(owner: u64, generation: u64, msg: &Value) -> Result<Value, ServiceError> {
    let service = SERVICE.get().ok_or_else(|| ServiceError {
        message: "WP5 音频服务未配置".into(),
        outcome_unknown: false,
    })?;
    let owner_id = format!("{:016x}-{owner}-{generation}", service.epoch);
    let (method, path, body) = request_spec(&owner_id, msg).map_err(|message| ServiceError {
        message,
        outcome_unknown: false,
    })?;
    let result = exchange(service, "http://127.0.0.1:8095", method, &path, body).await;
    if result.as_ref().is_err_and(|error| error.outcome_unknown)
        && msg.get("action").and_then(Value::as_str) == Some("create")
    {
        // A lost create response may leave a reservation owned by this connection.
        // 创建响应丢失时，该连接可能仍持有预留。
        close_owner(owner, generation).await;
    }
    result
}

/// Close all media sessions after a control connection leaves.
/// 在控制连接离开后关闭该连接的全部媒体会话。
pub async fn close_owner(owner: u64, generation: u64) {
    if let Some(service) = SERVICE.get() {
        if let Err(error) = exchange(
            service,
            "http://127.0.0.1:8095",
            Method::POST,
            &format!("/owners/{:016x}-{owner}-{generation}/close", service.epoch),
            json!({}),
        )
        .await
        {
            crate::log_warn!("WP5 连接 {owner} 清理失败：{}", error.message);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn create_forces_server_owner_and_rejects_sos() {
        let (_, _, body) = request_spec(
            "42",
            &json!({"action":"create","owner":"attacker","mode":"intercom"}),
        )
        .unwrap();
        assert_eq!(body, json!({"owner":"42","mode":"intercom"}));
        assert!(request_spec("42", &json!({"action":"create","mode":"sos"})).is_err());
    }

    #[test]
    fn session_path_and_signal_are_validated_at_browser_boundary() {
        assert!(request_spec("1", &json!({"action":"delete","session_id":"../sos"})).is_err());
        assert!(request_spec("1", &json!({"action":"offer","session_id":"0123456789abcdef0123456789abcdef","kind":"publish","sdp":"x".repeat(65537)})).is_err());
        let (method, path, _) = request_spec(
            "7",
            &json!({"action":"delete","session_id":"0123456789abcdef0123456789abcdef"}),
        )
        .unwrap();
        assert_eq!(method, Method::DELETE);
        assert_eq!(path, "/sessions/0123456789abcdef0123456789abcdef?owner=7");
    }

    #[test]
    fn activate_uses_server_owner_and_validates_session() {
        let (method, path, body) = request_spec("owner-1", &json!({"action":"activate","session_id":"0123456789abcdef0123456789abcdef","owner":"spoof"})).unwrap();
        assert_eq!(method, Method::POST);
        assert_eq!(path, "/sessions/0123456789abcdef0123456789abcdef/activate");
        assert_eq!(body, json!({"owner":"owner-1"}));
        assert!(
            request_spec(
                "owner-1",
                &json!({"action":"activate","session_id":"../bad"})
            )
            .is_err()
        );
    }

    #[test]
    fn microphone_request_requires_boolean_and_forwards_only_mute_state() {
        let (method, path, body) = request_spec(
            "owner",
            &json!({"action":"microphone","muted":true,"owner":"other"}),
        )
        .unwrap();
        assert_eq!(method, Method::PUT);
        assert_eq!(path, "/microphone");
        assert_eq!(body, json!({"muted":true}));
        assert!(request_spec("owner", &json!({"action":"microphone","muted":"yes"})).is_err());
    }

    #[test]
    fn receive_only_microphone_session_is_forwarded() {
        let (_, path, body) =
            request_spec("owner", &json!({"action":"create","mode":"listen"})).unwrap();
        assert_eq!(path, "/sessions");
        assert_eq!(body, json!({"owner":"owner","mode":"listen"}));
    }

    fn headers(origin: Option<&str>, host: Option<&str>) -> HeaderMap {
        let mut map = HeaderMap::new();
        if let Some(o) = origin {
            map.insert("origin", o.parse().unwrap());
        }
        if let Some(h) = host {
            map.insert("host", h.parse().unwrap());
        }
        map
    }

    #[test]
    fn same_origin_allowed_for_ip_and_domain() {
        // Origin authority == Host: IP:port / 域名 / .local 同源均放行。
        assert!(origin_allowed(&headers(
            Some("https://10.11.125.157:8443"),
            Some("10.11.125.157:8443"),
        )));
        assert!(origin_allowed(&headers(
            Some("https://robot.local:8443"),
            Some("robot.local:8443"),
        )));
        // 大小写不敏感。
        assert!(origin_allowed(&headers(
            Some("https://ROBOT.LOCAL:8443"),
            Some("robot.local:8443"),
        )));
    }

    #[test]
    fn cross_site_origin_is_not_same_origin() {
        // 跨站 Origin 的授权部分不等于 Host：同源判定不通过（走旧精确回退）。
        assert_ne!(
            origin_authority("https://evil.example"),
            Some("robot.local")
        );
        assert_ne!(
            origin_authority("https://evil.example:8443"),
            Some("robot.local:8443")
        );
    }

    #[test]
    fn origin_authority_parsing() {
        assert_eq!(
            origin_authority("https://10.11.125.157:8443"),
            Some("10.11.125.157:8443")
        );
        assert_eq!(
            origin_authority("https://robot.local/some/path?q=1"),
            Some("robot.local")
        );
        // 缺少 scheme 的非法 Origin。
        assert_eq!(origin_authority("null"), None);
    }

    #[tokio::test]
    async fn loopback_transport_sends_bearer_and_reports_service_failures() {
        use axum::{Router, routing::post};
        let app = Router::new().route(
            "/sessions",
            post(
                |headers: HeaderMap, axum::Json(body): axum::Json<Value>| async move {
                    assert_eq!(headers["authorization"], "Bearer service-secret");
                    assert_eq!(body["owner"], "42");
                    (
                        axum::http::StatusCode::CONFLICT,
                        axum::Json(json!({"error":"audio_busy"})),
                    )
                },
            ),
        );
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let base = format!("http://{}", listener.local_addr().unwrap());
        let server = tokio::spawn(async move { axum::serve(listener, app).await.unwrap() });
        let service = Service {
            token: "service-secret".into(),
            origin: "https://robot.local".into(),
            epoch: 0,
            client: Client::builder(TokioExecutor::new()).build_http(),
        };
        let error = exchange(
            &service,
            &base,
            Method::POST,
            "/sessions",
            json!({"owner":"42"}),
        )
        .await
        .unwrap_err();
        assert!(!error.outcome_unknown);
        assert!(
            error.message.contains("409") && error.message.contains("audio_busy"),
            "{}",
            error.message
        );
        server.abort();
    }

    #[tokio::test]
    async fn unavailable_service_did_not_execute_request() {
        let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let base = format!("http://{}", listener.local_addr().unwrap());
        drop(listener);
        let service = Service {
            token: "service-secret".into(),
            origin: "https://robot.local".into(),
            epoch: 0,
            client: Client::builder(TokioExecutor::new()).build_http(),
        };
        let error = exchange(&service, &base, Method::POST, "/sessions", json!({}))
            .await
            .unwrap_err();
        assert!(!error.outcome_unknown, "{error:?}");
    }
}
