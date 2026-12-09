use super::*;

pub(crate) fn json_response(status: StatusCode, body: &Value) -> Response {
    (
        status,
        [
            (header::CONTENT_TYPE, "application/json"),
            (header::CACHE_CONTROL, "no-store"),
        ],
        body.to_string(),
    )
        .into_response()
}

// ---------------------------------------------------------------------------
// 装配与路由
// ---------------------------------------------------------------------------

/// ros 模式装配：初始化静态槽位并 spawn 20Hz 看护/装配任务。fake 模式
/// 不调用（main.rs 保证），fake 行为零变化。
pub async fn maybe_start(cfg: &Arc<Config>) {
    if cfg.fake {
        return;
    }
    init_token(cfg);
    let _ = raw_slot();
    let _ = queue_slot();
    let _ = intent_slot();
    let _ = acks_slot();
    let _ = SRV_EPOCH.get_or_init(|| crate::state::global().snapshot().srv_epoch);
    if cfg.bridge_token.is_none() {
        crate::log_warn!(
            "警告：OPI_BRIDGE_TOKEN 未设置——/bridge 端点 fail-closed（全部 401），\
             垫片将无法上报数据"
        );
    }
    ENABLED.store(true, Ordering::Relaxed);
    tokio::spawn(tick_task());
    status::start_audio_probe();
    crate::log_info!(
        "ros 模式：/bridge 已装配（POST /bridge/frames ≤{FRAME_BATCH_MAX} 帧/批、\
         GET /bridge/commands 长轮询），等待垫片连接"
    );
}

/// `/bridge` 路由（仅 ros 模式由 main.rs 挂载）。
pub fn router(cfg: &Arc<Config>) -> Router {
    init_token(cfg);
    Router::new()
        .route("/bridge/frames", post(post_frames))
        .route("/bridge/commands", get(poll_commands))
        .layer(DefaultBodyLimit::max(BODY_LIMIT_BYTES))
}

// ---------------------------------------------------------------------------
// HTTP 端点
// ---------------------------------------------------------------------------

pub(crate) async fn post_frames(headers: HeaderMap, body: Bytes) -> Response {
    if !token_ok(&headers) {
        return json_response(
            StatusCode::UNAUTHORIZED,
            &json!({ "ok": false, "error": "unauthorized" }),
        );
    }
    if body.len() > BODY_LIMIT_BYTES {
        return json_response(
            StatusCode::PAYLOAD_TOO_LARGE,
            &json!({ "ok": false, "error": "body_too_large" }),
        );
    }
    let Ok(batch) = serde_json::from_slice::<Value>(&body) else {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({ "ok": false, "error": "bad_json" }),
        );
    };
    let Some(frames) = batch.get("frames").and_then(Value::as_array) else {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({ "ok": false, "error": "missing_frames" }),
        );
    };
    if frames.len() > FRAME_BATCH_MAX {
        return json_response(
            StatusCode::BAD_REQUEST,
            &json!({ "ok": false, "error": "too_many_frames" }),
        );
    }
    let now = safety::now_ms();
    let mut accepted = 0usize;
    for frame in frames {
        // 逐帧独立 try：坏帧跳过不拒整批（契约 endpointContract①）。
        if apply_frame(frame) {
            accepted += 1;
        }
    }
    raw_slot().lock().expect("raw poisoned").last_batch_ms = Some(now);
    let pending = queue_slot().pending();
    json_response(
        StatusCode::OK,
        &json!({ "ok": true, "accepted": accepted, "cmds_pending": pending }),
    )
}

#[derive(serde::Deserialize)]
pub(crate) struct CmdQuery {
    wait_ms: Option<u64>,
    cursor: Option<u64>,
}

pub(crate) async fn poll_commands(headers: HeaderMap, Query(q): Query<CmdQuery>) -> Response {
    if !token_ok(&headers) {
        return json_response(
            StatusCode::UNAUTHORIZED,
            &json!({ "ok": false, "error": "unauthorized" }),
        );
    }
    let wait = q.wait_ms.unwrap_or(20_000).min(CMD_WAIT_MAX_MS);
    let cursor = q.cursor.unwrap_or(0);
    let (cmds, new_cursor) = queue_slot().poll(cursor, wait).await;
    json_response(
        StatusCode::OK,
        &json!({ "cmds": cmds, "cursor": new_cursor }),
    )
}

// ---------------------------------------------------------------------------
// 帧落库（契约 frameMap：img/scan/map/pose → MediaStore；状态类 → Raw）
// ---------------------------------------------------------------------------

pub(crate) fn mime_static(mime: &str) -> &'static str {
    match mime {
        "image/jpeg" => "image/jpeg",
        _ => "image/png",
    }
}
