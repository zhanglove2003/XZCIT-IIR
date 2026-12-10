//! `/ws` 控制与状态通道（蓝图 §4.3）。
//!
//! 握手后立即下发 `motion_license_session`（会话号 + 服务端时钟锚点），
//! 随后按 20Hz（50ms）推送 `{t:"status"}` 完整快照；上行消息处理与回执
//! 逐字对齐蓝图 §4.3(1) 与旧 web_debug.py::_read_view/_manual_message。
//!
//! 发送语义（web_debug.py::_send_text/_send_display 的对应物）：
//! - 控制回执（登录/手动确认/patrol_status/nav_status）：必达，走有界队列
//!   的 await 发送；
//! - 状态帧：可丢，队列满即丢弃本帧，绝不阻塞控制消息的读取。
//!
//! 环形日志脱敏与噪音抑制：
//! - `manual_login` 只记字段名清单，不落密码（web_debug.py:2602-2605）；
//! - `ping` 不进日志（web_debug.py:2668-2671「进日志全是噪音」）；
//! - `motion_license`（100ms Worker 心跳）不进环形日志——10Hz 心跳会把
//!   50 条环形日志在 5 秒内刷穿，让「排查点了没反应」失去意义；但
//!   `last_frame_age` 仍然统计它（它是连接活性的真实信号）。

use axum::extract::ws::{Message, WebSocket, WebSocketUpgrade};
use axum::http::{HeaderMap, StatusCode};
use axum::response::IntoResponse;
use axum::response::Response;
use futures_util::{SinkExt, StreamExt};
use serde_json::{Value, json};
use tokio::sync::mpsc::{self, Sender};
use tokio::sync::watch;

use crate::safety::{self, Hub};
use crate::state;

/// 状态推送周期（ms）。蓝图 §4.3 序列图：每 50ms（20Hz）。
const STATUS_PERIOD_MS: u64 = 50;
/// 出站队列容量：控制回执 + 少量状态帧的缓冲上限。
const OUTBOUND_CAP: usize = 64;
/// 控制回执单次发送可写等待时限（ms）。健康客户端始终在读取，正常发送
/// 是微秒级；客户端长期不读（标签页挂起）时 TCP 缓冲堆满、队列满，
/// 若 await 无限等待会卡死本连接的整条控制处理循环（含 motion_license
/// 处理），许可被误判断流。超时即视为链路已死，断开由页面自动重连
/// （与 /ws/video 的慢客户端降级同一哲学）。
const CONTROL_SEND_TIMEOUT_MS: u64 = 2000;

/// Bound reply delivery so a stalled client cannot retain its media session.
/// 限制回执发送时间，避免停滞的客户端持有媒体会话。
async fn send_interaction_reply(tx: &Sender<Message>, reply: Value) -> bool {
    let send = tx.send(Message::Text(reply.to_string().into()));
    if !matches!(
        tokio::time::timeout(
            std::time::Duration::from_millis(CONTROL_SEND_TIMEOUT_MS),
            send
        )
        .await,
        Ok(Ok(()))
    ) {
        crate::log_warn!("WP5 回执发送失败，关闭该连接的媒体会话");
        return false;
    }
    true
}

/// `/ws` 端点。
pub async fn endpoint(headers: HeaderMap, upgrade: WebSocketUpgrade) -> Response {
    if !crate::interaction::origin_allowed(&headers) {
        return StatusCode::FORBIDDEN.into_response();
    }
    upgrade.on_upgrade(|socket| handle_socket(socket))
}

/// 每连接的会话状态。
struct ConnState {
    conn: u64,
    live: bool,
    page: Option<String>,
    /// 控制页未登录提示只发一次（web_debug.py:2620-2628）。
    refused_once: bool,
    /// 最近一次收到任何消息的单调时刻（CLIENT_TIMEOUT 判定）。
    last_msg_ms: u64,
    interaction_generation: u64,
    interaction_state: watch::Sender<u64>,
    interaction_jobs: Sender<InteractionJob>,
}

struct InteractionJob {
    generation: u64,
    request_id: String,
    msg: Value,
}

impl ConnState {
    fn invalidate_interaction(&mut self) {
        self.interaction_generation += 1;
        self.interaction_state
            .send_replace(self.interaction_generation);
    }
}

/// Serialize service requests outside the control socket loop.
/// 在控制连接循环之外串行处理服务请求。
async fn interaction_worker(
    conn: u64,
    hub: &'static Hub,
    mut jobs: mpsc::Receiver<InteractionJob>,
    mut generation: watch::Receiver<u64>,
    replies: Sender<Message>,
) {
    let mut active = *generation.borrow_and_update();
    loop {
        tokio::select! {
            biased;
            changed = generation.changed() => {
                if changed.is_err() { break; }
                let next = *generation.borrow_and_update();
                if active != next {
                    crate::interaction::close_owner(conn, active).await;
                    active = next;
                }
            }
            job = jobs.recv() => {
                let Some(job) = job else { break };
                let current = *generation.borrow();
                if job.generation != current || !hub.manual_authenticated(conn) {
                    let reply = json!({"t":"interaction_reply","request_id":job.request_id,"ok":false,"message":"会话已失效"});
                    if !send_interaction_reply(&replies, reply).await { break; }
                    continue;
                }
                let result = crate::interaction::execute(conn, job.generation, &job.msg).await;
                let current = *generation.borrow();
                if current != job.generation || !hub.manual_authenticated(conn) {
                    crate::interaction::close_owner(conn, job.generation).await;
                    active = *generation.borrow_and_update();
                    continue;
                }
                let close_connection = job.msg.get("action").and_then(Value::as_str) == Some("create")
                    && result.as_ref().is_err_and(|error| error.outcome_unknown);
                if close_connection { hub.conn_closed(conn); }
                let reply = match result {
                    Ok(data) => json!({"t":"interaction_reply","request_id":job.request_id,"ok":true,"data":data}),
                    Err(error) => {
                        let message = if close_connection {
                            format!("{}；连接将关闭，请重新登录", error.message)
                        } else { error.message };
                        json!({"t":"interaction_reply","request_id":job.request_id,"ok":false,"message":message})
                    }
                };
                if !send_interaction_reply(&replies, reply).await { break; }
                if close_connection {
                    let _ = tokio::time::timeout(std::time::Duration::from_millis(CONTROL_SEND_TIMEOUT_MS), replies.send(Message::Close(None))).await;
                    break;
                }
            }
        }
    }
    crate::interaction::close_owner(conn, active).await;
}

pub async fn handle_socket(socket: WebSocket) {
    let hub: &'static Hub = safety::global();
    let conn = hub.next_conn_id();
    let (tx, mut rx) = mpsc::channel::<Message>(OUTBOUND_CAP);
    let (mut sink, mut stream) = socket.split();

    // 握手后立即下发会话帧（蓝图 §4.3 序列图第一步）。
    let (server_session, clock_ms) = {
        let ctl = hub.control.lock().expect("control poisoned");
        (ctl.server_session_id.clone(), safety::now_ms())
    };
    let session_hello = json!({
        "t": "motion_license_session",
        "session_id": server_session,
        "clock_ms": clock_ms,
    })
    .to_string();
    if sink
        .send(Message::Text(session_hello.into()))
        .await
        .is_err()
    {
        return;
    }

    // 写任务：出站队列 → 套接字。对端读不动时带时限发送，超时断开，
    // 绝不让一个挂起的客户端卡死控制循环（ws_control「必达」只对健康
    // 链路承诺——死链上的必达没有意义，页面会自动重连）。
    let writer = tokio::spawn(async move {
        while let Some(msg) = rx.recv().await {
            let sent = tokio::time::timeout(
                std::time::Duration::from_millis(CONTROL_SEND_TIMEOUT_MS),
                sink.send(msg),
            )
            .await;
            if !matches!(sent, Ok(Ok(()))) {
                crate::log_warn!("控制客户端 {conn} 发送超时（对端长期不读），主动断开");
                break;
            }
        }
    });

    let (interaction_jobs, interaction_rx) = mpsc::channel(32);
    let (interaction_state, interaction_watch) = watch::channel(0);
    tokio::spawn(interaction_worker(
        conn,
        hub,
        interaction_rx,
        interaction_watch,
        tx.clone(),
    ));
    let mut state = ConnState {
        conn,
        live: false,
        page: None,
        refused_once: false,
        last_msg_ms: safety::now_ms(),
        interaction_generation: 0,
        interaction_state,
        interaction_jobs,
    };
    let mut status_ticker =
        tokio::time::interval(std::time::Duration::from_millis(STATUS_PERIOD_MS));
    status_ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);

    loop {
        tokio::select! {
            // 上行控制消息。
            incoming = stream.next() => {
                let Some(msg) = incoming else { break };
                let Ok(msg) = msg else { break };
                match msg {
                    Message::Text(text) => {
                        state.last_msg_ms = safety::now_ms();
                        hub.ws_touch_frame();
                        process_text(hub, &mut state, &text, &tx).await;
                    }
                    Message::Close(_) => break,
                    _ => {}
                }
            }
            // 20Hz 状态推送：可丢帧，不阻塞上行处理。
            _ = status_ticker.tick() => {
            // 控制消息停了（页面崩溃/挂起）：退出实时会话（web_debug.py:2654-2663）。
            if state.live
                && safety::now_ms().saturating_sub(state.last_msg_ms) > safety::CLIENT_TIMEOUT_MS
            {
                state.live = false;
                hub.conn_closed(state.conn);
                state.invalidate_interaction();
                // 修复：CLIENT_TIMEOUT 强制登出必须通知前端——conn_closed 只删
                // 服务端会话，socket 仍开，前端 ui.authed 仍为 true、登录表单
                // 保持隐藏，所有控制操作都被服务端拒绝。后台节流页签的 view
                // 心跳可能 60s 才来一条，被动恢复太慢，这里立即下发登出通知
                // （复用 manual_error：前端按「请先登录」正则 setAuthed(false)）。
                send_manual_error(&tx, "心跳超时已登出，请先登录手动控制").await;
            }
                let payload = state::global().snapshot();
                if let Ok(text) = serde_json::to_string(&payload) {
                    // 状态是小体积显示数据：客户端收不动时丢弃本帧。
                    let _ = tx.try_send(Message::Text(text.into()));
                }
            }
        }
    }

    hub.conn_closed(state.conn);
    state.invalidate_interaction();
    drop(state);
    drop(tx);
    writer.abort();
}

/// 解析并处理一条文本帧；回执在处理函数内直接入队。
async fn process_text(hub: &'static Hub, state: &mut ConnState, text: &str, tx: &Sender<Message>) {
    let Ok(msg) = serde_json::from_str::<Value>(text) else {
        return;
    };
    if !msg.is_object() {
        return;
    }
    let Some(kind) = msg.get("t").and_then(Value::as_str) else {
        return;
    };
    process_msg(hub, state, kind, &msg, tx).await;
}

async fn process_msg(
    hub: &'static Hub,
    state: &mut ConnState,
    kind: &str,
    msg: &Value,
    tx: &Sender<Message>,
) {
    match kind {
        "ping" => {
            // RTT 探测：原样回显时间戳。不鉴权、不进 ws 日志。
            let pong = json!({ "t": "pong", "ts": msg.get("ts").cloned().unwrap_or(Value::Null) });
            send_reply(tx, pong, false).await;
            return;
        }
        "motion_license" => {
            handle_license(hub, state, msg, tx).await;
            return;
        }
        "motion_license_release" => {
            // 页面隐藏/后台化：持有者主动交还许可。与心跳同权：不鉴权、
            // 不进环形日志（10Hz 心跳同款理由，release 至多每可见性翻转
            // 一次，但不给它特例）。
            handle_license_release(hub, msg).await;
            return;
        }
        _ => {}
    }

    // 其余控制帧进环形日志（manual_login 脱敏：只记字段名清单）。
    if kind == "manual_login" {
        let mut fields: Vec<String> = msg
            .as_object()
            .map(|o| o.keys().cloned().collect())
            .unwrap_or_default();
        fields.sort();
        hub.ws_log_add("rx", json!({ "t": kind, "fields": fields }));
    } else if kind == "interaction" {
        // Keep SDP out of the control log; it contains media addresses.
        // 信令包含媒体地址，不写入控制日志。
        hub.ws_log_add("rx", json!({"t": kind, "action": msg.get("action")}));
    } else {
        hub.ws_log_add("rx", msg.clone());
    }

    match kind {
        "view" => handle_view(hub, state, msg, tx).await,
        "manual_login" => handle_login(hub, state, msg, tx).await,
        "manual_logout" => handle_logout(hub, state, tx).await,
        "manual_start" => handle_manual_start(hub, state, msg, tx).await,
        "manual_heartbeat" => {
            // 被顶替（本连接不再是 owner）时返回提示文案，由调用方补发
            // manual_error——否则另一页接管后本页还傻等，全程静默。
            if let Some(warn) = hub.manual_heartbeat(state.conn) {
                send_manual_error(tx, &warn).await;
            }
        }
        "manual_stop" => {
            if let Err(e) = hub.manual_stop(state.conn) {
                send_manual_error(tx, &e).await;
            }
        }
        "cruise_set" => handle_cruise_set(hub, state, msg, tx).await,
        "ultrasonic_rearm" => handle_ultrasonic_rearm(hub, state, tx).await,
        "sensor_restart" => handle_sensor_restart(hub, state, msg, tx).await,
        "interaction" => handle_interaction(hub, state, msg, tx).await,
        "speaker_test" => handle_speaker_test(hub, state, tx).await,
        "speaker_volume" => handle_speaker_volume(hub, state, msg, tx).await,
        "mic_record_start" => handle_mic_record_start(hub, state, tx).await,
        "mic_record_stop" => handle_mic_record_stop(hub, state, tx).await,
        "mic_play" => handle_mic_play(hub, state, tx).await,
        "relocalize" => handle_relocalize(hub, state, msg, tx).await,
        "patrol_save" => handle_patrol_save(hub, state, msg, tx).await,
        "patrol_start" => handle_patrol_start(hub, state, tx).await,
        "motion_stop" => handle_motion_stop(hub, state, tx).await,
        "motion_rearm" => handle_motion_rearm(hub, state, tx).await,
        "nav_goal" => handle_nav_goal(hub, state, msg, tx).await,
        "nav_cancel" => handle_nav_cancel(hub, state, tx).await,
        _ => {}
    }
}

async fn send_reply(tx: &Sender<Message>, value: Value, log: bool) {
    let text = value.to_string();
    if log {
        let detail = if value.get("t").and_then(Value::as_str) == Some("patrol_status") {
            json!({ "t": "patrol_status", "ok": value.get("ok") })
        } else {
            value.clone()
        };
        safety::global().ws_log_add("tx", detail);
    }
    let _ = tx.send(Message::Text(text.into())).await;
}

async fn send_manual_error(tx: &Sender<Message>, message: &str) {
    send_reply(tx, json!({ "t": "manual_error", "message": message }), true).await;
}

/// Keep legacy device writers out of the WP5 audio ownership path.
/// 阻止旧设备写入路径绕过 WP5 音频所有权。
async fn reject_legacy_audio(tx: &Sender<Message>) -> bool {
    if !crate::interaction::enabled() {
        return false;
    }
    send_reply(
        tx,
        json!({"t":"sensor_status","ok":false,
        "message":"WP5 已接管音频，请使用对讲、喊话或离线语音功能"}),
        false,
    )
    .await;
    true
}

/// Authenticate each signaling request on the existing control connection.
/// 在现有控制连接上逐条鉴权信令请求。
async fn handle_interaction(
    hub: &'static Hub,
    state: &ConnState,
    msg: &Value,
    tx: &Sender<Message>,
) {
    let request_id = msg.get("request_id").and_then(Value::as_str);
    let Some(request_id) = request_id.filter(|id| !id.is_empty() && id.len() <= 80) else {
        send_manual_error(tx, "WP5 请求标识缺失或过长").await;
        return;
    };
    let result = if let Err(error) = require_drive_auth(hub, state) {
        Err(error)
    } else if state.page.as_deref() != Some("control") {
        Err("请先进入控制页面")
    } else {
        state
            .interaction_jobs
            .try_send(InteractionJob {
                generation: state.interaction_generation,
                request_id: request_id.to_string(),
                msg: msg.clone(),
            })
            .map_err(|_| "音视频请求繁忙")
    };
    if let Err(message) = result {
        let reply =
            json!({"t":"interaction_reply","request_id":request_id,"ok":false,"message":message});
        let _ = tx.try_send(Message::Text(reply.to_string().into()));
    }
}

/// `motion_license`：100ms Worker 心跳。不要求登录——许可只决定
/// 「下游是否认为网页还活着」（web_debug.py:2673-2680）。
async fn handle_license(hub: &'static Hub, state: &ConnState, msg: &Value, tx: &Sender<Message>) {
    // 蓝图 §4.3(1)：session_id 为字符串；兼容旧协议的整数 session。
    let session_id = msg
        .get("session_id")
        .and_then(Value::as_str)
        .map(str::to_string)
        .or_else(|| {
            msg.get("session")
                .and_then(Value::as_i64)
                .filter(|s| *s > 0)
                .map(|s| s.to_string())
        })
        .unwrap_or_default();
    let seq = match msg.get("seq") {
        Some(Value::Number(n)) => n.as_i64().unwrap_or(-1),
        _ => -1,
    };
    let ttl_ms = msg.get("ttl_ms").and_then(Value::as_u64);
    hub.live_touch();
    let _ = state; // 许可帧不改变 live 状态
    match hub.license_accept(&session_id, seq, ttl_ms) {
        Ok(()) => {
            // ros 模式：被接受的许可 = license_forward（原文转发，不许自造
            // 号码）+ guard_authorize(True)（按值去重）——web_debug.py:640,
            // 655,900-924。fake 模式无下游通道，跳过。
            if crate::ros::enabled() {
                crate::ros::on_license_accepted(
                    &session_id,
                    seq,
                    ttl_ms.unwrap_or(safety::LICENSE_TTL_MS),
                );
            }
            let clock_ms = safety::now_ms();
            send_reply(
                tx,
                json!({
                    "t": "motion_license_session",
                    "session_id": session_id,
                    "clock_ms": clock_ms,
                }),
                false,
            )
            .await;
        }
        Err(reason) => {
            let mut nak = json!({
                "t": "motion_license_nak",
                "reason": reason,
                "session_id": session_id,
            });
            if reason == "session_mismatch" {
                // 告诉被拒页面「服务器现在认哪个号」：本页是被顶替的一方
                // （web_debug.py::_session_msg_text）。
                let owner = {
                    let ctl = hub.control.lock().expect("control poisoned");
                    ctl.license.session.clone()
                };
                nak["owner"] = owner.map(Value::String).unwrap_or(Value::Null);
            }
            send_reply(tx, nak, false).await;
        }
    }
}

/// `motion_license_release`：页面隐藏时主动交还许可（许可权随前台页）。
/// 只清当前持有会话；不是持有者或会话号为空则静默忽略——不回 nak，
/// 隐藏页此刻正在断开连接，回复无人收。下游不转发「释放」：fusion
/// 侧有自己的 350ms 断流超时，心跳流停了它自己走 report_lost 锁停
/// （与页面关闭同路径）。
async fn handle_license_release(hub: &'static Hub, msg: &Value) {
    let session_id = msg
        .get("session_id")
        .and_then(Value::as_str)
        .unwrap_or_default();
    hub.live_touch();
    hub.license_release(session_id);
}

/// `view`：页面心跳（1Hz）。先处理 view 再处理手动消息的顺序由
/// 上层调用顺序保证（web_debug.py:2608-2636）。
async fn handle_view(hub: &'static Hub, state: &mut ConnState, msg: &Value, _tx: &Sender<Message>) {
    let page = msg
        .get("page")
        .and_then(Value::as_str)
        .unwrap_or("idle")
        .to_string();
    if state.page.as_deref() == Some("control") && page != "control" {
        state.invalidate_interaction();
    }
    if page == "control" && !hub.manual_authenticated(state.conn) {
        // Keep control session non-live while unauthenticated (no toast spam; UI opens login modal).
        // 未登录访问控制页时保持 live 为 false（不刷错误提示，由前端弹窗引导登录）。
        state.live = false;
        state.page = Some(page);
        return;
    }
    let (live, _control_page) = hub.view_touch(state.conn, &page);
    state.live = live;
    state.page = Some(page);
    state.refused_once = false;
    if !live {
        // Leave live page: keep token-based auth or clear active manual owner.
        // 离开实时页：清理活跃手动控制占用并保持只读状态。
        hub.manual_disconnect(state.conn);
    }
}

/// Authenticate via unified admin token or legacy username/password and reply `manual_auth`.
/// `manual_login`：支持统一管理员令牌或旧版 admin + SHA-256 校验，并回发 `manual_auth`。
async fn handle_login(hub: &'static Hub, state: &mut ConnState, msg: &Value, tx: &Sender<Message>) {
    let session_id = msg.get("session_id").and_then(Value::as_str);
    let ok = if let Some(token) = msg.get("token").and_then(Value::as_str) {
        hub.manual_login_token_with_session(state.conn, token, session_id)
    } else {
        let username = msg.get("username").and_then(Value::as_str).unwrap_or("");
        let password = msg.get("password").and_then(Value::as_str).unwrap_or("");
        hub.manual_login_with_session(state.conn, username, password, session_id)
    };
    if !ok {
        state.invalidate_interaction();
    }
    send_reply(tx, json!({ "t": "manual_auth", "ok": ok }), true).await;
    if ok && state.page.as_deref() == Some("control") {
        // 蓝图语义「已登录 + 在控制页」即刻成立：登录成功时若本连接已经
        // 在控制页心跳，直接登记实时会话（旧实现要等下一个 1s view 心跳）。
        hub.view_touch(state.conn, "control");
        state.live = true;
    }
}

/// Clear WebSocket control authentication on explicit logout while keeping read-only stream open.
/// 主动退出登录时撤销当前连接的控制鉴权并停止手动输出，同时保留只读状态推送。
async fn handle_logout(hub: &'static Hub, state: &mut ConnState, tx: &Sender<Message>) {
    hub.manual_disconnect(state.conn);
    state.invalidate_interaction();
    send_reply(tx, json!({ "t": "manual_auth", "ok": false }), true).await;
}

/// `manual_start`：接管底盘控制（自动取消正在进行的巡航/导航）。
async fn handle_manual_start(
    hub: &'static Hub,
    state: &ConnState,
    msg: &Value,
    tx: &Sender<Message>,
) {
    let speed = msg.get("speed").and_then(Value::as_f64).unwrap_or(f64::NAN);
    let mode = msg.get("mode").and_then(Value::as_str).unwrap_or("");
    let duration = msg.get("duration").and_then(Value::as_f64);
    let direction = msg
        .get("direction")
        .and_then(Value::as_str)
        .unwrap_or("forward");
    match hub.manual_start(state.conn, speed, mode, duration, direction, state.live) {
        Ok(()) => {
            // ros 模式：手动接管成功即 flush 最新 (vx,wz)（旧 manual_forward
            // start 里 publish(*command) 立即发第一条，manual_forward.py:141）。
            if crate::ros::enabled() {
                crate::ros::flush_manual_cmd();
            }
            send_reply(
                tx,
                json!({ "t": "manual_started", "id": msg.get("id").cloned().unwrap_or(Value::Null) }),
                true,
            )
            .await;
        }
        Err(e) => send_manual_error(tx, &e).await,
    }
}

/// `cruise_set`：切换自动避障巡航开关。蓝图 §4.3(1)：已登录 + control 页。
async fn handle_cruise_set(
    hub: &'static Hub,
    state: &ConnState,
    msg: &Value,
    tx: &Sender<Message>,
) {
    if !hub.manual_authenticated(state.conn) {
        send_manual_error(tx, "请先登录手动控制").await;
        return;
    }
    if !state.live || state.page.as_deref() != Some("control") {
        send_manual_error(tx, "请先进入手动控制页面").await;
        return;
    }
    match msg.get("on") {
        Some(Value::Bool(on)) => {
            let _mapping_guard = if *on {
                Some(crate::mapping::operation_lock().await)
            } else {
                None
            };
            if *on {
                if let Some(error) = crate::mapping::navigation_error().await {
                    send_manual_error(tx, &error).await;
                    return;
                }
            }
            if crate::ros::enabled() {
                // ros 模式：下发经垫片并按 cmd_ack 如实回显；失败不落状态
                // （契约 commandMap cruise_set 行：通道不可用→manual_error）。
                if let Err(e) = crate::ros::cruise_set_ros(*on).await {
                    send_manual_error(tx, &e).await;
                }
            } else if let Err(e) = hub.set_cruise(*on) {
                send_manual_error(tx, &e).await;
            }
        }
        _ => send_manual_error(tx, "巡航开关缺少 on 布尔字段").await,
    }
}

/// 驾驶类消息统一鉴权（web_debug.py::_require_drive_auth）：
/// 已登录 + 在实时页（控制页或地图页）。
fn require_drive_auth(hub: &'static Hub, state: &ConnState) -> Result<(), &'static str> {
    if !hub.manual_authenticated(state.conn) {
        return Err("请先登录手动控制");
    }
    if !state.live {
        return Err("请先进入实时页面（控制页或地图页）");
    }
    Ok(())
}

async fn handle_ultrasonic_rearm(hub: &'static Hub, state: &ConnState, tx: &Sender<Message>) {
    if let Err(e) = require_drive_auth(hub, state) {
        send_reply(
            tx,
            json!({ "t": "manual_error", "ok": false, "message": e }),
            true,
        )
        .await;
        return;
    }
    let (ok, info) = if crate::ros::enabled() {
        // ros 模式：发布经垫片并按 cmd_ack 回报；失败如实显示，不假装已
        // 恢复（web_debug.py:564-580）。
        crate::ros::ultrasonic_rearm_ros().await
    } else {
        hub.ultrasonic_rearm()
    };
    let kind = if ok {
        "ultrasonic_status"
    } else {
        "manual_error"
    };
    send_reply(tx, json!({ "t": kind, "ok": ok, "message": info }), true).await;
}

/// `sensor_restart`：重启传感器对应的后台服务（白名单制，目标必须映射到
/// 确切的 systemd --user 单元）。相机由 iir-camera.service 独立管理；雷达仍由
/// opi-robot.service 管理，底盘是独立单元
/// c50c-chassis.service（ExecStartPre sleep 20，重启约 20-30s 恢复）。
/// 喇叭/矩阵麦克风没有守护进程——如实拒绝，不假装重启。fake 模式下本机
/// 没有这些单元，systemctl 报错原样回显（不冒充成功）。
async fn handle_sensor_restart(
    hub: &'static Hub,
    state: &ConnState,
    msg: &Value,
    tx: &Sender<Message>,
) {
    if let Err(e) = require_drive_auth(hub, state) {
        send_manual_error(tx, e).await;
        return;
    }
    let sensor = msg.get("sensor").and_then(Value::as_str).unwrap_or("");
    let Some((unit, label)) = sensor_restart_target(sensor) else {
        send_reply(
            tx,
            json!({ "t": "sensor_status", "ok": false,
                        "message": "该设备没有后台服务，无法重启" }),
            true,
        )
        .await;
        return;
    };
    let tx = tx.clone();
    let unit = unit.to_string();
    let label = label.to_string();
    tokio::spawn(async move {
        // spawn_blocking 跑 systemctl（阻塞最长 40s：底盘 ExecStartPre 20s
        // + 启动），外层 45s 超时兜底，绝不悬挂 ws 任务。
        let job = tokio::task::spawn_blocking(move || {
            std::process::Command::new("systemctl")
                .args(["--user", "restart", &unit])
                .output()
        });
        let (ok, message) =
            match tokio::time::timeout(std::time::Duration::from_secs(45), job).await {
                // 三层 Result：外层超时 → spawn_blocking JoinError → 命令执行结果
                Err(_) => (
                    false,
                    format!("{label}重启超时（45s），请到板上查看服务状态"),
                ),
                Ok(Err(e)) => (false, format!("{label}重启失败：{e}")),
                Ok(Ok(Err(e))) => (false, format!("{label}重启失败：{e}")),
                Ok(Ok(Ok(out))) if out.status.success() => (true, format!("{label}服务已重启")),
                Ok(Ok(Ok(out))) => (
                    false,
                    format!(
                        "{label}重启失败：{}",
                        String::from_utf8_lossy(&out.stderr).trim()
                    ),
                ),
            };
        send_reply(
            &tx,
            json!({ "t": "sensor_status", "ok": ok, "message": message }),
            true,
        )
        .await;
    });
}

fn sensor_restart_target(sensor: &str) -> Option<(&'static str, &'static str)> {
    match sensor {
        "camera" => Some(("iir-camera.service", "相机")),
        "lidar" => Some(("opi-robot.service", "雷达（视觉/雷达进程组）")),
        "chassis" => Some(("c50c-chassis.service", "底盘桥")),
        _ => None,
    }
}

/// `speaker_test`: play three 880 Hz chime tones via PulseAudio AEC sink (WP5) or raw ALSA (legacy).
/// `speaker_test`：车体喇叭放三声 880 Hz 提示音（WP5 下走 PulseAudio AEC 混音，传统模式走 raw ALSA），阻塞 ~0.6 s，放 spawn_blocking 里。
async fn handle_speaker_test(hub: &'static Hub, state: &ConnState, tx: &Sender<Message>) {
    if let Err(e) = require_drive_auth(hub, state) {
        send_manual_error(tx, e).await;
        return;
    }
    let tx = tx.clone();
    tokio::spawn(async move {
        let job = tokio::task::spawn_blocking(crate::speaker::play_test_tone);
        let (ok, message) = match job.await {
            Err(e) => (false, format!("喇叭测试失败：{e}")),
            Ok(Err(e)) => (false, format!("喇叭测试失败：{e}")),
            Ok(Ok(v)) => {
                let dev = v.get("device").and_then(Value::as_str).unwrap_or("?");
                (true, format!("已播放三声测试音（{dev}）"))
            }
        };
        send_reply(
            &tx,
            json!({ "t": "sensor_status", "ok": ok, "message": message }),
            true,
        )
        .await;
    });
}

/// `speaker_volume`: set speaker volume (0-100%, mapped to es8388 PCM mixer control).
/// `speaker_volume`：调喇叭音量（0–100 %，映射到 es8388 的 `PCM` 混音控件），WP5 与传统模式通用，写 amixer 并回读供滑块校正。
async fn handle_speaker_volume(
    hub: &'static Hub,
    state: &ConnState,
    msg: &Value,
    tx: &Sender<Message>,
) {
    if let Err(e) = require_drive_auth(hub, state) {
        send_manual_error(tx, e).await;
        return;
    }
    let Some(pct) = msg.get("volume").and_then(Value::as_u64) else {
        send_manual_error(tx, "音量参数缺失或非法").await;
        return;
    };
    let pct = pct.min(100) as u32;
    let tx = tx.clone();
    tokio::spawn(async move {
        let job = tokio::task::spawn_blocking(move || crate::speaker::set_volume(pct));
        let (ok, message, volume) = match job.await {
            Err(e) => (false, format!("音量设置失败：{e}"), Value::Null),
            Ok(Err(e)) => (false, format!("音量设置失败：{e}"), Value::Null),
            Ok(Ok(v)) => (true, format!("音量已调到 {v}%"), json!(v)),
        };
        send_reply(
            &tx,
            json!({ "t": "sensor_status", "ok": ok, "message": message, "volume": volume }),
            true,
        )
        .await;
    });
}

fn mic_stop_message(info: &crate::mic::StopInfo, auto_stopped: bool) -> String {
    let low_hint = if info.peak < crate::mic::NORM_MIN_PEAK {
        "，音量极低请靠近说话"
    } else {
        ""
    };
    if auto_stopped {
        format!(
            "录音已达上限并自动结束（{:.1}s{low_hint}）",
            info.duration_s
        )
    } else {
        format!(
            "录音完成，时长 {:.1}s（{}{low_hint}）",
            info.duration_s, info.label
        )
    }
}

/// `mic_record_start`：启动板上麦克风录音（raw ALSA `arecord`，最长 60s），
/// 并挂 61s 自动停止看护任务以免连接断开后写满 `/tmp`。
async fn handle_mic_record_start(hub: &'static Hub, state: &ConnState, tx: &Sender<Message>) {
    if reject_legacy_audio(tx).await {
        return;
    }
    if let Err(e) = require_drive_auth(hub, state) {
        send_manual_error(tx, e).await;
        return;
    }
    let tx = tx.clone();
    tokio::spawn(async move {
        let job = tokio::task::spawn_blocking(crate::mic::start_recording);
        let reply = match job.await {
            Err(e) => json!({
                "t": "mic_status",
                "ok": false,
                "action": "start",
                "message": format!("开始录音失败：{e}"),
                "mic": crate::mic::status_snapshot(),
            }),
            Ok(Err(e)) => json!({
                "t": "mic_status",
                "ok": false,
                "action": "start",
                "message": format!("开始录音失败：{e}"),
                "mic": crate::mic::status_snapshot(),
            }),
            Ok(Ok(info)) => {
                let rec_gen = info.generation;
                let tx_auto = tx.clone();
                tokio::spawn(async move {
                    tokio::time::sleep(std::time::Duration::from_secs(
                        crate::mic::MAX_RECORD_SECS + 1,
                    ))
                    .await;
                    if let Ok(Ok(Some(stop))) =
                        tokio::task::spawn_blocking(move || crate::mic::stop_if_generation(rec_gen))
                            .await
                    {
                        send_reply(
                            &tx_auto,
                            json!({
                                "t": "mic_status",
                                "ok": true,
                                "action": "auto_stop",
                                "message": mic_stop_message(&stop, true),
                                "mic": stop.snapshot,
                            }),
                            true,
                        )
                        .await;
                    }
                });
                json!({
                    "t": "mic_status",
                    "ok": true,
                    "action": "start",
                    "message": format!(
                        "开始录音（{}，最长 {}s）",
                        info.label,
                        crate::mic::MAX_RECORD_SECS
                    ),
                    "mic": info.snapshot,
                })
            }
        };
        send_reply(&tx, reply, true).await;
    });
}

/// `mic_record_stop`：手动停止当前录音并生成可回放的标准 WAV。
async fn handle_mic_record_stop(hub: &'static Hub, state: &ConnState, tx: &Sender<Message>) {
    if let Err(e) = require_drive_auth(hub, state) {
        send_manual_error(tx, e).await;
        return;
    }
    let tx = tx.clone();
    tokio::spawn(async move {
        let job = tokio::task::spawn_blocking(crate::mic::stop_recording);
        let reply = match job.await {
            Err(e) => json!({
                "t": "mic_status",
                "ok": false,
                "action": "stop",
                "message": format!("结束录音失败：{e}"),
                "mic": crate::mic::status_snapshot(),
            }),
            Ok(Err(e)) => json!({
                "t": "mic_status",
                "ok": false,
                "action": "stop",
                "message": format!("结束录音失败：{e}"),
                "mic": crate::mic::status_snapshot(),
            }),
            Ok(Ok(info)) => json!({
                "t": "mic_status",
                "ok": true,
                "action": "stop",
                "message": mic_stop_message(&info, false),
                "mic": info.snapshot,
            }),
        };
        send_reply(&tx, reply, true).await;
    });
}

/// `mic_play`：经车体喇叭（es8388 `aplay`）播放最近录制的音频。
async fn handle_mic_play(hub: &'static Hub, state: &ConnState, tx: &Sender<Message>) {
    if reject_legacy_audio(tx).await {
        return;
    }
    if let Err(e) = require_drive_auth(hub, state) {
        send_manual_error(tx, e).await;
        return;
    }
    let (job, playing_snap) = match crate::mic::begin_play() {
        Ok(pair) => pair,
        Err(e) => {
            send_reply(
                tx,
                json!({
                    "t": "mic_status",
                    "ok": false,
                    "action": "play_done",
                    "message": format!("播放录音失败：{e}"),
                    "mic": crate::mic::status_snapshot(),
                }),
                true,
            )
            .await;
            return;
        }
    };
    send_reply(
        tx,
        json!({
            "t": "mic_status",
            "ok": true,
            "action": "playing",
            "message": "",
            "mic": playing_snap,
        }),
        true,
    )
    .await;

    let tx = tx.clone();
    tokio::spawn(async move {
        let task = tokio::task::spawn_blocking(move || crate::mic::finish_play(job));
        let (ok, message, mic_snap) = match task.await {
            Err(e) => (
                false,
                format!("播放录音失败：{e}"),
                crate::mic::status_snapshot(),
            ),
            Ok(Err(e)) => (
                false,
                format!("播放录音失败：{e}"),
                crate::mic::status_snapshot(),
            ),
            Ok(Ok((dur, _dev, snap))) => (true, format!("录音播放完成（{:.1}s）", dur), snap),
        };
        send_reply(
            &tx,
            json!({
                "t": "mic_status",
                "ok": ok,
                "action": "play_done",
                "message": message,
                "mic": mic_snap,
            }),
            true,
        )
        .await;
    });
}

/// ros 模式走真实链路并等待真实结果；fake 模式保留假回执（无 AMCL）。
async fn handle_relocalize(
    hub: &'static Hub,
    state: &ConnState,
    msg: &Value,
    tx: &Sender<Message>,
) {
    if let Err(e) = require_drive_auth(hub, state) {
        send_manual_error(tx, e).await;
        return;
    }
    // 前端若带了位姿（旧协议），仅做合法性校验并记录；全局匹配以垫片实算为准。
    if let (Some(x), Some(y), Some(yaw)) = (
        msg.get("x").and_then(Value::as_f64),
        msg.get("y").and_then(Value::as_f64),
        msg.get("yaw").and_then(Value::as_f64),
    ) {
        if !x.is_finite() || !y.is_finite() || !yaw.is_finite() {
            send_manual_error(tx, "重定位位姿参数非法").await;
            return;
        }
    }
    if let Some(reason) = hub.relocalize_motion_guard() {
        send_reply(
            tx,
            json!({ "t": "relocalize_status", "ok": false, "message": reason }),
            true,
        )
        .await;
        return;
    }
    if !hub.relocalize_begin() {
        send_reply(
            tx,
            json!({ "t": "relocalize_status", "ok": false, "message": "重定位已在进行中" }),
            true,
        )
        .await;
        return;
    }
    if crate::ros::enabled() {
        let tx = tx.clone();
        tokio::spawn(async move {
            let (ok, detail) = crate::ros::request_relocalize_ros().await;
            hub.relocalize_end();
            if ok {
                let x = detail.get("x").and_then(Value::as_f64).unwrap_or(0.0);
                let y = detail.get("y").and_then(Value::as_f64).unwrap_or(0.0);
                let yaw_deg = detail.get("yaw_deg").and_then(Value::as_f64).unwrap_or(0.0);
                let hit = detail
                    .get("hit_ratio")
                    .and_then(Value::as_f64)
                    .unwrap_or(0.0);
                let ms = detail
                    .get("match_ms")
                    .and_then(Value::as_f64)
                    .unwrap_or(0.0);
                send_reply(
                    &tx,
                    json!({ "t": "relocalize_status", "ok": true, "x": x, "y": y,
                            "yaw": yaw_deg, "hit_ratio": hit, "match_ms": ms,
                            "message": format!(
                                "重定位完成：({x:+.2}, {y:+.2}) m，朝向 {yaw_deg:.1}°，匹配率 {:.0}%（{} ms）",
                                hit * 100.0, ms as i64) }),
                    true,
                )
                .await;
            } else {
                let e = detail
                    .get("error")
                    .and_then(Value::as_str)
                    .unwrap_or("重定位失败");
                send_reply(
                    &tx,
                    json!({ "t": "relocalize_status", "ok": false, "message": e }),
                    true,
                )
                .await;
            }
        });
        return;
    }
    // fake 模式：无 AMCL，保留假回执（本地 UI 演示）。
    let tx = tx.clone();
    tokio::spawn(async move {
        tokio::time::sleep(std::time::Duration::from_millis(1200)).await;
        hub.relocalize_end();
        send_reply(
            &tx,
            json!({ "t": "relocalize_status", "ok": true, "message": "已完成重定位校准（演示）" }),
            true,
        )
        .await;
    });
}

async fn handle_patrol_save(
    hub: &'static Hub,
    state: &ConnState,
    msg: &Value,
    tx: &Sender<Message>,
) {
    if let Err(e) = require_drive_auth(hub, state) {
        send_manual_error(tx, e).await;
        return;
    }
    let points = msg.get("points").cloned().unwrap_or(Value::Null);
    let map_id = msg
        .get("map_id")
        .and_then(Value::as_str)
        .map(str::to_string);
    let (ok, message) = hub.patrol_save(&points, map_id.as_deref());
    let mut frame = hub.patrol_status_frame();
    frame["t"] = json!("patrol_status");
    frame["ok"] = json!(ok);
    frame["message"] = json!(message);
    send_reply(tx, frame, true).await;
}

async fn handle_patrol_start(hub: &'static Hub, state: &ConnState, tx: &Sender<Message>) {
    if let Err(e) = require_drive_auth(hub, state) {
        send_manual_error(tx, e).await;
        return;
    }
    let _mapping_guard = crate::mapping::operation_lock().await;
    if let Some(error) = crate::mapping::navigation_error().await {
        let mut frame = hub.patrol_status_frame();
        frame["t"] = json!("patrol_status");
        frame["ok"] = json!(false);
        frame["message"] = json!(error);
        send_reply(tx, frame, true).await;
        return;
    }
    let (ok, message) = hub.patrol_start();
    let mut frame = hub.patrol_status_frame();
    frame["t"] = json!("patrol_status");
    frame["ok"] = json!(ok);
    frame["message"] = json!(message);
    send_reply(tx, frame, true).await;
}

/// Execute emergency stop (`motion_stop`) unconditionally as a safety fallback even when unauthenticated.
/// 作为安全兜底，`motion_stop`（停止 / 全局停止）在未登录状态下也允许直接触发执行。
async fn handle_motion_stop(hub: &'static Hub, _state: &ConnState, tx: &Sender<Message>) {
    hub.motion_stop();
    // ros 模式：撤回下游鉴权 + 取消在途 nav 目标（web_debug.py:935-947
    // lock_stop 第一动作；safety.rs:562-563 nav_cancel）。
    if crate::ros::enabled() {
        crate::ros::on_motion_stop();
    }
    let mut frame = hub.patrol_status_frame();
    frame["t"] = json!("patrol_status");
    frame["ok"] = json!(true);
    frame["message"] = json!("已全局停止");
    send_reply(tx, frame, true).await;
}

async fn handle_motion_rearm(hub: &'static Hub, state: &ConnState, tx: &Sender<Message>) {
    if let Err(e) = require_drive_auth(hub, state) {
        send_manual_error(tx, e).await;
        return;
    }
    let (ok, message) = hub.motion_rearm();
    // ros 模式：先补鉴权再发解停，两条命令同批按序（顺序铁律
    // web_debug.py:555-560；rearm_request 边沿触发永不补投）。
    if ok && crate::ros::enabled() {
        crate::ros::on_rearm_ok();
    }
    let mut frame = hub.patrol_status_frame();
    frame["t"] = json!("patrol_status");
    frame["ok"] = json!(ok);
    frame["message"] = json!(message);
    send_reply(tx, frame, true).await;
}

async fn handle_nav_goal(hub: &'static Hub, state: &ConnState, msg: &Value, tx: &Sender<Message>) {
    if let Err(e) = require_drive_auth(hub, state) {
        send_manual_error(tx, e).await;
        return;
    }
    let _mapping_guard = crate::mapping::operation_lock().await;
    if let Some(error) = crate::mapping::navigation_error().await {
        send_reply(
            tx,
            json!({"t": "nav_status", "state": "failed", "error": error}),
            true,
        )
        .await;
        return;
    }
    let x = msg.get("x").and_then(Value::as_f64);
    let y = msg.get("y").and_then(Value::as_f64);
    let th = msg.get("th").and_then(Value::as_f64);
    let (Some(x), Some(y)) = (x, y) else {
        send_manual_error(tx, "目标坐标不是数字").await;
        return;
    };
    // ros 模式走 ros::request_nav_goal：范围/间距校验 + 与巡逻共用单一
    // 在途目标槽（nav_goal.py:96-111；契约 risks#7）；fake 模式保持原样。
    let (ok, view) = if crate::ros::enabled() {
        crate::ros::request_nav_goal(x, y, th)
    } else {
        hub.nav_request(x, y, th)
    };
    let mut out = view;
    out["t"] = json!("nav_status");
    send_reply(tx, out, true).await;
    if !ok {
        let err = {
            let ctl = hub.control.lock().expect("control poisoned");
            ctl.nav.error.clone()
        };
        send_manual_error(tx, &err).await;
    }
}

async fn handle_nav_cancel(hub: &'static Hub, state: &ConnState, tx: &Sender<Message>) {
    if let Err(e) = require_drive_auth(hub, state) {
        send_manual_error(tx, e).await;
        return;
    }
    let (ok, view) = if crate::ros::enabled() {
        crate::ros::cancel_nav_goal()
    } else {
        hub.nav_cancel()
    };
    let mut out = view;
    out["t"] = json!("nav_status");
    send_reply(tx, out, true).await;
    if !ok {
        let err = {
            let ctl = hub.control.lock().expect("control poisoned");
            ctl.nav.error.clone()
        };
        send_manual_error(tx, &err).await;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Config;
    use std::path::PathBuf;
    use std::sync::OnceLock;

    #[test]
    fn sensor_restart_targets_camera_service_without_restarting_it() {
        assert_eq!(
            sensor_restart_target("camera"),
            Some(("iir-camera.service", "相机"))
        );
        assert_eq!(
            sensor_restart_target("lidar"),
            Some(("opi-robot.service", "雷达（视觉/雷达进程组）"))
        );
        assert_eq!(
            sensor_restart_target("chassis"),
            Some(("c50c-chassis.service", "底盘桥"))
        );
        assert_eq!(sensor_restart_target("unknown"), None);
    }

    fn test_hub() -> &'static Hub {
        static INIT: OnceLock<()> = OnceLock::new();
        INIT.get_or_init(|| {
            let cfg = Config {
                fake: true,
                port: 0,
                password_sha256: None,
                admin_token: Some("ws-test-token".into()),
                bridge_token: None,
                boot_marker: PathBuf::from("/tmp/c50c-ws-control-test-boot"),
            };
            let _ = safety::init_hub(&cfg);
        });
        safety::global()
    }

    fn make_state(conn: u64) -> (ConnState, mpsc::Receiver<Message>, Sender<Message>) {
        let (tx, rx) = mpsc::channel(16);
        let (interaction_jobs, _interaction_rx) = mpsc::channel(4);
        let (interaction_state, _interaction_watch) = watch::channel(0);
        let state = ConnState {
            conn,
            live: false,
            page: None,
            refused_once: false,
            last_msg_ms: safety::now_ms(),
            interaction_generation: 0,
            interaction_state,
            interaction_jobs,
        };
        (state, rx, tx)
    }

    /// Verify unauthenticated connections can view control & trigger motion_stop, while writes are rejected until token login.
    /// 验证未登录连接可只读进入控制页并触发急停，而其他控制写操作在令牌登录前一律被拒绝。
    // The global test lock is a std Mutex intentionally held across `.await`;
    // tokio::test uses a single-threaded runtime, so it cannot deadlock and it
    // serializes this global-state test against other modules' tests.
    // 全局测试锁为 std Mutex，故意跨 `.await` 持有；tokio::test 采用单线程
    // 运行时，不会死锁，并让此全局态用例与其他模块用例串行。
    #[tokio::test]
    #[allow(clippy::await_holding_lock)]
    async fn test_unauthenticated_readonly_estop_and_token_auth_flow() {
        let _guard = crate::test_support::lock_globals();
        let hub = test_hub();
        let prev_token = {
            let mut ctl = hub.control.lock().unwrap();
            ctl.admin_token.replace("ws-test-token".into())
        };
        let conn = hub.next_conn_id();
        let (mut state, mut rx, tx) = make_state(conn);

        // Entering control page without login keeps live=false silently (UI opens modal).
        // 未登录进入控制页保持 live=false 且不刷错误帧（由前端弹出登录框）。
        process_text(hub, &mut state, r#"{"t":"view","page":"control"}"#, &tx).await;
        assert!(!state.live);
        assert!(rx.try_recv().is_err());

        // Write operations without login are rejected with a login prompt.
        // 未登录执行恢复/导航等写操作会被拦截并返回请先登录提示。
        process_text(hub, &mut state, r#"{"t":"motion_rearm"}"#, &tx).await;
        let msg = match rx.recv().await.unwrap() {
            Message::Text(s) => serde_json::from_str::<Value>(&s).unwrap(),
            _ => panic!("expected text"),
        };
        assert_eq!(msg["t"], "manual_error");
        assert!(msg["message"].as_str().unwrap().contains("请先登录"));

        // Emergency stop succeeds even without login (safety fallback).
        // 急停 / 全局停止在未登录状态下仍可直接触发执行（安全兜底）。
        process_text(hub, &mut state, r#"{"t":"motion_stop"}"#, &tx).await;
        let stop_msg = match rx.recv().await.unwrap() {
            Message::Text(s) => serde_json::from_str::<Value>(&s).unwrap(),
            _ => panic!("expected text"),
        };
        assert_eq!(stop_msg["t"], "patrol_status");
        assert_eq!(stop_msg["ok"], true);
        assert_eq!(stop_msg["locked"], true);

        // Token login authenticates the WebSocket connection and allows writes.
        // 使用管理员令牌登录后放行后续控制写操作，退出后再次拦截。
        process_text(
            hub,
            &mut state,
            r#"{"t":"manual_login","token":"ws-test-token","session_id":"sess-ws-1"}"#,
            &tx,
        )
        .await;
        let auth_msg = match rx.recv().await.unwrap() {
            Message::Text(s) => serde_json::from_str::<Value>(&s).unwrap(),
            _ => panic!("expected text"),
        };
        assert_eq!(auth_msg["t"], "manual_auth");
        assert_eq!(auth_msg["ok"], true);
        assert!(hub.manual_authenticated(conn));

        process_text(hub, &mut state, r#"{"t":"manual_logout"}"#, &tx).await;
        let logout_msg = match rx.recv().await.unwrap() {
            Message::Text(s) => serde_json::from_str::<Value>(&s).unwrap(),
            _ => panic!("expected text"),
        };
        assert_eq!(logout_msg["t"], "manual_auth");
        assert_eq!(logout_msg["ok"], false);
        assert!(!hub.manual_authenticated(conn));

        hub.control.lock().unwrap().admin_token = prev_token;
    }

    #[tokio::test]
    #[allow(clippy::await_holding_lock)]
    async fn mapping_blocks_motion_start_commands_but_allows_stop() {
        use std::os::unix::fs::PermissionsExt;
        let _guard = crate::test_support::lock_globals();
        let directory = std::env::temp_dir().join(format!("iir-ws-map-{}", std::process::id()));
        std::fs::create_dir_all(&directory).unwrap();
        let script = directory.join("mapping-control.sh");
        std::fs::write(&script, "#!/bin/sh\necho recording\n").unwrap();
        std::fs::set_permissions(&script, std::fs::Permissions::from_mode(0o700)).unwrap();
        let previous = std::env::var_os("IIR_DEPLOY_DIR");
        unsafe {
            std::env::set_var("IIR_DEPLOY_DIR", &directory);
        }
        let hub = test_hub();
        let old_token = hub
            .control
            .lock()
            .unwrap()
            .admin_token
            .replace("ws-test-token".into());
        let (mut state, mut rx, tx) = make_state(hub.next_conn_id());
        process_text(
            hub,
            &mut state,
            r#"{"t":"manual_login","token":"ws-test-token","session_id":"map-test"}"#,
            &tx,
        )
        .await;
        let auth = rx.recv().await.unwrap();
        let Message::Text(text) = auth else {
            panic!("expected auth text")
        };
        let auth: Value = serde_json::from_str(&text).unwrap();
        assert_eq!(auth["ok"], true);
        process_text(hub, &mut state, r#"{"t":"view","page":"control"}"#, &tx).await;
        assert!(state.live);
        for (request, reply) in [
            (r#"{"t":"cruise_set","on":true}"#, "manual_error"),
            (r#"{"t":"patrol_start"}"#, "patrol_status"),
            (r#"{"t":"nav_goal","x":1.0,"y":1.0}"#, "nav_status"),
        ] {
            process_text(hub, &mut state, request, &tx).await;
            let received = tokio::time::timeout(std::time::Duration::from_secs(2), rx.recv())
                .await
                .expect("missing reply")
                .unwrap();
            let Message::Text(text) = received else {
                panic!("expected text")
            };
            let msg: Value = serde_json::from_str(&text).unwrap();
            assert_eq!(msg["t"], reply);
            assert!(text.contains("地图录入"), "{text}");
        }
        process_text(hub, &mut state, r#"{"t":"motion_stop"}"#, &tx).await;
        let Message::Text(text) = rx.recv().await.unwrap() else {
            panic!("expected text")
        };
        let msg: Value = serde_json::from_str(&text).unwrap();
        assert_eq!(msg["ok"], true);
        hub.control.lock().unwrap().admin_token = old_token;
        unsafe {
            if let Some(value) = previous {
                std::env::set_var("IIR_DEPLOY_DIR", value);
            } else {
                std::env::remove_var("IIR_DEPLOY_DIR");
            }
        }
        std::fs::remove_dir_all(directory).unwrap();
    }
}
