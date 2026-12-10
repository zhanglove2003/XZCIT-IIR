use super::*;
use crate::media;
use serde_json::json;

/// 测试共享进程级静态（OnceLock 全局 + 命令队列 + 媒体槽），必须串行。
/// 统一委托跨模块全局门闩，避免与 main::tests 并行竞争同一 HUB。
fn guard() -> std::sync::MutexGuard<'static, ()> {
    crate::test_support::lock_globals()
}

/// 测试装配：全局 OnceLock 幂等初始化（首个测试生效，后续复用）。
fn setup() -> &'static Config {
    static ONCE: OnceLock<Config> = OnceLock::new();
    ONCE.get_or_init(|| Config {
        fake: false,
        port: 0,
        password_sha256: None,
        admin_token: None,
        boot_marker: std::path::PathBuf::from("/tmp/c50c-web-next-test-boot"),
        bridge_token: Some("0123456789abcdef0123456789abcdef".to_string()),
    })
}

fn init_all() {
    let cfg = setup();
    init_token(cfg);
    let _ = crate::state::init_global("ros");
    let _ = safety::init_hub(cfg);
    reset_globals_for_test();
    let _ = raw_slot();
    let _ = queue_slot();
    let _ = intent_slot();
    let _ = acks_slot();
    let _ = SRV_EPOCH.get_or_init(|| 0);
    ENABLED.store(true, Ordering::Relaxed);
}

fn frame(t: &str, extra: Value) -> Value {
    let mut f = json!({ "t": t });
    if let (Value::Object(a), Value::Object(b)) = (&mut f, extra) {
        for (k, v) in b {
            a.insert(k, v);
        }
    }
    f
}

#[test]
fn test_inspection_capture_excludes_failed_cancelled_and_single_goal() {
    let _guard = guard();
    init_all();
    let hub = safety::global();
    queue_slot().st.lock().unwrap().ring.clear();
    for status in ["failed", "cancelled"] {
        {
            let mut ctl = hub.control.lock().unwrap();
            ctl.patrol.status = "running";
            ctl.patrol.sending_rid = Some(format!("patrol-{status}"));
            ctl.patrol.pending_rid = None;
            ctl.patrol.cancel_request = None;
        }
        assert!(apply_frame(&frame(
            "nav_result",
            json!({"rid": format!("patrol-{status}"), "status": status})
        )));
    }
    {
        let mut ctl = hub.control.lock().unwrap();
        ctl.patrol.sending_rid = None;
        ctl.patrol.pending_rid = None;
        ctl.nav.rid = Some("single-goal".into());
    }
    assert!(apply_frame(&frame(
        "nav_result",
        json!({"rid": "single-goal", "status": "succeeded"})
    )));
    assert!(
        !queue_slot()
            .st
            .lock()
            .unwrap()
            .ring
            .iter()
            .any(|cmd| cmd.body["c"] == "inspection_capture")
    );
}

#[test]
fn test_token_check_constant_time() {
    let _guard = guard();
    init_all();
    let mut h = HeaderMap::new();
    assert!(!token_ok(&h), "缺令牌必须 401");
    h.insert("x-bridge-token", "wrong".parse().unwrap());
    assert!(!token_ok(&h), "错令牌必须 401");
    h.insert(
        "x-bridge-token",
        "0123456789abcdef0123456789abcdef".parse().unwrap(),
    );
    assert!(token_ok(&h), "对令牌必须放行");
}

#[tokio::test]
#[allow(clippy::await_holding_lock)]
async fn bridge_routes_preserve_the_json_response_contract() {
    use axum::body::{Body, to_bytes};
    use axum::http::{Request, header};
    use tower::ServiceExt;

    let _guard = guard();
    init_all();
    let app = super::router(&Arc::new(setup().clone()));
    let frames = "/bridge/frames";
    let commands = "/bridge/commands?wait_ms=0";
    let mut cases = vec![
        (
            "POST",
            frames,
            r#"{"frames":[]}"#,
            setup().bridge_token.as_deref(),
            StatusCode::OK,
            json!({"ok":true,"accepted":0,"cmds_pending":false}),
        ),
        (
            "POST",
            frames,
            "{",
            setup().bridge_token.as_deref(),
            StatusCode::BAD_REQUEST,
            json!({"ok":false,"error":"bad_json"}),
        ),
        (
            "GET",
            commands,
            "",
            setup().bridge_token.as_deref(),
            StatusCode::OK,
            json!({"cmds":[],"cursor":0}),
        ),
    ];
    for (method, uri) in [("POST", frames), ("GET", commands)] {
        for token in [None, Some("wrong")] {
            cases.push((
                method,
                uri,
                "",
                token,
                StatusCode::UNAUTHORIZED,
                json!({"ok":false,"error":"unauthorized"}),
            ));
        }
    }
    for (method, uri, body, token, status, expected) in cases {
        let mut request = Request::builder().method(method).uri(uri);
        if let Some(token) = token {
            request = request.header("x-bridge-token", token);
        }
        let response = app
            .clone()
            .oneshot(request.body(Body::from(body)).unwrap())
            .await
            .unwrap();
        assert_eq!(response.status(), status, "{method} {uri}");
        assert_eq!(response.headers()[header::CONTENT_TYPE], "application/json");
        assert_eq!(response.headers()[header::CACHE_CONTROL], "no-store");
        let bytes = to_bytes(response.into_body(), 4096).await.unwrap();
        assert_eq!(serde_json::from_slice::<Value>(&bytes).unwrap(), expected);
    }
}

#[test]
fn test_pose_applier_accepts_the_ros_wire_contract() {
    let _guard = guard();
    init_all();
    let fixture: Value =
        serde_json::from_str(include_str!("../../deploy/fixtures/pose-frame.json")).unwrap();
    let sample = &fixture["frame"];
    let expected = &sample["pose"];
    assert!(apply_frame(sample));
    let pose = media::global().snapshot().pose.unwrap();
    assert_eq!(
        pose.position,
        (
            expected["x"].as_f64().unwrap(),
            expected["y"].as_f64().unwrap(),
            expected["th"].as_f64().unwrap(),
        )
    );
    assert!(!apply_frame(&frame(
        "pose",
        json!({ "pose": { "x": 0.0 } })
    )));
    let retained = media::global().snapshot().pose.unwrap();
    assert_eq!((retained.seq, retained.position), (pose.seq, pose.position));
}

#[test]
fn test_image_applier_accepts_the_ros_wire_contract() {
    let _guard = guard();
    init_all();
    let frames: Vec<Value> =
        serde_json::from_str(include_str!("../../deploy/fixtures/image-frames.json")).unwrap();
    for (index, sample) in frames.iter().enumerate() {
        assert!(apply_frame(sample));
        let media = media::global().snapshot();
        assert_eq!(media.image_seq as usize, index + 1);
        assert_eq!(media.image_b64.as_ref(), sample["d"].as_str().unwrap());
        assert_eq!(u64::from(media.image_w), sample["w"].as_u64().unwrap_or(0));
        assert_eq!(u64::from(media.image_h), sample["h"].as_u64().unwrap_or(0));
        assert_eq!(media.image_mime, sample["mime"].as_str().unwrap());
    }
    // 坏帧跳过不拒整批
    assert!(!apply_frame(&frame("img", json!({}))));
    assert!(!apply_frame(&frame("unknown_t", json!({}))));
}

#[test]
fn test_scan_applier_accepts_the_ros_wire_contract() {
    let _guard = guard();
    init_all();
    let fixture: Value =
        serde_json::from_str(include_str!("../../deploy/fixtures/scan-frame.json")).unwrap();
    let sample = &fixture["frame"];
    let expected: Vec<(f64, f64)> = serde_json::from_value(sample["p"].clone()).unwrap();
    assert!(apply_frame(sample));

    let media = media::global().snapshot();
    assert_eq!(media.scan_seq, 1);
    assert_eq!(media.scan_valid as u64, sample["n"].as_u64().unwrap());
    assert_eq!(media.scan.as_slice(), expected.as_slice());
}

#[test]
fn test_map_applier_decodes_and_binds_map_id() {
    let _guard = guard();
    init_all();
    let fixture: Value =
        serde_json::from_str(include_str!("../../deploy/fixtures/map-frame.json")).unwrap();
    let sample = &fixture["frame"];
    let d = sample["d"].as_str().unwrap();
    assert!(apply_frame(sample));
    let hub = safety::global();
    {
        let ctl = hub.control.lock().unwrap();
        assert_eq!(ctl.current_map_id.as_deref(), fixture["map_id"].as_str());
    }
    let media = media::global().snapshot();
    assert_eq!(media.grid.seq, 5);
    assert_eq!((media.grid.w, media.grid.h), (3, 1));
    assert_eq!(media.grid.res, 0.0625);
    assert_eq!((media.grid.ox, media.grid.oy), (-8.25, -8.0));
    assert_eq!(media.grid.data_b64.as_ref(), d);

    // The bridge may restart with a lower sequence and omit the resolution.
    assert!(apply_frame(&frame(
        "map",
        json!({ "seq": 1, "w": 1, "h": 3, "d": d })
    )));
    let after_restart = media::global().snapshot();
    assert_eq!(after_restart.grid.seq, 6);
    assert_eq!((after_restart.grid.w, after_restart.grid.h), (1, 3));
    assert_eq!(after_restart.grid.res, 0.05);
    assert_eq!(media.grid.seq, 5);
    assert_eq!((media.grid.w, media.grid.h), (3, 1));
}

#[test]
fn test_command_queue_edge_never_replayed() {
    let _guard = guard();
    init_all();
    let q = queue_slot();
    // 清场（幂等：测试进程共享静态队列）
    q.clear_undelivered();
    {
        let mut st = q.st.lock().unwrap();
        st.ring.clear();
        st.patrol_slot = None;
        st.last_cursor = 0;
    }
    let id_value = q.push(json!({ "c": "guard_authorize", "value": true }), true);
    let id_edge = q.push(json!({ "c": "rearm_request" }), false);
    let (cmds, cursor) = tokio::runtime::Runtime::new()
        .unwrap()
        .block_on(q.poll(0, 0));
    assert_eq!(cmds.len(), 2, "首次轮询应拿到值语义+边沿两条");
    assert_eq!(cursor, id_edge, "cursor 推进到最后一条");
    // cursor 之后的轮询：值语义补投（cursor 之前的不补）
    let (cmds2, _) = tokio::runtime::Runtime::new()
        .unwrap()
        .block_on(q.poll(id_edge, 0));
    assert!(cmds2.is_empty(), "cursor 已到最新：无命令");
    // 新值命令 + cursor 倒退（模拟重连）：值语义补投，边沿不补投
    let id_value2 = q.push(json!({ "c": "manual_cmd", "vx": 0.2, "wz": 0.0 }), true);
    let (cmds3, cursor3) = tokio::runtime::Runtime::new()
        .unwrap()
        .block_on(q.poll(0, 0));
    let kinds: Vec<&str> = cmds3
        .iter()
        .map(|c| c.get("c").and_then(Value::as_str).unwrap_or(""))
        .collect();
    assert!(
        kinds.contains(&"guard_authorize"),
        "值语义命令按 cursor 补投"
    );
    assert!(kinds.contains(&"manual_cmd"));
    assert!(!kinds.contains(&"rearm_request"), "边沿命令绝不重放");
    assert!(kinds.iter().any(|k| *k == "manual_cmd"));
    let _ = id_value2;
    // bridge_hello 清空未投递（垫片保持自己的 cursor，不回退重放）
    let _id_pending = q.push(json!({ "c": "manual_cmd", "vx": 0.0, "wz": 0.0 }), true);
    assert!(q.pending(), "push 后应有未投递命令");
    q.clear_undelivered();
    let (cmds4, _) = tokio::runtime::Runtime::new()
        .unwrap()
        .block_on(q.poll(cursor3, 0));
    assert!(
        cmds4.is_empty(),
        "hello 后未投递队列必须清空（按垫片当前 cursor）"
    );
    assert!(!q.pending());
    let _ = id_value;
}

#[test]
fn test_command_queue_stale_cursor_resets_across_restart() {
    let _guard = guard();
    init_all();
    let q = queue_slot();
    {
        let mut st = q.st.lock().unwrap();
        st.ring.clear();
        st.patrol_slot = None;
        st.last_cursor = 0;
    }
    let id = q.push(json!({ "c": "guard_authorize", "value": true }), true);
    let stale_cursor = id + 1000;
    let (cmds, cursor) = tokio::runtime::Runtime::new()
        .unwrap()
        .block_on(q.poll(stale_cursor, 0));
    assert_eq!(cmds.len(), 1, "旧进程大 cursor 应自动归零并投递新命令");
    assert_eq!(cursor, id, "返回游标同步到新进程命令 id");
}

#[test]
fn test_relocalize_enqueues_global_match_edge_command() {
    // 全局匹配重定位：命令体只有 {c:"relocalize"}（位姿由垫片用
    // /map+/scan 实算，不依赖前端先验），边沿触发不重放。
    let _guard = guard();
    init_all();
    let q = queue_slot();
    q.clear_undelivered();
    {
        let mut st = q.st.lock().unwrap();
        st.ring.clear();
        st.patrol_slot = None;
        st.last_cursor = 0;
    }
    let id = q.push(json!({ "c": "relocalize" }), false);
    assert!(id > 0);
    let (cmds, cursor) = tokio::runtime::Runtime::new()
        .unwrap()
        .block_on(q.poll(0, 0));
    assert_eq!(cmds.len(), 1);
    let c = &cmds[0];
    assert_eq!(c.get("c").and_then(Value::as_str), Some("relocalize"));
    assert_eq!(
        c.get("id").and_then(Value::as_u64),
        Some(id),
        "命令带自身 id 供 cmd_ack 回执"
    );
    // 边沿触发：poll 过即不重放
    let (cmds2, _) = tokio::runtime::Runtime::new()
        .unwrap()
        .block_on(q.poll(cursor, 0));
    assert!(cmds2.is_empty(), "relocalize 是边沿命令，绝不重放");
}

#[test]
fn test_manual_intent_reconcile_emits_zero() {
    let _guard = guard();
    init_all();
    let hub = safety::global();
    {
        // 登记一个已登录连接并接管手动（直接操作 Control，等价
        // manual_login + manual_start 的落库结果）。
        let mut ctl = hub.control.lock().unwrap();
        ctl.manual.authenticated.insert(42);
        ctl.manual.owner = Some(42);
        ctl.manual.cmd = (0.2, 0.0);
        ctl.manual.last_heartbeat_ms = safety::now_ms();
    }
    flush_manual_cmd();
    {
        let st = queue_slot().st.lock().unwrap();
        let last = st.ring.back().unwrap();
        assert_eq!(
            last.body.get("c").and_then(Value::as_str),
            Some("manual_cmd")
        );
        assert_eq!(last.body.get("vx").and_then(Value::as_f64), Some(0.2));
        assert!(last.replayable);
    }
    // 清零（等价 manual_stop / manual_tick 超时 / conn_closed 的结果）
    {
        let mut ctl = hub.control.lock().unwrap();
        ctl.manual.owner = None;
        ctl.manual.cmd = (0.0, 0.0);
    }
    flush_manual_cmd();
    {
        let st = queue_slot().st.lock().unwrap();
        let last = st.ring.back().unwrap();
        assert_eq!(
            last.body.get("c").and_then(Value::as_str),
            Some("manual_zero")
        );
    }
    // 幂等：再对账不发重复 manual_zero
    let before = queue_slot().st.lock().unwrap().next_id;
    flush_manual_cmd();
    assert_eq!(
        queue_slot().st.lock().unwrap().next_id,
        before,
        "无变化不再派发"
    );
}

#[test]
fn test_license_forward_and_authorize_true() {
    let _guard = guard();
    init_all();
    on_license_accepted("sess-1", 7, 350);
    let st = queue_slot().st.lock().unwrap();
    let kinds: Vec<(&str, bool)> = st
        .ring
        .iter()
        .map(|c| {
            (
                c.body.get("c").and_then(Value::as_str).unwrap_or(""),
                c.replayable,
            )
        })
        .collect();
    assert!(kinds.contains(&("license_forward", true)));
    assert!(kinds.contains(&("guard_authorize", true)));
    let fwd = st
        .ring
        .iter()
        .find(|c| c.body.get("c").and_then(Value::as_str) == Some("license_forward"))
        .unwrap();
    let frame = fwd.body.get("frame").unwrap();
    // 下游 guard（motion_guard.py License.check）要求 session int≥1：
    // 浏览器 hex 会话经稳定映射转 int（评审 high-1）。
    let sess = frame.get("session").and_then(Value::as_i64);
    assert!(
        sess.is_some_and(|v| v >= 1),
        "session 必须 int≥1: {:?}",
        frame
    );
    assert_eq!(
        frame.get("seq").and_then(Value::as_i64),
        Some(7),
        "seq 原样转发"
    );
    let exp = frame.get("expires_mono").and_then(Value::as_f64).unwrap();
    // 锚点是 boot 相对单调（/proc/uptime），必须大于进程 uptime 秒
    // （boot 相对时间 ≥ 进程运行时间；guard 用 time.monotonic 比较）。
    assert!(
        exp > safety::now_ms() as f64 / 1000.0,
        "expires_mono 锚点必须是 boot 相对: {} vs uptime {}s",
        exp,
        safety::now_ms() as f64 / 1000.0
    );
}

#[test]
fn test_session_int_mapping_stable_and_takeover() {
    let _guard = guard();
    init_all();
    let a1 = session_int("aa11");
    let a2 = session_int("aa11");
    assert_eq!(
        a1, a2,
        "同一浏览器会话恒映射同一 int（guard session_mismatch 比较）"
    );
    assert!(a1 >= 1);
    let b1 = session_int("bb22");
    assert_ne!(a1, b1, "页面接管（新 hex）分配新 int");
    assert!(b1 > a1, "新会话号递增");
}

#[test]
fn test_goal_timeout_branch_emits_withdraw_and_cancel() {
    // 回归评审 high-2：15s 在途超时分支在已持 intent 锁的上下文里
    // 撤回授权——若 force_authorize_false 重入 intent_slot（std Mutex
    // 非重入）本测试会永久挂死（死锁），修复后应正常发出
    // guard_authorize(false) + nav_cancel 并锁停。
    let _guard = guard();
    init_all();
    let hub = safety::global();
    let now = safety::now_ms();
    {
        let mut ctl = hub.control.lock().unwrap();
        ctl.patrol.status = "running";
        ctl.locked = false;
        ctl.patrol.sending_rid = Some("p0-0-1".to_string());
        ctl.nav.rid = Some("p0-0-1".to_string());
        ctl.nav.state = "sending";
        ctl.nav.goal_t_ms = Some(now); // 刚派发；把判定时钟推到 16s 后
    }
    nav_housekeeping_at(now + safety::NAV_GOAL_TIMEOUT_MS + 1000);
    {
        let ctl = hub.control.lock().unwrap();
        assert_eq!(ctl.patrol.status, "stopped");
        assert_eq!(ctl.patrol.stop_reason, "goal_timeout");
        assert!(ctl.locked, "goal_timeout 必须锁停");
        assert_eq!(ctl.nav.rid, None);
    }
    {
        let intent = intent_slot().lock().unwrap();
        assert_eq!(intent.last_authorize, Some(false), "超时分支必须撤回授权");
    }
    {
        let st = queue_slot().st.lock().unwrap();
        assert!(
            st.ring.iter().any(|c| {
                c.body.get("c").and_then(Value::as_str) == Some("guard_authorize")
                    && c.body.get("value") == Some(&Value::Bool(false))
            }),
            "guard_authorize(false) 必须入队"
        );
        assert!(
            st.ring.iter().any(|c| {
                c.body.get("c").and_then(Value::as_str) == Some("nav_cancel")
                    && c.body.get("rid").and_then(Value::as_str) == Some("p0-0-1")
            }),
            "nav_cancel 必须入队"
        );
    }
    // 测试卫生：本测试设置的 ctl 全局状态（cancel_request/locked/在途
    // rid）必须清掉——共享 ctl 的后续测试（如
    // test_nav_result_patrol_advance_and_fail_lock 派发同形 rid
    // "p0-0-…"）会因遗留 cancel_request 走取消分支而断言失败。
    {
        let mut ctl = hub.control.lock().unwrap();
        ctl.patrol.cancel_request = None;
        ctl.patrol.sending_rid = None;
        ctl.patrol.pending_rid = None;
        ctl.patrol.status = "idle";
        ctl.patrol.stop_reason.clear();
        ctl.locked = false;
        ctl.lock_reason.clear();
        ctl.nav.state = "idle";
        ctl.nav.rid = None;
        ctl.nav.goal_t_ms = None;
        ctl.nav.result.clear();
        ctl.nav.error.clear();
    }
}

#[test]
fn test_ring_overflow_drops_delivered_first() {
    // 评审 low：环形溢出优先丢已投递条目（补投已消费），未投递的
    // 值语义命令（license_forward 积压）尽可能保留。
    let _guard = guard();
    init_all();
    // 预塞未投递值语义命令 CMD_RING_MAX 条（license_forward 形态）
    for i in 0..CMD_RING_MAX {
        queue_slot().push(json!({ "c": "license_forward", "marker": i }), true);
    }
    // 消费一半（cursor 推进 → 前一半 delivered）
    let (_, _) = {
        // poll 是 async——用 handleblock_on 不引 tokio 依赖到测试线程，
        // 这里直接手动标记已投递等价：前 CMD_RING_MAX/2 条标记 delivered
        let mut st = queue_slot().st.lock().unwrap();
        for (i, c) in st.ring.iter_mut().enumerate() {
            if i < CMD_RING_MAX / 2 {
                c.delivered = true;
            }
        }
        (0u64, 0u64)
    };
    // 再压入 CMD_RING_MAX/2 条 → 触发溢出
    for i in 0..CMD_RING_MAX / 2 {
        queue_slot().push(json!({ "c": "license_forward", "marker": 1000 + i }), true);
    }
    let st = queue_slot().st.lock().unwrap();
    assert!(st.ring.len() <= CMD_RING_MAX);
    // 已投递的前一半应被优先清出
    let delivered_left = st.ring.iter().filter(|c| c.delivered).count();
    // 未投递的原 CMD_RING_MAX/2 条中较新部分应保留
    let undelivered = st.ring.iter().filter(|c| !c.delivered).count();
    assert!(
        undelivered > 0,
        "sanity: undelivered entries must survive overflow"
    );
    assert!(
        delivered_left < CMD_RING_MAX / 2,
        "溢出应优先丢已投递条目: delivered_left={} undelivered={}",
        delivered_left,
        undelivered
    );
}

#[test]
fn test_rearm_batch_order_authorize_first() {
    let _guard = guard();
    init_all();
    on_rearm_ok();
    let st = queue_slot().st.lock().unwrap();
    let kinds: Vec<&str> = st
        .ring
        .iter()
        .map(|c| c.body.get("c").and_then(Value::as_str).unwrap_or(""))
        .collect();
    let a = kinds.iter().position(|k| *k == "guard_authorize").unwrap();
    let r = kinds.iter().position(|k| *k == "rearm_request").unwrap();
    assert!(a < r, "先补鉴权再发解停（顺序铁律 web_debug.py:555-560）");
    let rearm = st
        .ring
        .iter()
        .find(|c| c.body.get("c").and_then(Value::as_str) == Some("rearm_request"))
        .unwrap();
    assert!(!rearm.replayable, "rearm_request 边沿触发永不补投");
}

#[test]
fn test_mileage_integration_trapezoid() {
    let _guard = guard();
    let mut m = MileageIntegrator::default();
    m.update(1000, 1000); // 1 m/s @ t=1s：首帧只记录
    m.update(1000, 1500); // dt=0.5s（=MAX_STEP_S）@ 1 m/s → +0.5m
    m.update(1000, 4000); // dt=2.5s > 0.5s：丢帧不计入
    assert!(
        (m.trip() - 0.5).abs() < 1e-9,
        "正常步长积分 + 丢帧期间不计入"
    );
}

#[test]
fn test_rate_meter_window() {
    let _guard = guard();
    let mut r = RateMeter::new(2.0);
    assert_eq!(r.tick(0), 0.0);
    assert_eq!(r.tick(1000), 0.0, "窗口内保持上次值");
    assert_eq!(r.tick(2500), 1.2, "窗口到期：n=3 / dt=2.5s → 1.2Hz");
    assert_eq!(r.value(), 1.2);
}

#[test]
fn test_drive_safety_view_ttl() {
    let _guard = guard();
    let now = 100_000;
    let payload = json!({ "allowed": true, "reason": "ok", "seq": 3, "ttl_s": 1.0 });
    let v = drive_safety_view_of(Some(&payload), Some(now - 500), now);
    assert_eq!(v.state, "fresh");
    assert_eq!(v.allowed, Some(true));
    let v2 = drive_safety_view_of(Some(&payload), Some(now - 1500), now);
    assert_eq!(v2.state, "stale", "超 ttl 必须置 stale");
    assert_eq!(v2.allowed, None, "过期许可不等于允许");
    let v3 = drive_safety_view_of(None, None, now);
    assert_eq!(v3.state, "unknown");
}

#[test]
fn test_nav_result_patrol_advance_and_fail_lock() {
    let _guard = guard();
    init_all();
    let hub = safety::global();
    {
        let mut ctl = hub.control.lock().unwrap();
        ctl.patrol.route = Some(safety::Route {
            map_id: "map".into(),
            points: vec![(1.0, 1.0), (2.0, 1.0), (2.0, 2.0)],
        });
        ctl.patrol.status = "running";
        ctl.patrol.index = 0;
        ctl.patrol.laps = 0;
        ctl.current_map_id = Some("map".into());
        ctl.locked = false;
    }
    // 派发（对账路径）
    nav_housekeeping_and_dispatch();
    let rid = {
        let ctl = hub.control.lock().unwrap();
        ctl.patrol.sending_rid.clone().unwrap()
    };
    assert_eq!(
        ctl_rid(&hub),
        rid,
        "单一在途目标槽：nav.rid == patrol.sending_rid"
    );
    // accepted → pending
    assert!(apply_frame(&frame(
        "nav_result",
        json!({ "rid": rid, "status": "accepted", "text": "" })
    )));
    {
        let ctl = hub.control.lock().unwrap();
        assert_eq!(ctl.patrol.pending_rid.as_deref(), Some(rid.as_str()));
        assert!(ctl.patrol.sending_rid.is_none());
        assert_eq!(ctl.nav.state, "active");
    }
    // succeeded → index+1
    assert!(apply_frame(&frame(
        "nav_result",
        json!({ "rid": rid, "status": "succeeded", "text": "到达目标" })
    )));
    {
        let ctl = hub.control.lock().unwrap();
        assert_eq!(ctl.patrol.index, 1);
        assert_eq!(ctl.patrol.laps, 0);
    }
    {
        let st = queue_slot().st.lock().unwrap();
        let captures: Vec<_> = st
            .ring
            .iter()
            .filter(|cmd| cmd.body["c"] == "inspection_capture")
            .collect();
        assert_eq!(captures.len(), 1);
        assert_eq!(captures[0].body["index"], 0);
        assert!(!captures[0].replayable);
    }
    assert!(!apply_frame(&frame(
        "nav_result",
        json!({"rid": rid, "status": "succeeded"})
    )));
    {
        let st = queue_slot().st.lock().unwrap();
        assert_eq!(
            st.ring
                .iter()
                .filter(|cmd| cmd.body["c"] == "inspection_capture")
                .count(),
            1
        );
    }
    // failed → 锁停
    nav_housekeeping_and_dispatch(); // 派发第二个航点
    let rid2 = {
        let ctl = hub.control.lock().unwrap();
        let r = ctl.patrol.sending_rid.clone().unwrap();
        // 直接把它当作 accepted 后 failed
        r
    };
    apply_frame(&frame(
        "nav_result",
        json!({ "rid": rid2, "status": "accepted", "text": "" }),
    ));
    apply_frame(&frame(
        "nav_result",
        json!({ "rid": rid2, "status": "failed", "text": "导航中止（规划/控制失败）" }),
    ));
    {
        let ctl = hub.control.lock().unwrap();
        assert_eq!(ctl.patrol.status, "stopped");
        assert_eq!(ctl.patrol.stop_reason, "nav_failed");
        assert!(ctl.locked, "_fail 必须锁停（patrol.py:574-576）");
    }
    // intent：authorize 已被 force_authorize_false 置 Some(false)
    {
        let intent = intent_slot().lock().unwrap();
        assert_eq!(intent.last_authorize, Some(false));
    }
    // 锁停中的迟到接受 → 立即取消
    nav_housekeeping_and_dispatch(); // 巡逻已 stopped，不派发
    let late_rid = "late-rid-unknown-1";
    apply_frame(&json!({ "t": "nav_result", "rid": late_rid, "status": "accepted" }));
    {
        let st = queue_slot().st.lock().unwrap();
        let cancelled = st.ring.iter().any(|c| {
            c.body.get("c").and_then(Value::as_str) == Some("nav_cancel")
                && c.body.get("rid").and_then(Value::as_str) == Some(late_rid)
        });
        assert!(cancelled, "未知/迟到接受必须立即取消（patrol.py:521-541）");
    }
}

fn ctl_rid(hub: &safety::Hub) -> String {
    hub.control.lock().unwrap().nav.rid.clone().unwrap()
}

#[test]
fn test_assemble_status_from_raw() {
    let _guard = guard();
    init_all();
    apply_frame(&frame(
        "chassis",
        json!({ "voltage_mv": 24150, "vx_mm_s": 150, "vy_mm_s": 0,
                    "yaw_rate_mrad_s": 20, "stop_flag": 0,
                    "ultrasonic_front_mm": 1200, "level": 0, "message": "ok" }),
    ));
    apply_frame(&frame("imu", json!({ "hz": 19.8 })));
    apply_frame(&frame(
        "cmd",
        json!({ "which": "nav", "vx": 0.3, "vy": 0.0, "wz": -0.1 }),
    ));
    apply_frame(&frame(
        "probe",
        json!({ "nodes_seen": { "camera_node": true, "lidar_node": true,
                    "chassis_status_node": true },
                    "safety": { "drive_enable": true, "drive_input_enable": true,
                    "drive_firmware_protocol": "baseline", "online": true,
                    "source": "在线节点 c50c_uart3_node" } }),
    ));
    apply_frame(&frame("bridge_hello", json!({ "topics": {} })));
    assemble_status();
    let st = crate::state::global().snapshot();
    assert_eq!(st.mode, "ros");
    assert_eq!(st.chassis.state, "fresh");
    assert_eq!(st.chassis.voltage_v, Some(24.15));
    assert_eq!(st.chassis.vx_m_s, Some(0.15));
    assert_eq!(st.chassis.mileage_m, Some(0.0), "单帧只记录不积分");
    assert_eq!(st.imu.hz, Some(19.8));
    assert_eq!(st.cmd.nav.state, "fresh");
    assert_eq!(st.cmd.nav.vx_m_s, Some(0.3));
    assert_eq!(st.battery.percent, Some(100), "(24.15-20.5)/3.0 → 100%");
    assert_eq!(st.nodes.c50c_uart3_node, "online");
    assert_eq!(st.nodes.web_bridge, "online", "hello 后 10s 活性窗口内");
    assert!(st.task.channel);
}

#[test]
fn test_manual_task_status_preserves_the_wire_contract() {
    let _guard = guard();
    init_all();
    let initial = serde_json::to_value(StatusPayload::initial("ros", 0)).unwrap();
    assert_eq!(initial.pointer("/task/manual"), Some(&Value::Null));

    let nav_frame = frame("cmd", json!({ "which": "nav", "vx": 0.3, "wz": 0.0 }));
    assert!(apply_frame(&nav_frame));
    let store = crate::state::global();
    assemble_status();
    let task = serde_json::to_value(store.snapshot().task).unwrap();
    assert_eq!(task["state"], "nav");
    assert_eq!(
        task["manual"],
        json!({
            "active": false, "input": 0.0, "direction": "forward",
            "remaining": null, "beats": 0, "stops": 0
        })
    );

    let hub = safety::global();
    let deadline = safety::now_ms() + 10_123;
    {
        let mut ctl = hub.control.lock().unwrap();
        let manual = &mut ctl.manual;
        manual.owner = Some(42);
        manual.speed = 0.25;
        manual.direction = "left".to_string();
        manual.deadline_ms = Some(deadline);
        manual.beats = 5;
        manual.stops = 2;
    }
    assert!(apply_frame(&nav_frame));
    let before = safety::now_ms();
    assemble_status();
    let after = safety::now_ms();
    let task = serde_json::to_value(store.snapshot().task).unwrap();
    assert_eq!(task["state"], "manual");
    let remaining = task["manual"]["remaining"].as_f64().unwrap();
    let remaining_at = |now| deadline.saturating_sub(now) as f64 / 1_000.0;
    assert!((remaining_at(after)..=remaining_at(before)).contains(&remaining));
    assert_eq!(
        task["manual"],
        json!({
            "active": true, "input": 0.25, "direction": "left",
            "remaining": remaining, "beats": 5, "stops": 2
        })
    );

    hub.control.lock().unwrap().manual.deadline_ms = Some(0);
    assemble_status();
    let task = serde_json::to_value(store.snapshot().task).unwrap();
    assert_eq!(task["manual"]["remaining"], 0.0);
}

#[test]
fn test_battery_display_filter_monotonic_discharge() {
    let mut f = BatteryDisplayFilter::default();
    // Start at 23.16 V -> 23.2 V (90% on [20.5, 23.5]).
    f.update(23160, Some(false));
    let first = f.build_view(Some(23.16));
    assert_eq!(first.voltage_v, Some(23.2));
    assert_eq!(first.percent, Some(90));

    // 50 mV ripple in 23.12..23.18 V must not flip 23.2 <-> 23.1.
    for mv in [23130, 23170, 23120, 23180, 23135] {
        f.update(mv, Some(false));
        let v = f.build_view(Some(mv as f64 / 1000.0));
        assert_eq!(v.voltage_v, Some(23.2));
        assert_eq!(v.percent, Some(90));
    }

    // Sustained drop below prev_v - 0.08 steps down cleanly, and never climbs back up.
    for _ in 0..40 {
        f.update(23050, Some(false));
    }
    let dropped = f.build_view(Some(23.05));
    assert!(dropped.voltage_v.unwrap() <= 23.1);
    let dropped_v = dropped.voltage_v.unwrap();
    let dropped_pct = dropped.percent.unwrap();
    for _ in 0..40 {
        f.update(23190, Some(false));
    }
    let after_bump = f.build_view(Some(23.19));
    assert!(after_bump.voltage_v.unwrap() <= dropped_v);
    assert!(after_bump.percent.unwrap() <= dropped_pct);
}

#[test]
fn test_frame_batch_limit_constant() {
    let _guard = guard();
    assert!(FRAME_BATCH_MAX == 256);
    assert!(BODY_LIMIT_BYTES == 8 * 1024 * 1024);
    assert!(
        BRIDGE_OFFLINE_MS == 10_000,
        "活性窗口必须大于 probe 周期 3s"
    );
}

#[test]
fn test_cmd_ack_preserves_detail() {
    let _guard = guard();
    init_all();
    assert!(RELOCALIZE_ACK_TIMEOUT_MS >= 30_000);
    let (tx, mut rx) = tokio::sync::oneshot::channel();
    acks_slot()
        .lock()
        .expect("acks poisoned")
        .insert(999_001, tx);
    assert!(apply_frame(&json!({
        "t": "cmd_ack",
        "id": 999_001,
        "ok": true,
        "error": null,
        "detail": {
            "x": -0.005,
            "y": 0.005,
            "yaw_deg": -1.0,
            "hit_ratio": 0.93,
            "match_ms": 3150.0,
        }
    })));
    let ack = rx.try_recv().expect("cmd_ack must resolve oneshot");
    assert_eq!(ack.get("ok").and_then(Value::as_bool), Some(true));
    let detail = ack.get("detail").expect("detail must be preserved");
    assert_eq!(detail.get("x").and_then(Value::as_f64), Some(-0.005));
    assert_eq!(detail.get("y").and_then(Value::as_f64), Some(0.005));
    assert_eq!(detail.get("yaw_deg").and_then(Value::as_f64), Some(-1.0));
    assert_eq!(detail.get("hit_ratio").and_then(Value::as_f64), Some(0.93));
    assert_eq!(detail.get("match_ms").and_then(Value::as_f64), Some(3150.0));
}

#[test]
fn test_nav_rejections_preserve_the_public_view() {
    let _guard = guard();
    init_all();
    let hub = safety::global();

    let (ok, view) = cancel_nav_goal();
    assert!(!ok);
    assert_eq!(
        view,
        json!({
            "state": "idle", "goal": null, "age": null,
            "feedback": null, "feedback_age": null, "result": "",
            "error": "当前没有导航目标", "plan_error": "", "client": false, "seq": 0
        })
    );

    assert!(apply_frame(&frame("bridge_hello", json!({ "topics": {} }))));
    assert!(apply_frame(&frame("probe", json!({ "nav_ready": true }))));
    {
        let mut ctl = hub.control.lock().unwrap();
        ctl.nav.state = "active";
        ctl.nav.goal = Some(safety::Goal {
            x: 1.25,
            y: -0.5,
            yaw: None,
        });
        ctl.nav.goal_t_ms = Some(u64::MAX);
        ctl.nav.seq = 7;
        ctl.nav.result = "accepted".to_string();
    }
    let (ok, view) = request_nav_goal(f64::NAN, 1.0, None);
    assert!(!ok);
    assert_eq!(
        view,
        json!({
            "state": "active", "goal": {"x": 1.25, "y": -0.5, "yaw": null}, "age": 0.0,
            "feedback": null, "feedback_age": null, "result": "accepted",
            "error": "目标坐标不是数字", "plan_error": "", "client": true, "seq": 7
        })
    );
    assert_eq!(hub.nav_view(), view);
    assert!(queue_slot().st.lock().unwrap().ring.is_empty());
}

#[test]
fn test_cancel_nav_goal_clears_failed_and_active_goal() {
    let _guard = guard();
    init_all();
    let hub = safety::global();
    // 1) 残留 failed 状态 + goal → cancel_nav_goal 必须清零并回到 idle
    {
        let mut ctl = hub.control.lock().unwrap();
        ctl.nav.state = "failed";
        ctl.nav.goal = Some(safety::Goal {
            x: 3.81,
            y: -0.30,
            yaw: None,
        });
        ctl.nav.goal_t_ms = Some(1234);
        ctl.nav.error = "导航中止（规划/控制失败）".to_string();
        ctl.nav.rid = None;
        ctl.patrol.status = "idle";
        ctl.patrol.sending_rid = None;
        ctl.patrol.pending_rid = None;
    }
    let (ok, view) = cancel_nav_goal();
    assert!(ok, "失败残留目标必须允许被清除");
    assert_eq!(view.get("state").and_then(Value::as_str), Some("idle"));
    assert!(view.get("goal").is_some_and(Value::is_null));
    {
        let ctl = hub.control.lock().unwrap();
        assert!(ctl.nav.goal.is_none());
        assert!(ctl.nav.error.is_empty());
    }
    assert!(
        queue_slot().st.lock().unwrap().ring.is_empty(),
        "无在途 rid 时不发 nav_cancel"
    );

    // 2) 已在 idle 且无目标时再次取消应拒并提示
    let (ok2, view2) = cancel_nav_goal();
    assert!(!ok2);
    assert_eq!(
        view2.get("error").and_then(Value::as_str),
        Some("当前没有导航目标")
    );

    // 3) 进行中的目标 → 回 idle、清 goal、下发 nav_cancel
    {
        let mut ctl = hub.control.lock().unwrap();
        ctl.nav.state = "active";
        ctl.nav.goal = Some(safety::Goal {
            x: 0.0,
            y: 0.0,
            yaw: Some(0.0),
        });
        ctl.nav.rid = Some("m42".to_string());
    }
    let (ok3, view3) = cancel_nav_goal();
    assert!(ok3);
    assert_eq!(view3.get("state").and_then(Value::as_str), Some("idle"));
    assert_eq!(
        view3.get("result").and_then(Value::as_str),
        Some("canceled")
    );
    assert!(view3.get("goal").is_some_and(Value::is_null));
    let st = queue_slot().st.lock().unwrap();
    assert!(st.ring.iter().any(|c| {
        c.body.get("c").and_then(Value::as_str) == Some("nav_cancel")
            && c.body.get("rid").and_then(Value::as_str) == Some("m42")
    }));
}

#[test]
fn test_cancel_nav_goal_stops_patrol_and_prevents_redispatch() {
    let _guard = guard();
    init_all();
    let hub = safety::global();
    {
        let mut ctl = hub.control.lock().unwrap();
        ctl.patrol.route = Some(safety::Route {
            map_id: "map".into(),
            points: vec![(1.0, 0.0), (2.0, 0.0)],
        });
        ctl.patrol.status = "running";
        ctl.patrol.index = 0;
        ctl.patrol.laps = 0;
        ctl.current_map_id = Some("map".into());
        ctl.locked = false;
        ctl.user_locked = false;
    }
    nav_housekeeping_and_dispatch();
    let rid = {
        let ctl = hub.control.lock().unwrap();
        ctl.patrol
            .sending_rid
            .clone()
            .expect("patrol waypoint dispatched")
    };
    assert!(apply_frame(&frame(
        "nav_result",
        json!({ "rid": rid, "status": "accepted", "text": "" })
    )));
    {
        let ctl = hub.control.lock().unwrap();
        assert_eq!(ctl.patrol.pending_rid.as_deref(), Some(rid.as_str()));
        assert_eq!(ctl.nav.state, "active");
    }
    queue_slot().st.lock().unwrap().ring.clear();

    // 取消导航必须同步停掉巡航、清空 nav 槽、发 nav_cancel + manual_zero
    let (ok, view) = cancel_nav_goal();
    assert!(ok);
    assert_eq!(view.get("state").and_then(Value::as_str), Some("idle"));
    assert!(view.get("goal").is_some_and(Value::is_null));
    {
        let ctl = hub.control.lock().unwrap();
        assert_eq!(ctl.patrol.status, "stopped");
        assert_eq!(ctl.patrol.stop_reason, "nav_cancelled");
        assert!(ctl.nav.goal.is_none());
    }
    {
        let st = queue_slot().st.lock().unwrap();
        assert!(st.ring.iter().any(|c| {
            c.body.get("c").and_then(Value::as_str) == Some("nav_cancel")
                && c.body.get("rid").and_then(Value::as_str) == Some(rid.as_str())
        }));
        assert!(
            st.ring
                .iter()
                .any(|c| { c.body.get("c").and_then(Value::as_str) == Some("manual_zero") }),
            "取消在途导航必须下发 manual_zero 立即刹停"
        );
    }

    // 取消回执到达后再跑 20Hz 对账，绝不可重新派发巡航目标
    queue_slot().st.lock().unwrap().ring.clear();
    assert!(apply_frame(&frame(
        "nav_result",
        json!({ "rid": rid, "status": "cancelled", "text": "已取消" })
    )));
    nav_housekeeping_and_dispatch();
    {
        let ctl = hub.control.lock().unwrap();
        assert_eq!(ctl.patrol.status, "stopped");
        assert!(ctl.patrol.sending_rid.is_none());
        assert!(ctl.patrol.pending_rid.is_none());
        assert!(ctl.patrol.cancel_request.is_none());
        assert_eq!(ctl.nav.state, "idle");
    }
    assert!(
        queue_slot()
            .st
            .lock()
            .unwrap()
            .ring
            .iter()
            .all(|c| { c.body.get("c").and_then(Value::as_str) != Some("nav_goal") }),
        "取消后不得重新派发 nav_goal"
    );

    // 测试卫生：清理全局状态
    let mut ctl = hub.control.lock().unwrap();
    ctl.patrol.route = None;
    ctl.patrol.status = "idle";
    ctl.patrol.stop_reason.clear();
    ctl.patrol.cancel_request = None;
    ctl.patrol.sending_rid = None;
    ctl.patrol.pending_rid = None;
    ctl.locked = false;
    ctl.user_locked = false;
}

#[test]
fn test_on_manual_takeover_cancels_active_nav_goal() {
    let _guard = guard();
    init_all();
    let hub = safety::global();
    {
        let mut ctl = hub.control.lock().unwrap();
        ctl.nav.state = "canceled";
        ctl.nav.rid = Some("nav-manual-takeover-1".to_string());
        ctl.nav.goal = Some(safety::Goal {
            x: 1.5,
            y: 0.2,
            yaw: None,
        });
        ctl.nav.goal_t_ms = Some(12345);
    }
    queue_slot().st.lock().unwrap().ring.clear();

    on_manual_takeover();

    {
        let ctl = hub.control.lock().unwrap();
        assert!(ctl.nav.rid.is_none());
        assert!(ctl.nav.goal.is_none());
        assert!(ctl.nav.goal_t_ms.is_none());
    }
    {
        let st = queue_slot().st.lock().unwrap();
        assert!(
            st.ring.iter().any(|c| {
                c.body.get("c").and_then(Value::as_str) == Some("nav_cancel")
                    && c.body.get("rid").and_then(Value::as_str) == Some("nav-manual-takeover-1")
            }),
            "手动接管必须向 Nav2 下发 nav_cancel 防止松键后继续旧导航"
        );
    }
    let mut ctl = hub.control.lock().unwrap();
    ctl.nav.state = "idle";
    drop(ctl);
    queue_slot().st.lock().unwrap().ring.clear();
}

#[test]
fn test_patrol_status_ota_contract_and_nav_readiness() {
    let _guard = guard();
    init_all();
    assert_eq!(PATROL_FRAME_PERIOD_MS, 500);
    {
        let mut raw = raw_slot().lock().unwrap();
        raw.last_batch_ms = None;
        raw.nav_ready = false;
        raw.nav_ready_t = None;
    }
    let hub = safety::global();
    // 1) bridge_hello without nav_ready: bridge is valid, nav.client stays false.
    // 1) 未带 nav_ready 的 bridge_hello：桥接有效，但 nav.client 保持 false。
    assert!(apply_frame(&frame("bridge_hello", json!({ "topics": {} }))));
    let f1 = hub.patrol_status_frame();
    assert_eq!(f1.get("ota_valid").and_then(Value::as_bool), Some(true));
    assert_eq!(
        f1.get("nav")
            .and_then(|n| n.get("client"))
            .and_then(Value::as_bool),
        Some(false)
    );
    let ts = f1.get("ota_timestamp").and_then(Value::as_f64).unwrap();
    assert!(ts.is_finite() && ts > 1_700_000_000.0);

    // 2) probe with nav_ready=true flips nav.client to true and resets push timer.
    // 2) probe 上报 nav_ready=true 时，nav.client 变为 true 并触发即时推送。
    intent_slot().lock().unwrap().last_patrol_frame_ms = 123_456;
    assert!(apply_frame(&frame(
        "probe",
        json!({
            "nodes_seen": { "camera_node": true, "lidar_node": true, "chassis_status_node": true },
            "nav_ready": true
        })
    )));
    assert_eq!(intent_slot().lock().unwrap().last_patrol_frame_ms, 0);
    let f2 = hub.patrol_status_frame();
    assert_eq!(f2.get("ota_valid").and_then(Value::as_bool), Some(true));
    assert_eq!(
        f2.get("nav")
            .and_then(|n| n.get("client"))
            .and_then(Value::as_bool),
        Some(true)
    );
    assert_eq!(
        hub.nav_view().get("client").and_then(Value::as_bool),
        Some(true)
    );

    // 3) probe with nav_ready=false flips nav.client back to false.
    // 3) probe 上报 nav_ready=false 时，nav.client 退回 false。
    assert!(apply_frame(&frame(
        "probe",
        json!({
            "nodes_seen": { "camera_node": true, "lidar_node": true, "chassis_status_node": true },
            "nav_ready": false
        })
    )));
    let f3 = hub.patrol_status_frame();
    assert_eq!(
        f3.get("nav")
            .and_then(|n| n.get("client"))
            .and_then(Value::as_bool),
        Some(false)
    );

    // 4) Stale bridge (> BRIDGE_OFFLINE_MS) fails closed for both ota_valid and nav.client.
    // 4) 桥接失活超时（> BRIDGE_OFFLINE_MS）时，ota_valid 与 nav.client 均失败关闭。
    let now = safety::now_ms();
    {
        let mut raw = raw_slot().lock().unwrap();
        raw.last_batch_ms = Some(now);
        raw.nav_ready = true;
        raw.nav_ready_t = Some(now);
    }
    assert_eq!(ota_nav_evidence(now), (true, true));
    assert_eq!(ota_nav_evidence(now + BRIDGE_OFFLINE_MS), (false, false));
    {
        let mut raw = raw_slot().lock().unwrap();
        raw.last_batch_ms = None;
    }
    let f4 = hub.patrol_status_frame();
    assert_eq!(f4.get("ota_valid").and_then(Value::as_bool), Some(false));
    assert_eq!(
        f4.get("nav")
            .and_then(|n| n.get("client"))
            .and_then(Value::as_bool),
        Some(false)
    );
}
