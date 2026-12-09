use super::*;
use crate::media;

/// 目标被 Nav2 接受：巡逻 sending→pending（patrol.py:542-544）；锁停/
/// 停止中的迟到/未知接受一律立即取消（patrol.py:521-541）。
pub(crate) fn on_nav_accepted(rid: &str) -> bool {
    let hub = safety::global();
    let mut ctl = hub.control.lock().expect("control poisoned");
    let is_patrol_sending = ctl.patrol.sending_rid.as_deref() == Some(rid);
    let is_patrol_pending = ctl.patrol.pending_rid.as_deref() == Some(rid);
    let is_nav_rid = ctl.nav.rid.as_deref() == Some(rid);
    if is_patrol_sending {
        ctl.patrol.sending_rid = None;
        if ctl.locked || ctl.patrol.status != "running" || ctl.patrol.cancel_request.is_some() {
            // 锁停中绝不继续巡航：接受即取消，锁停保持（patrol.py:551-556）。
            queue_slot().push(json!({ "c": "nav_cancel", "rid": rid }), false);
            ctl.patrol.cancel_request = Some(rid.to_string());
        } else {
            ctl.patrol.pending_rid = Some(rid.to_string());
            if is_nav_rid && ctl.nav.state == "sending" {
                ctl.nav.state = "active";
            }
        }
        return true;
    }
    if is_nav_rid && ctl.nav.state == "sending" {
        // 手动单点导航：sending→active。
        ctl.nav.state = "active";
        return true;
    }
    if !(is_patrol_pending || is_nav_rid) {
        // 迟到/被顶替/未知 rid 的接受：立即取消（patrol.py:521-541）。
        queue_slot().push(json!({ "c": "nav_cancel", "rid": rid }), false);
    }
    false
}

/// 目标结束（succeeded/cancelled/failed）：巡逻 succeeded→index+1、回绕
/// laps+1（patrol.py:577-581），failed/cancelled→_fail 锁停
/// （patrol.py:574-576）；手动目标按结果落 nav 状态。
/// 返回 (是否处理了该 rid, 是否需要撤回下游授权)。撤回由调用方
/// （apply_nav_result，持 intent 锁）用 force_authorize_false_locked 完成——
/// 本函数持 control 锁，自调 force_authorize_false 的自锁版会以
/// control→intent 的锁序与 20Hz tick 的 intent→control 交叉死锁。
pub(crate) fn on_nav_finished(rid: &str, status: &str, text: &str) -> (bool, bool) {
    let hub = safety::global();
    let mut ctl = hub.control.lock().expect("control poisoned");
    // cancel_request 确认：只有 Nav2 明确回「取消成功」才算
    // （patrol.py:566-572：failed/succeeded 是旧目标自己跑完，取消未确认）。
    if ctl.patrol.cancel_request.as_deref() == Some(rid) {
        if status == "cancelled" {
            ctl.patrol.cancel_request = None;
        }
        // 巡逻目标的结果走取消确认分支即返回，不再推进 index
        // （patrol.py on_result 的 cancel_request 分支）。
        if ctl.patrol.sending_rid.as_deref() == Some(rid)
            || ctl.patrol.pending_rid.as_deref() == Some(rid)
        {
            ctl.patrol.sending_rid = None;
            ctl.patrol.pending_rid = None;
            if ctl.nav.rid.as_deref() == Some(rid) {
                ctl.nav.rid = None;
                set_nav_state(&mut ctl, status, text);
            }
            return (true, false);
        }
    }
    let is_patrol = ctl.patrol.sending_rid.as_deref() == Some(rid)
        || ctl.patrol.pending_rid.as_deref() == Some(rid);
    if is_patrol {
        ctl.patrol.sending_rid = None;
        ctl.patrol.pending_rid = None;
        if ctl.nav.rid.as_deref() == Some(rid) {
            set_nav_state(&mut ctl, status, text);
            ctl.nav.rid = None;
        }
        if status == "succeeded" {
            if ctl.patrol.status == "running" {
                let n = ctl
                    .patrol
                    .route
                    .as_ref()
                    .map(|r| r.points.len())
                    .unwrap_or(0);
                if n > 0 {
                    queue_slot().push(
                        json!({"c": "inspection_capture", "index": ctl.patrol.index}),
                        false,
                    );
                    ctl.patrol.index += 1;
                    if ctl.patrol.index >= n {
                        ctl.patrol.index = 0;
                        ctl.patrol.laps += 1;
                    }
                }
                // 下一航点由 20Hz tick 的派发对账发出（_issue 语义）。
            }
        } else {
            // _fail：锁停 + 撤回下游鉴权（patrol.py:574-576 →
            // web_debug.py:935-947 lock_stop 第一动作）。
            let reason = if status == "cancelled" {
                "nav_cancelled"
            } else {
                "nav_failed"
            };
            ctl.patrol.status = "stopped";
            ctl.patrol.stop_reason = reason.to_string();
            Hub::lock_locked(&mut ctl, reason);
            // 撤回下游鉴权（web_debug.py:935-947 lock_stop 第一动作）在
            // apply_nav_result 的 intent 锁内完成（见返回值约定）。
            return (true, true);
        }
        return (true, false);
    }
    if ctl.nav.rid.as_deref() == Some(rid) {
        set_nav_state(&mut ctl, status, text);
        ctl.nav.rid = None;
        return (true, false);
    }
    (false, false)
}

/// 把动作结果落到单点导航槽（nav_goal.py:290-324 的状态映射）。
pub(crate) fn set_nav_state(ctl: &mut safety::Control, status: &str, text: &str) {
    ctl.nav.state = match status {
        "succeeded" => "done",
        "cancelled" => "canceled",
        _ => "failed",
    };
    ctl.nav.result = text.to_string();
    if status != "succeeded" && !text.is_empty() {
        ctl.nav.error = text.to_string();
    }
}

// ---------------------------------------------------------------------------
// 20Hz 看护 + 意图对账 + 装配
// ---------------------------------------------------------------------------

/// 20Hz 主任务：看护 → 对账派发 → 状态装配（契约 risks#2：ros 模式
/// 必须有独立 20Hz tokio 任务，否则 350ms 许可超时锁停/手动超时归零/
/// 会话失效在实车模式全部失效——安全项不是优化项）。
pub(crate) async fn tick_task() {
    const WATCHDOG_TICK: Duration = Duration::from_millis(50);
    let mut ticker = tokio::time::interval(WATCHDOG_TICK);
    ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    loop {
        ticker.tick().await;
        tick_once();
    }
}

pub(crate) fn tick_once() {
    let hub = safety::global();
    // 1) 三个看护（与 FakeEngine.tick 相同顺序，fake.rs:417-419）。
    hub.license_tick();
    hub.manual_tick();
    hub.session_tick();
    // 2) 手动命令对账（manual_zero 派发点：550ms 心跳超时与 timed 到期
    //    都发生在 manual_tick 里清 owner，这里按意图差量发零——旧实现
    //    tick→_stop 在停车瞬间立即发零，manual_forward.py:199-210→159-174）。
    flush_manual_cmd();
    // 3) 导航看护 + authorize/cruise 对账 + 巡逻派发。
    nav_housekeeping_and_dispatch();
    // 4) patrol_status 帧捎带（~1s）。
    maybe_push_patrol_frame();
    // 5) 状态装配（ros 原始缓存 → StatusPayload）。
    assemble_status();
}

/// 手动出口对账：owner 在 → 最新 (vx,wz) 变化才发 manual_cmd；owner 无
/// 且命令流活跃 → manual_zero。覆盖 manual_stop handler、manual_tick
/// 超时、timed 到期、motion_stop、conn_closed 等全部清 owner 路径。
pub fn flush_manual_cmd() {
    if !enabled() {
        return;
    }
    let hub = safety::global();
    let mut intent = intent_slot().lock().expect("intent poisoned");
    let ctl = hub.control.lock().expect("control poisoned");
    if ctl.manual.owner.is_some() {
        let (vx, wz) = ctl.manual.cmd;
        if intent.last_manual != Some((vx, wz)) || !intent.manual_stream {
            queue_slot().push(json!({ "c": "manual_cmd", "vx": vx, "wz": wz }), true);
            intent.last_manual = Some((vx, wz));
            intent.manual_stream = true;
        }
    } else if intent.manual_stream {
        queue_slot().push(json!({ "c": "manual_zero" }), true);
        intent.manual_stream = false;
        intent.last_manual = None;
    }
}

/// 导航看护 + 出口意图对账（authorize / cruise / 巡逻派发）。
pub(crate) fn nav_housekeeping_and_dispatch() {
    nav_housekeeping_at(safety::now_ms());
}

/// now 参数化（生产走 safety::now_ms；测试可推时钟到未来以构造
/// 「15s 在途未接受」——进程 uptime 不足 15s 时无法伪造过去时间戳，
/// saturating_sub 会把 goal_t 钳到 0 导致超时判定失效）。
pub(crate) fn nav_housekeeping_at(now: u64) {
    let hub = safety::global();
    let mut intent = intent_slot().lock().expect("intent poisoned");
    let mut ctl = hub.control.lock().expect("control poisoned");

    // 15s 在途未接受超时（patrol.py:613-620 overall_timeout）：取消并锁停。
    if ctl.nav.state == "sending"
        && ctl
            .nav
            .goal_t_ms
            .is_some_and(|t| now.saturating_sub(t) > safety::NAV_GOAL_TIMEOUT_MS)
    {
        let rid = ctl.nav.rid.clone();
        ctl.nav.state = "failed";
        ctl.nav.result = "failed".to_string();
        ctl.nav.error = "导航超时".to_string();
        if let Some(r) = &rid {
            if ctl.patrol.sending_rid.as_deref() == Some(r.as_str()) {
                ctl.patrol.sending_rid = None;
                ctl.patrol.status = "stopped";
                ctl.patrol.stop_reason = "goal_timeout".to_string();
                Hub::lock_locked(&mut ctl, "goal_timeout");
                // intent 锁已在本函数头部持有（ros.rs intent→control 同序）：
                // 重入 force_authorize_false 的自锁版会自死锁，走 _locked。
                force_authorize_false_locked(&mut intent);
                queue_slot().push(json!({ "c": "nav_cancel", "rid": r }), false);
                ctl.patrol.cancel_request = Some(r.clone());
            }
        }
        ctl.nav.rid = None;
    }

    // guard_authorize 对账：期望值 = 许可新鲜（web_debug.py:640,655 每条
    // 被接受的许可都是授权源；断流/锁停即撤回）。按值去重。
    let fresh = Hub::license_fresh_locked(&ctl, now);
    if intent.last_authorize != Some(fresh) {
        queue_slot().push(json!({ "c": "guard_authorize", "value": fresh }), true);
        intent.last_authorize = Some(fresh);
    }

    // cruise_enable 对账：开关状态变化才发一帧，无周期
    // （web_debug.py:150-164 set_cruise）。
    if intent.last_cruise != Some(ctl.cruise_on) {
        queue_slot().push(json!({ "c": "cruise_enable", "on": ctl.cruise_on }), true);
        intent.last_cruise = Some(ctl.cruise_on);
    }

    // 巡逻派发：running 且锁停已解除、在途目标槽空闲、目标与巡逻 rid 都
    // 不在途时派下一航点（patrol.py::_issue + 单一在途目标槽契约）。
    let dispatchable = ctl.patrol.status == "running"
        && !ctl.locked
        && !ctl.user_locked
        && ctl.nav.state != "sending"
        && ctl.nav.state != "active"
        && ctl.patrol.sending_rid.is_none()
        && ctl.patrol.pending_rid.is_none();
    if dispatchable {
        if let Some(route) = ctl.patrol.route.clone() {
            let n = route.points.len();
            if n > 0 {
                let idx = ctl.patrol.index.min(n - 1);
                let (x, y) = route.points[idx];
                let (nx, ny) = route.points[(idx + 1) % n];
                // 航向按指向下一点计算（safety.rs:909-913 patrol_status_frame
                // 的 goal yaw 同源）。
                let yaw = (ny - y).atan2(nx - x);
                intent.rid_seq += 1;
                let rid = format!("p{}-{}-{}", ctl.patrol.laps, idx, intent.rid_seq);
                ctl.patrol.sending_rid = Some(rid.clone());
                ctl.nav.state = "sending";
                ctl.nav.rid = Some(rid.clone());
                ctl.nav.goal = Some(safety::Goal {
                    x,
                    y,
                    yaw: Some(yaw),
                });
                ctl.nav.goal_t_ms = Some(now);
                ctl.nav.result.clear();
                ctl.nav.error.clear();
                queue_slot().push(
                    json!({ "c": "nav_goal", "rid": rid, "x": round3(x), "y": round3(y),
                            "yaw": round4(yaw) }),
                    false,
                );
            }
        }
    }
    drop(ctl);
    drop(intent);
}

/// patrol_status 帧 ~1s 捎带（命令流承担，页面直推仍由 ws_control 既有
/// 推送承担——契约 commandMap patrol_tick 行）。
pub(crate) fn maybe_push_patrol_frame() {
    let now = safety::now_ms();
    {
        let intent = intent_slot().lock().expect("intent poisoned");
        if now.saturating_sub(intent.last_patrol_frame_ms) < PATROL_FRAME_PERIOD_MS {
            return;
        }
    }
    let frame = safety::global().patrol_status_frame();
    queue_slot().push_patrol_frame(frame);
    intent_slot()
        .lock()
        .expect("intent poisoned")
        .last_patrol_frame_ms = now;
}

// ---------------------------------------------------------------------------
// ws_control 的 ros 出口钩子（handler 即时 flush 关键序）
// ---------------------------------------------------------------------------

/// 系统 boot 相对单调毫秒（/proc/uptime 第一列）。下游 guard 的许可
/// 期限判定用 time.monotonic()（boot 相对秒，guard_wiring.py:58
/// clock=time.monotonic、motion_guard.py License.check 与 exp 直接比较），
/// 与 Web-Next 进程 uptime（now_ms，safety.rs:40 Instant::now 锚）无关——
/// 锚错则实车上每条许可都被判 expired 拒收（评审 high-1）。
/// /proc/uptime 读不到时（非 Linux 环境）退回进程 uptime 并告警：本地
/// 沙箱可继续跑，实车 Linux 一定有 /proc/uptime。注意 /proc/uptime 计入
/// suspend（CLOCK_BOOTTIME），time.monotonic 不计——机器人无 suspend，
/// 两者一致；旧链路的基准也是 time.monotonic（web_debug.py:181）。
pub(crate) fn boot_mono_ms() -> u64 {
    if let Ok(s) = std::fs::read_to_string("/proc/uptime") {
        if let Some(f) = s.split_whitespace().next() {
            if let Ok(v) = f.parse::<f64>() {
                return (v * 1000.0) as u64;
            }
        }
    }
    crate::log_warn!("警告：/proc/uptime 不可读，license expires_mono 退回进程 uptime 锚");
    safety::now_ms()
}

/// 浏览器会话号（hex 字符串，蓝图 §4.3(1)）→ 下游 guard 会话号（int≥1，
/// motion_guard.py License.check：session 必须 _int_or_none 命中且 >0，
/// 字符串一律 session_invalid 拒收）的稳定映射。同一浏览器会话恒映射
/// 同一 int（guard 的 session_mismatch 比较「与最近一条相同」）；页面
/// 接管产生新 hex → 分配新 int，保序下游「会话接管只能在旧许可失效后
/// 发生」的锁存语义。旧实现转发浏览器原文（int 会话号），Web-Next 浏览器
/// 协议改字符串后此处是两协议间的唯一适配点；seq 不经此映射、原样转发
/// （防重放校验完全靠 seq，不因映射受影响）。
pub(crate) fn session_int(hex: &str) -> i64 {
    static MAP: OnceLock<Mutex<std::collections::HashMap<String, i64>>> = OnceLock::new();
    static BASE: OnceLock<i64> = OnceLock::new();
    static SEQ: std::sync::atomic::AtomicI64 = std::sync::atomic::AtomicI64::new(0);
    // 进程启动纪元基数：确保 c50c-web-next 重启后分配的下游 session 整数绝不
    // 与重启前旧值碰撞，避免 c50c_uart3_node 按旧会话高 seq 判 seq_replay 拒收。
    let base = *BASE.get_or_init(|| (boot_mono_ms() as i64).max(1).saturating_mul(1000));
    let mut m = MAP
        .get_or_init(|| Mutex::new(std::collections::HashMap::new()))
        .lock()
        .expect("session map poisoned");
    if let Some(&v) = m.get(hex) {
        return v;
    }
    let v = base + SEQ.fetch_add(1, Ordering::Relaxed) + 1;
    m.insert(hex.to_string(), v);
    v
}

/// 许可被接受（handle_license Ok 分支）：license_forward 转发
/// {session,seq,expires_mono}（紧凑分隔符，web_debug.py:909-924）+
/// guard_authorize(True) 按值去重（web_debug.py:640,655,900-906）。
/// 浏览器协议发 ttl_ms（web/js/ws.js:185）与会话 hex 字符串，下游 guard
/// 订阅的 JSON 需要 expires_mono（boot 相对秒）与会话 int——两者都在本
/// 函数折算/映射（见 boot_mono_ms / session_int）。
pub fn on_license_accepted(session: &str, seq: i64, ttl_ms: u64) {
    if !enabled() {
        return;
    }
    let expires_mono = (boot_mono_ms() + ttl_ms.min(5_000)) as f64 / 1000.0;
    queue_slot().push(
        json!({
            "c": "license_forward",
            "frame": {
                "session": session_int(session),
                "seq": seq,
                "expires_mono": expires_mono,
            },
        }),
        true,
    );
    let mut intent = intent_slot().lock().expect("intent poisoned");
    if intent.last_authorize != Some(true) {
        queue_slot().push(json!({ "c": "guard_authorize", "value": true }), true);
        intent.last_authorize = Some(true);
    }
}

/// motion_rearm 成功（handle_motion_rearm Ok 分支）：guard_authorize
/// True(force) + rearm_request 同批按序投递（顺序铁律 web_debug.py:555-560：
/// 先补鉴权再发解停，否则下游 preconditions_ok 永假）。rearm_request 是
/// 一次性边沿触发，永不随 cursor 补投重放（guard_bridge.py:258-261）。
pub fn on_rearm_ok() {
    if !enabled() {
        return;
    }
    let mut intent = intent_slot().lock().expect("intent poisoned");
    queue_slot().push(json!({ "c": "guard_authorize", "value": true }), true);
    intent.last_authorize = Some(true);
    queue_slot().push(json!({ "c": "rearm_request" }), false);
}

/// motion_stop（handle_motion_stop）：撤回下游鉴权（web_debug.py:935-947）
/// + 取消在途 nav 目标（safety.rs:562-563 → nav_cancel 命令）。manual_zero
/// 由 flush_manual_cmd 的对账覆盖（motion_stop 清 manual.owner）。
pub fn on_motion_stop() {
    if !enabled() {
        return;
    }
    force_authorize_false();
    let hub = safety::global();
    let mut ctl = hub.control.lock().expect("control poisoned");
    if let Some(rid) = ctl.nav.rid.clone() {
        queue_slot().push(json!({ "c": "nav_cancel", "rid": rid }), false);
        if ctl.patrol.sending_rid.as_deref() == Some(rid.as_str())
            || ctl.patrol.pending_rid.as_deref() == Some(rid.as_str())
        {
            ctl.patrol.cancel_request = Some(rid.clone());
        }
        ctl.nav.rid = None;
    }
    drop(ctl);
    flush_manual_cmd();
}

/// 手动接管（ros 模式 handle_manual_start）：将 takeover_locked 已取消的在途
/// nav/patrol 目标同步向 Nav2 下发 `nav_cancel`，避免松开 WASD 后底盘仲裁器
/// 切回 `/nav_cmd_vel` 继续执行旧导航目标，随后立即 flush 当前手动速度。
pub fn on_manual_takeover() {
    let hub = safety::global();
    let mut ctl = hub.control.lock().expect("control poisoned");
    let mut rids_to_cancel: Vec<String> = Vec::new();
    for opt in [
        &ctl.nav.rid,
        &ctl.patrol.sending_rid,
        &ctl.patrol.pending_rid,
    ] {
        if let Some(r) = opt {
            if !rids_to_cancel.contains(r) {
                rids_to_cancel.push(r.clone());
            }
        }
    }
    for r in &rids_to_cancel {
        queue_slot().push(json!({ "c": "nav_cancel", "rid": r }), false);
        if ctl.patrol.sending_rid.as_deref() == Some(r.as_str())
            || ctl.patrol.pending_rid.as_deref() == Some(r.as_str())
        {
            ctl.patrol.cancel_request = Some(r.clone());
        }
    }
    if !rids_to_cancel.is_empty() {
        ctl.nav.rid = None;
        ctl.nav.goal = None;
        ctl.nav.goal_t_ms = None;
    }
    drop(ctl);
    flush_manual_cmd();
}

pub(crate) fn resolve_dock_pose() -> Option<(f64, f64, f64)> {
    let path = std::env::var("DOCK_POSE_FILE")
        .unwrap_or_else(|_| "/home/orangepi/maps/c50c-field-20261129/dock_pose.txt".to_string());
    let text = std::fs::read_to_string(path).ok()?;
    let line = text
        .lines()
        .map(str::trim)
        .find(|l| !l.is_empty() && !l.starts_with('#'))?;
    let mut it = line.split_whitespace();
    let dx: f64 = it.next()?.parse().ok()?;
    let dy: f64 = it.next()?.parse().ok()?;
    let dyaw: f64 = it.next()?.parse().ok()?;
    if dx.is_finite() && dy.is_finite() && dyaw.is_finite() {
        Some((dx, dy, dyaw))
    } else {
        None
    }
}

/// 手动单点导航（ros 模式 handle_nav_goal 分叉）：范围/间距校验 +
/// 与巡逻共用单一在途目标槽（nav_goal.py:96-111 契约 risks#7）。
/// 返回 (ok, nav 视图)。
pub fn request_nav_goal(mut x: f64, mut y: f64, mut th: Option<f64>) -> (bool, Value) {
    let hub = safety::global();
    let mut ctl = hub.control.lock().expect("control poisoned");
    if !x.is_finite() || !y.is_finite() || th.is_some_and(|t| !t.is_finite()) {
        ctl.nav.error = "目标坐标不是数字".to_string();
        return (false, nav_view_locked(&ctl));
    }
    let is_dock = x == 0.0 && y == 0.0;
    if is_dock {
        if let Some((dx, dy, dyaw)) = resolve_dock_pose() {
            x = dx;
            y = dy;
            th = Some(dyaw);
        }
    }
    if !(GOAL_MIN_X <= x && x <= GOAL_MAX_X && GOAL_MIN_Y <= y && y <= GOAL_MAX_Y) {
        ctl.nav.error = format!(
            "目标超出地图范围（{GOAL_MIN_X:.0}~{GOAL_MAX_X:.0}, {GOAL_MIN_Y:.0}~{GOAL_MAX_Y:.0}）"
        );
        return (false, nav_view_locked(&ctl));
    }
    if ctl.nav.state == "sending"
        || ctl.nav.state == "active"
        || ctl.patrol.sending_rid.is_some()
        || ctl.patrol.pending_rid.is_some()
    {
        ctl.nav.error = "已有导航任务进行中，先取消再发新目标".to_string();
        return (false, nav_view_locked(&ctl));
    }
    // 与车距校验（nav_goal.py:31 的意图常量落成真校验；太近 DWB 直接
    // 判定到达或振荡）。车位姿来自最新的 TF pose 帧。
    {
        let media = media::global().snapshot();
        if media.pose_mono_ms > 0 {
            let (px, py, _) = media.pose;
            let dist = ((x - px).powi(2) + (y - py).powi(2)).sqrt();
            if dist < GOAL_MIN_DIST_M {
                ctl.nav.error = format!("目标距车太近（{dist:.2} m < {GOAL_MIN_DIST_M} m）");
                return (false, nav_view_locked(&ctl));
            }
        }
    }
    ctl.nav.seq += 1;
    let rid = format!("m{}", ctl.nav.seq);
    ctl.nav.state = "sending";
    ctl.nav.goal = Some(safety::Goal { x, y, yaw: th });
    ctl.nav.goal_t_ms = Some(safety::now_ms());
    ctl.nav.rid = Some(rid.clone());
    ctl.nav.result.clear();
    ctl.nav.error.clear();
    // th=None 表示保持当前朝向（nav_goal.py:128-150：四元数取 yaw=0 的
    // 单位四元数，Nav2 据最新 TF 变换执行）。
    let yaw = th.unwrap_or(0.0);
    queue_slot().push(
        json!({ "c": "nav_goal", "rid": rid, "x": round3(x), "y": round3(y),
                "yaw": round4(yaw), "dock": is_dock }),
        false,
    );
    drop(ctl);
    (true, safety::global().nav_view())
}

/// 重定位（ros 模式 handle_relocalize 分叉）：把画面当前位姿整包入队，
/// 垫片发布 /initialpose 让 AMCL 重新播种。值校验照 nav_goal：有限数 +
/// 地图范围；不入队 nav 状态机（重定位不是导航任务）。
/// 全局重定位（ros 模式 handle_relocalize）：入队边沿命令并等待垫片
/// numpy 全局扫描匹配的 cmd_ack。垫片用缓存 /map + 最近 /scan 做三阶段
/// 匹配（旧栈 relocalize.py 同款），结果经 detail 回传真实坐标/朝向/
/// 命中率，前端 toast 如实显示（不假装成功）。匹配耗时可达数秒，超时按
/// 失败如实回显。
pub async fn request_relocalize_ros() -> (bool, Value) {
    let result = push_and_wait_ack(
        json!({ "c": "relocalize" }),
        false, // 边沿触发不重放（AMCL 采纳即消费）
        RELOCALIZE_ACK_TIMEOUT_MS,
    )
    .await;
    match result {
        Ok(ack) => {
            let ok = ack.get("ok").and_then(Value::as_bool).unwrap_or(false);
            let detail = ack.get("detail").cloned().unwrap_or(Value::Null);
            let error = ack
                .get("error")
                .and_then(Value::as_str)
                .unwrap_or("垫片未回报原因")
                .to_string();
            (
                ok,
                if ok {
                    detail
                } else {
                    json!({ "error": error })
                },
            )
        }
        Err(e) => (false, json!({ "error": e })),
    }
}

/// 手动导航取消（ros 模式 handle_nav_cancel 分叉）：与巡逻共用单一在途
/// 目标槽；进行中同时停止巡航、下发 nav_cancel 并立即发 manual_zero 刹停，
/// 若仅残留 failed/done/canceled 状态或目标也一并复位回 idle 并清空目标。
pub fn cancel_nav_goal() -> (bool, Value) {
    let hub = safety::global();
    let mut ctl = hub.control.lock().expect("control poisoned");
    let nav_in_flight = ctl.nav.state == "active" || ctl.nav.state == "sending";
    let patrol_running = ctl.patrol.status == "running"
        || ctl.patrol.sending_rid.is_some()
        || ctl.patrol.pending_rid.is_some();
    let active_motion = nav_in_flight || patrol_running;
    let has_residual = ctl.nav.goal.is_some() || ctl.nav.state != "idle";
    if !active_motion && !has_residual {
        ctl.nav.error = "当前没有导航目标".to_string();
        return (false, nav_view_locked(&ctl));
    }
    // 巡航运行中点「取消导航」必须同步停止巡航，否则 20Hz tick 的
    // nav_housekeeping_and_dispatch 会在取消回执落地后 ~50ms 立即重派下一航点。
    if patrol_running {
        ctl.patrol.status = "stopped";
        ctl.patrol.stop_reason = "nav_cancelled".to_string();
    }
    let mut rids_to_cancel: Vec<String> = Vec::new();
    for opt in [
        &ctl.nav.rid,
        &ctl.patrol.sending_rid,
        &ctl.patrol.pending_rid,
    ] {
        if let Some(r) = opt {
            if !rids_to_cancel.contains(r) {
                rids_to_cancel.push(r.clone());
            }
        }
    }
    ctl.nav.state = "idle";
    ctl.nav.goal = None;
    ctl.nav.goal_t_ms = None;
    ctl.nav.result = if active_motion {
        "canceled".to_string()
    } else {
        String::new()
    };
    ctl.nav.error.clear();
    for r in &rids_to_cancel {
        queue_slot().push(json!({ "c": "nav_cancel", "rid": r }), false);
        if ctl.patrol.sending_rid.as_deref() == Some(r.as_str())
            || ctl.patrol.pending_rid.as_deref() == Some(r.as_str())
        {
            ctl.patrol.cancel_request = Some(r.clone());
        }
    }
    // 在途任务取消时同步发一次 manual_zero（/manual_cmd_vel 优先级高于 /nav_cmd_vel），
    // 让底盘立即刹停而不必等 Nav2 cancel 异步回调或 nav_relay 1s 超时，同时不锁停 guard。
    if active_motion {
        queue_slot().push(json!({ "c": "manual_zero" }), false);
    }
    ctl.nav.rid = None;
    drop(ctl);
    {
        let mut raw = raw_slot().lock().expect("raw poisoned");
        raw.nav_feedback = None;
        raw.nav_feedback_t = None;
    }
    (true, safety::global().nav_view())
}

/// cruise_set（ros 模式 handle_cruise_set 分叉）：状态机值照旧记在
/// ctl.cruise_on；下发经垫片并按 cmd_ack 如实回显（契约 commandMap
/// cruise_set 行：通道不可用→manual_error）。失败不落状态。
pub async fn cruise_set_ros(on: bool) -> Result<(), String> {
    let ack = push_and_wait_ack(
        json!({ "c": "cruise_enable", "on": on }),
        true, // 补投=是（BRIDGE_PROTOCOL.md commandMap cruise_enable 行）
        CMD_ACK_TIMEOUT_MS,
    )
    .await?;
    let ok = ack.get("ok").and_then(Value::as_bool).unwrap_or(false);
    if !ok {
        let err = ack
            .get("error")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .unwrap_or("垫片上报巡航下发失败");
        return Err(err.to_string());
    }
    let hub = safety::global();
    hub.control.lock().expect("control poisoned").cruise_on = on;
    intent_slot().lock().expect("intent poisoned").last_cruise = Some(on);
    Ok(())
}

/// ultrasonic_rearm（ros 模式 handle_ultrasonic_rearm 分叉）：发布成功才
/// 清超声闩；失败如实显示，不假装已恢复（web_debug.py:564-580）。
pub async fn ultrasonic_rearm_ros() -> (bool, &'static str) {
    let result = push_and_wait_ack(
        json!({ "c": "ultrasonic_rearm" }),
        false, // 补投=否（单发边沿：重放会在无用户动作时清超声门锁）
        CMD_ACK_TIMEOUT_MS,
    )
    .await;
    match result {
        Ok(ack) if ack.get("ok").and_then(Value::as_bool).unwrap_or(false) => {
            safety::global().ultrasonic_rearm();
            (true, "已请求重新启动超声波")
        }
        Ok(_) => (false, "超声恢复发布失败：垫片上报发布异常"),
        Err(_) => (false, "超声恢复通道不可用：垫片未确认"),
    }
}

// ---------------------------------------------------------------------------
// 状态装配（ros 原始缓存 → StatusPayload，20Hz）
// ---------------------------------------------------------------------------
