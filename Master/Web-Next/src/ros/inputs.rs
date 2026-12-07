use super::*;

/// 应用一帧。返回是否为「识别且成功落库」的帧（坏帧跳过不拒整批）。
pub(crate) fn apply_frame(frame: &Value) -> bool {
    let Some(t) = frame.get("t").and_then(Value::as_str) else {
        return false;
    };
    match t {
        "img" => apply_img(frame),
        "scan" => apply_scan(frame),
        "map" => apply_map(frame),
        "pose" => apply_pose(frame),
        "chassis" => apply_chassis(frame),
        "dock_charging" => apply_dock_charging(frame),
        "lidar_diag" => apply_lidar_diag(frame),
        "imu" => apply_imu(frame),
        "cmd" => apply_cmd(frame),
        "drive_safety" => apply_drive_safety(frame),
        "moving" => apply_moving(frame),
        "probe" => apply_probe(frame),
        "nav_feedback" => apply_nav_feedback(frame),
        "nav_result" => apply_nav_result(frame),
        "cmd_ack" => apply_cmd_ack(frame),
        "bridge_hello" => apply_bridge_hello(frame),
        _ => false,
    }
}

/// `{t:"img",d,w,h,mime}` → media_slot.image_*（fake.rs:605-651 同写法：
/// Arc 换新 last-wins，seq 自增，fps 实测写入常量位）。
pub(crate) fn apply_img(frame: &Value) -> bool {
    let Some(d) = frame.get("d").and_then(Value::as_str) else {
        return false;
    };
    let w = frame.get("w").and_then(Value::as_u64).unwrap_or(0) as u32;
    let h = frame.get("h").and_then(Value::as_u64).unwrap_or(0) as u32;
    let mime = frame
        .get("mime")
        .and_then(Value::as_str)
        .unwrap_or("image/jpeg");
    let now = safety::now_ms();
    let fps = {
        let mut raw = raw_slot().lock().expect("raw poisoned");
        raw.image_rate.tick(now)
    };
    let mut media = fake::media_slot().write().expect("media poisoned");
    media.image_b64 = Arc::from(d);
    media.image_w = w;
    media.image_h = h;
    media.image_seq += 1;
    media.image_mime = mime_static(mime);
    media.image_fps = fps;
    true
}

/// `{t:"scan",p,n,all}` → media_slot.scan/scan_valid/scan_seq
/// （fake.rs:618-623 同构；形状与 ws_video.rs:177-190 逐字一致）。
pub(crate) fn apply_scan(frame: &Value) -> bool {
    let Some(pts_in) = frame.get("p").and_then(Value::as_array) else {
        return false;
    };
    let n = frame.get("n").and_then(Value::as_u64).unwrap_or(0) as usize;
    let now = safety::now_ms();
    let hz = {
        let mut raw = raw_slot().lock().expect("raw poisoned");
        raw.scan_rate.tick(now)
    };
    let mut pts: Vec<(f64, f64)> = Vec::with_capacity(pts_in.len());
    for p in pts_in {
        if let Some(pair) = p.as_array() {
            let deg = pair.first().and_then(Value::as_f64).unwrap_or(0.0);
            let r = pair.get(1).and_then(Value::as_f64).unwrap_or(0.0);
            pts.push((deg, r));
        }
    }
    let mut media = fake::media_slot().write().expect("media poisoned");
    media.scan = Arc::new(pts);
    media.scan_valid = n;
    media.scan_seq += 1;
    media.scan_hz = hz;
    true
}

/// `{t:"map",seq,w,h,res,ox,oy,d}` → media_slot.grid + current_map_id。
/// d 是垫片 zlib+base64（与旧 _map_frame_json 同编码，浏览器
/// DecompressionStream('deflate') 直解）；map_id=解压后栅格内容 sha256
/// 前 16 位（对齐 fake.rs:225，契约 risks#8 有意决策）。
pub(crate) fn apply_map(frame: &Value) -> bool {
    let (Some(d), Some(w), Some(h)) = (
        frame.get("d").and_then(Value::as_str),
        frame.get("w").and_then(Value::as_u64),
        frame.get("h").and_then(Value::as_u64),
    ) else {
        return false;
    };
    use base64::Engine as _;
    let Ok(compressed) = base64::engine::general_purpose::STANDARD.decode(d) else {
        return false;
    };
    let mut raw_bytes = Vec::new();
    if flate2::read::ZlibDecoder::new(compressed.as_slice())
        .read_to_end(&mut raw_bytes)
        .is_err()
    {
        return false;
    }
    let map_id = safety::sha256_hex(&raw_bytes)[..16].to_string();
    let seq_in = frame.get("seq").and_then(Value::as_u64).unwrap_or(1);
    let grid_t_unix = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|t| t.as_secs_f64())
        .unwrap_or(0.0);
    {
        let hub = safety::global();
        let mut ctl = hub.control.lock().expect("control poisoned");
        // 垫片进程重启会把 seq 归零：钳到「上一个 seq + 1」保 ws_video 的
        // 「seq 变化才推」判定永远触发。
        let prev = ctl.map_seq_last;
        let seq = if seq_in > prev { seq_in } else { prev + 1 };
        ctl.map_seq_last = seq;
        ctl.current_map_id = Some(map_id);
        let grid = GridPub {
            seq,
            w: w as usize,
            h: h as usize,
            res: frame
                .get("res")
                .and_then(Value::as_f64)
                .unwrap_or(fake::GRID_RES),
            ox: frame.get("ox").and_then(Value::as_f64).unwrap_or(0.0),
            oy: frame.get("oy").and_then(Value::as_f64).unwrap_or(0.0),
            data_b64: Arc::from(d),
            grid_t_unix,
        };
        let mut media = fake::media_slot().write().expect("media poisoned");
        media.grid = Arc::new(grid);
    }
    true
}

/// `{t:"pose",pose:{x,y,th}}` → media_slot.pose/pose_mono_ms
/// （fake.rs:263-266 同款；lookup 失败垫片不发帧，hub 保旧值由
/// pose_age 判新鲜，web_debug.py:1377-1385）。
pub(crate) fn apply_pose(frame: &Value) -> bool {
    let Some(pose) = frame.get("pose") else {
        return false;
    };
    let (Some(x), Some(y)) = (
        pose.get("x").and_then(Value::as_f64),
        pose.get("y").and_then(Value::as_f64),
    ) else {
        return false;
    };
    let th = pose.get("th").and_then(Value::as_f64).unwrap_or(0.0);
    let mut media = fake::media_slot().write().expect("media poisoned");
    media.pose = (x, y, th);
    media.pose_mono_ms = safety::now_ms();
    true
}

pub(crate) fn fresh_charging(raw: &Raw, now: u64) -> Option<bool> {
    if freshness(raw.dock_charging_t, now, 2.0).0 == "fresh" {
        raw.dock_charging
    } else {
        None
    }
}

pub(crate) fn apply_dock_charging(frame: &Value) -> bool {
    let now = safety::now_ms();
    let mut raw = raw_slot().lock().expect("raw poisoned");
    let previous = fresh_charging(&raw, now);
    raw.dock_charging = frame.get("charging").and_then(Value::as_bool);
    raw.dock_charging_t = raw.dock_charging.map(|_| now);
    let charging = raw.dock_charging;
    if charging != previous {
        raw.bat_filter.was_charging = previous;
        let voltage = if freshness(raw.chassis_t, now, CHASSIS_TIMEOUT_S).0 == "fresh" {
            raw.chassis.as_ref().and_then(|c| c.voltage_mv)
        } else {
            None
        };
        if let Some(mv) = voltage {
            raw.bat_filter.update(mv, charging);
        } else {
            raw.bat_filter.was_charging = previous;
        }
    }
    charging.is_some()
}

/// `{t:"chassis",...}` → Raw.chassis + 里程积分 + 底盘频率。
pub(crate) fn apply_chassis(frame: &Value) -> bool {
    let now = safety::now_ms();
    let voltage_mv = frame.get("voltage_mv").and_then(Value::as_i64);
    let vx_mm_s = frame.get("vx_mm_s").and_then(Value::as_i64);
    let mut raw = raw_slot().lock().expect("raw poisoned");
    if let Some(vx) = vx_mm_s {
        raw.mileage.update(vx, now);
    }
    if let Some(mv) = voltage_mv {
        let charging = fresh_charging(&raw, now);
        raw.bat_filter.update(mv, charging);
    }
    let hz = raw.chassis_rate.tick(now);
    raw.chassis = Some(ChassisRaw {
        voltage_mv,
        vx_mm_s,
        vy_mm_s: frame.get("vy_mm_s").and_then(Value::as_i64),
        yaw_rate_mrad_s: frame.get("yaw_rate_mrad_s").and_then(Value::as_i64),
        stop_flag: frame.get("stop_flag").and_then(Value::as_i64),
        ultrasonic_front_mm: frame.get("ultrasonic_front_mm").and_then(Value::as_i64),
        level: frame.get("level").and_then(Value::as_i64),
        message: frame
            .get("message")
            .and_then(Value::as_str)
            .unwrap_or_default()
            .to_string(),
    });
    raw.chassis_t = Some(now);
    let _ = hz;
    true
}

/// `{t:"lidar_diag",...}` → Raw.lidar_diag（解析失败垫片不发帧，hub 保持
/// 上一次记录不清空，web_debug.py:1395-1411）。
pub(crate) fn apply_lidar_diag(frame: &Value) -> bool {
    let mut raw = raw_slot().lock().expect("raw poisoned");
    raw.lidar_diag = Some(LidarDiagRaw {
        level: frame.get("level").and_then(Value::as_i64),
        message: frame
            .get("message")
            .and_then(Value::as_str)
            .unwrap_or_default()
            .to_string(),
        state: frame
            .get("state")
            .and_then(Value::as_str)
            .unwrap_or("unknown")
            .to_string(),
        reason: frame
            .get("reason")
            .and_then(Value::as_str)
            .unwrap_or_default()
            .to_string(),
        age_s: frame.get("age_s").and_then(Value::as_f64),
        coverage: frame.get("coverage").and_then(Value::as_f64),
        reconnects: frame.get("reconnects").and_then(Value::as_i64),
        port: frame
            .get("port")
            .and_then(Value::as_str)
            .unwrap_or_default()
            .to_string(),
        frames_ok: frame.get("frames_ok").and_then(Value::as_i64),
        frames_bad: frame.get("frames_bad").and_then(Value::as_i64),
    });
    raw.diag_t = Some(safety::now_ms());
    true
}

/// `{t:"imu",hz}` → Raw.imu（心跳：垫片本地计数 1Hz 聚合，web_debug.py:1414-1419）。
pub(crate) fn apply_imu(frame: &Value) -> bool {
    let mut raw = raw_slot().lock().expect("raw poisoned");
    raw.imu_hz = frame.get("hz").and_then(Value::as_f64);
    raw.imu_t = Some(safety::now_ms());
    true
}

pub(crate) const CMD_ORDER: [&str; 4] = ["nav", "demo", "manual", "auto"];

/// `{t:"cmd",which,vx,vy,wz}` → Raw.cmds[which]；nav 到达刷新 nav_seen_t
/// （web_debug.py:1445-1452）。
pub(crate) fn apply_cmd(frame: &Value) -> bool {
    let Some(which) = frame.get("which").and_then(Value::as_str) else {
        return false;
    };
    let Some(idx) = CMD_ORDER.iter().position(|w| *w == which) else {
        return false;
    };
    let cmd = CmdRaw {
        vx: frame.get("vx").and_then(Value::as_f64).unwrap_or(0.0),
        vy: frame.get("vy").and_then(Value::as_f64).unwrap_or(0.0),
        wz: frame.get("wz").and_then(Value::as_f64).unwrap_or(0.0),
    };
    let mut raw = raw_slot().lock().expect("raw poisoned");
    raw.cmds[idx] = Some(cmd);
    raw.cmd_t[idx] = Some(safety::now_ms());
    if which == "nav" {
        raw.nav_seen_t = raw.cmd_t[idx];
    }
    true
}

/// `{t:"drive_safety",raw}` → Raw.drive_safety（解析失败 raw=null，
/// 页面显示无许可；web_debug.py:1428-1443）。
pub(crate) fn apply_drive_safety(frame: &Value) -> bool {
    let payload = frame.get("raw").filter(|v| v.is_object()).cloned();
    let mut raw = raw_slot().lock().expect("raw poisoned");
    raw.drive_safety = payload;
    raw.drive_safety_t = Some(safety::now_ms());
    true
}

/// `{t:"moving",bins}` → Raw.moving（2s 新鲜度在装配时判，
/// web_debug.py:2021-2023）。
pub(crate) fn apply_moving(frame: &Value) -> bool {
    let Some(bins) = frame.get("bins").and_then(Value::as_array) else {
        return false;
    };
    let parsed: Vec<i64> = bins.iter().filter_map(Value::as_i64).collect();
    let mut raw = raw_slot().lock().expect("raw poisoned");
    raw.moving = Some(parsed);
    raw.moving_t = Some(safety::now_ms());
    true
}

/// `{t:"probe",nodes_seen,safety,nav_ready?}` → Raw.nodes_seen + Raw.safety（3s 一帧；
/// c50c_uart3_node 在线性由 safety.online 承载，web_debug.py::node_view）。
pub(crate) fn apply_probe(frame: &Value) -> bool {
    let now = safety::now_ms();
    let nav_ready_obs = frame.get("nav_ready").and_then(Value::as_bool);
    let nav_changed = {
        let mut raw = raw_slot().lock().expect("raw poisoned");
        let seen = |name: &str| {
            frame
                .get("nodes_seen")
                .and_then(|n| n.get(name))
                .and_then(Value::as_bool)
                .unwrap_or(false)
                .then_some(now)
        };
        raw.nodes_seen.camera_node = seen("camera_node");
        raw.nodes_seen.lidar_node = seen("lidar_node");
        raw.nodes_seen.chassis_status_node = seen("chassis_status_node");
        if let Some(safety) = frame.get("safety").filter(|v| v.is_object()) {
            raw.safety = Some(safety.clone());
            raw.safety_seen_t = Some(now);
        }
        // Update nav_ready under raw_slot and release raw before touching intent_slot.
        // 在 raw_slot 下更新 nav_ready，并在获取 intent_slot 前释放 raw。
        if let Some(ready) = nav_ready_obs {
            let changed = raw.nav_ready != ready || raw.nav_ready_t.is_none();
            raw.nav_ready = ready;
            raw.nav_ready_t = Some(now);
            changed
        } else {
            false
        }
    };
    if nav_changed {
        intent_slot()
            .lock()
            .expect("intent poisoned")
            .last_patrol_frame_ms = 0;
    }
    true
}

/// `{t:"nav_feedback",rid,dist,eta,x,y}` → Raw.nav_feedback。
pub(crate) fn apply_nav_feedback(frame: &Value) -> bool {
    let Some(rid) = frame.get("rid").and_then(Value::as_str) else {
        return false;
    };
    let mut raw = raw_slot().lock().expect("raw poisoned");
    raw.nav_feedback = Some(NavFeedbackRaw {
        rid: rid.to_string(),
        dist: frame.get("dist").and_then(Value::as_f64),
        eta: frame.get("eta").and_then(Value::as_f64),
        x: frame.get("x").and_then(Value::as_f64),
        y: frame.get("y").and_then(Value::as_f64),
    });
    raw.nav_feedback_t = Some(safety::now_ms());
    true
}

/// `{t:"cmd_ack",id,ok,error,detail?}` → resolve 等待中的 oneshot。
pub(crate) fn apply_cmd_ack(frame: &Value) -> bool {
    let Some(id) = frame.get("id").and_then(Value::as_u64) else {
        return false;
    };
    let ack = json!({
        "ok": frame.get("ok").and_then(Value::as_bool).unwrap_or(false),
        "error": frame.get("error").cloned().unwrap_or(Value::Null),
        "detail": frame.get("detail").cloned().unwrap_or(Value::Null),
    });
    if let Some(tx) = acks_slot().lock().expect("acks poisoned").remove(&id) {
        let _ = tx.send(ack);
    }
    true
}

/// `{t:"bridge_hello",topics,nav_ready?}` → 垫片重连登记：清空未投递命令、重置出口
/// 意图（由新许可流自然重新武装 guard）、刷新 web_bridge 活性。
pub(crate) fn apply_bridge_hello(frame: &Value) -> bool {
    let now = safety::now_ms();
    let nav_ready = frame
        .get("nav_ready")
        .or_else(|| frame.get("topics").and_then(|t| t.get("nav_ready")))
        .and_then(Value::as_bool);
    queue_slot().clear_undelivered();
    {
        let mut intent = intent_slot().lock().expect("intent poisoned");
        intent.last_authorize = None;
        intent.last_cruise = None;
        intent.last_manual = None;
        intent.manual_stream = false;
        // Force the next 20 Hz tick to emit a fresh patrol_status frame.
        // 强制下一次 20 Hz tick 立即下发最新的 patrol_status 帧。
        intent.last_patrol_frame_ms = 0;
    }
    let mut raw = raw_slot().lock().expect("raw poisoned");
    raw.last_batch_ms = Some(now);
    // Reset to fail-closed unless bridge_hello explicitly reports nav_ready.
    // 除非 bridge_hello 显式上报 nav_ready，否则重连后重置为失败关闭状态。
    if let Some(ready) = nav_ready {
        raw.nav_ready = ready;
        raw.nav_ready_t = Some(now);
    } else {
        raw.nav_ready = false;
        raw.nav_ready_t = None;
    }
    true
}

// ---------------------------------------------------------------------------
// nav_result：rid 应答制驱动巡逻推进 / 单点导航闭环（契约 frameMap
// navigate_to_pose 行 + commandMap patrol 行，patrol.py:521-581 语义）
// ---------------------------------------------------------------------------

/// `{t:"nav_result",rid,status,text,plan_error}` 的 hub 侧状态机。
/// 状态值：accepted | succeeded | cancelled | failed。
pub(crate) fn apply_nav_result(frame: &Value) -> bool {
    let Some(rid) = frame.get("rid").and_then(Value::as_str).map(str::to_string) else {
        return false;
    };
    let status = frame.get("status").and_then(Value::as_str).unwrap_or("");
    let text = frame
        .get("text")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string();
    let plan_error = frame
        .get("plan_error")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string();
    {
        let mut raw = raw_slot().lock().expect("raw poisoned");
        raw.last_plan_error = plan_error.clone();
    }
    // 锁序 intent→control（与 20Hz tick 的 nav_housekeeping 一致）：_fail
    // 分支要在持锁上下文撤回下游授权，走 force_authorize_false_locked——
    // 自锁版在「本函数持 control、tick 持 intent 等 control」时交叉死锁。
    let mut intent = intent_slot().lock().expect("intent poisoned");
    let (handled, withdraw) = match status {
        "accepted" => (on_nav_accepted(&rid), false),
        "succeeded" | "cancelled" | "failed" => on_nav_finished(&rid, status, &text),
        _ => (false, false),
    };
    if withdraw {
        force_authorize_false_locked(&mut intent);
    }
    handled
}
