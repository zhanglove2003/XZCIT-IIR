use super::*;
use crate::audio::{self, DevicePresence};
use crate::state::{boot_view, wheel_view};
use crate::{media, mic, speaker};

#[derive(Clone, Copy)]
struct AudioProbe {
    devices: DevicePresence,
    volume: Option<u32>,
}

static AUDIO_PROBE: Mutex<Option<AudioProbe>> = Mutex::new(None);

pub(super) fn start_audio_probe() {
    const POLL_SECS: u64 = 5;

    tokio::spawn(async {
        loop {
            let sample = tokio::task::spawn_blocking(|| {
                let devices = audio::probe_devices()?;
                Some(AudioProbe {
                    devices,
                    volume: speaker::cached_volume(),
                })
            })
            .await;
            if let Ok(Some(sample)) = sample
                && let Ok(mut slot) = AUDIO_PROBE.lock()
            {
                *slot = Some(sample);
            }
            tokio::time::sleep(Duration::from_secs(POLL_SECS)).await;
        }
    });
    crate::log_info!("ros 模式：音频设备探测已启动（每 {POLL_SECS}s，/proc/asound）");
}

fn audio_view() -> Value {
    let Some(sample) = AUDIO_PROBE.lock().ok().and_then(|slot| *slot) else {
        return Value::Null;
    };
    json!({
        "speaker": sample.devices.speaker,
        "mic_board": sample.devices.mic_board,
        "mic_usb": sample.devices.mic_usb,
        "volume": sample.volume,
        "mic": mic::status_snapshot(),
    })
}

/// 新鲜度三态（sensors.py:23-36 freshness 的移植）：None=从未收到→unknown。
pub(crate) fn freshness(
    last_t_ms: Option<u64>,
    now: u64,
    timeout_s: f64,
) -> (&'static str, Option<f64>) {
    let Some(t) = last_t_ms else {
        return ("unknown", None);
    };
    let age = now.saturating_sub(t) as f64 / 1000.0;
    if age < timeout_s {
        ("fresh", Some(round2(age)))
    } else {
        ("stale", Some(round2(age)))
    }
}

/// fusion 的 ultrasonic 证据对象归一成 fake.rs 协议权威形状 `{m, ok, latched}`
/// ——前端三态按权威形状写（latched→锁存、ok→正常、其余→故障），透传形状
/// （valid/fault/stop/range_m，fusion_node.py:992）曾致 `usd.ok` 恒 undefined、
/// 界面永远显示「超声波故障」（2026-11-22 修）。
/// 语义对照（safety_state.py）：stop=近距迟滞锁存（远离 release_d 自解）；
/// fault=无效/断流（必须 rearm，UI 文案「重启超声波」）；valid=读数有效。
/// 故障优先于锁存展示（fault 态不占锁存位）；字段缺失一律 fail-closed。
pub(crate) fn ultrasonic_view_of(u: &Value) -> Value {
    let valid = u.get("valid").and_then(Value::as_bool).unwrap_or(false);
    let stop = u.get("stop").and_then(Value::as_bool).unwrap_or(false);
    let fault = u.get("fault").and_then(Value::as_bool).unwrap_or(false);
    let m = u.get("range_m").and_then(Value::as_f64).map(round2);
    let latched = stop && !fault;
    let ok = valid && !stop && !fault;
    json!({ "m": m, "ok": ok, "latched": latched })
}

/// `/drive_safety` 展示视图（web_debug.py:2027-2052 drive_safety_view 的
/// 逐字移植）：过期（超消息自带 ttl_s，缺省 1s）时 state='stale'、
/// allowed=None——过期许可不等于允许，也不等于拒绝。
/// stale 时 ultrasonic 一并置空：链路断流由底盘超时/节点离线报警覆盖，
/// 不拿陈旧证据报「故障」假警。
pub(crate) fn drive_safety_view_of(
    payload: Option<&Value>,
    t_ms: Option<u64>,
    now: u64,
) -> DriveSafetyView {
    let Some(payload) = payload.filter(|_| t_ms.is_some()) else {
        return DriveSafetyView {
            state: "unknown",
            allowed: None,
            reason: None,
            age: None,
            seq: None,
            motion: None,
            ultrasonic: None,
        };
    };
    let age = now.saturating_sub(t_ms.unwrap_or(now)) as f64 / 1000.0;
    let ttl = payload.get("ttl_s").and_then(Value::as_f64).unwrap_or(1.0);
    let fresh = age <= ttl;
    DriveSafetyView {
        state: if fresh { "fresh" } else { "stale" },
        allowed: if fresh {
            payload.get("allowed").and_then(Value::as_bool)
        } else {
            None
        },
        reason: if fresh {
            payload
                .get("reason")
                .and_then(Value::as_str)
                .map(str::to_string)
        } else {
            None
        },
        age: Some(round2(age)),
        seq: payload.get("seq").and_then(Value::as_i64),
        motion: payload.get("motion").cloned(),
        ultrasonic: if fresh {
            payload
                .get("ultrasonic")
                .filter(|u| u.is_object())
                .map(ultrasonic_view_of)
        } else {
            None
        },
    }
}

/// 底盘卡片（chassis.py:143-198 chassis_view 的移植 + hz）。
#[allow(clippy::too_many_arguments)]
pub(crate) fn chassis_view_of(raw: &Raw, now: u64) -> ChassisView {
    let (state, age) = freshness(raw.chassis_t, now, CHASSIS_TIMEOUT_S);
    let mut view = ChassisView {
        state,
        age,
        voltage_v: None,
        vx_m_s: None,
        vy_m_s: None,
        wz_rad_s: None,
        stop_flag: None,
        stop_text: "未知",
        drive_ready: None,
        mileage_m: None,
        ultrasonic_m: None,
        wheels: None,
        hz: Some(raw.chassis_rate.value()),
    };
    let Some(chassis) = raw.chassis.as_ref() else {
        return view;
    };
    if state != "fresh" {
        return view;
    }
    if let Some(mv) = chassis.voltage_mv {
        view.voltage_v = Some(round2(mv as f64 / 1000.0));
    }
    if let Some(vx) = chassis.vx_mm_s {
        view.vx_m_s = Some(round4(vx as f64 / 1000.0));
    }
    if let Some(vy) = chassis.vy_mm_s {
        view.vy_m_s = Some(round4(vy as f64 / 1000.0));
    }
    if let Some(wz) = chassis.yaw_rate_mrad_s {
        view.wz_rad_s = Some(round4(wz as f64 / 1000.0));
    }
    view.stop_flag = chassis.stop_flag.map(|s| s as i32);
    match chassis.stop_flag {
        Some(0) => view.stop_text = "软件未失能；就绪未知",
        None => view.stop_text = "未知",
        Some(_) => {
            view.stop_text = "软件失能";
            view.drive_ready = Some(false);
        }
    }
    if raw.chassis_t.is_some() {
        view.mileage_m = Some(round2(raw.mileage.trip()));
    }
    // 0xFFFF = 无回波/数据陈旧（固件约定），不显示旧值（chassis.py:191-194）。
    if let Some(us) = chassis.ultrasonic_front_mm {
        if us != 0xFFFF {
            view.ultrasonic_m = Some(round3(us as f64 / 1000.0));
        }
    }
    if let (Some(vx), Some(wz)) = (view.vx_m_s, view.wz_rad_s) {
        view.wheels = Some(wheel_view(vx, wz));
    }
    view
}

pub(crate) fn cmd_view_of(raw: &Raw, idx: usize, now: u64) -> CmdView {
    let (state, age) = freshness(raw.cmd_t[idx], now, CMD_TIMEOUT_S);
    match raw.cmds[idx].as_ref().filter(|_| state == "fresh") {
        Some(c) => CmdView {
            state,
            age,
            vx_m_s: Some(round4(c.vx)),
            wz_rad_s: Some(round4(c.wz)),
        },
        None => CmdView {
            state,
            age,
            vx_m_s: None,
            wz_rad_s: None,
        },
    }
}

/// 20Hz 装配：把 Raw 原始缓存折算进 StatusPayload（state.rs:400-404）。
/// 视图组装对齐 fake.rs:648-838 与旧 web_debug.py:1944-2024 status_payload。
pub(crate) fn assemble_status() {
    let store: &'static StateStore = crate::state::global();
    let hub = safety::global();
    let now = safety::now_ms();

    // 控制域快照（注意：patrol_status_frame / nav_view 会再锁 control，
    // 必须先在本作用域内取完所需值再放开，std Mutex 不可重入——
    // fake.rs:696-699 同款注释）。
    let (cruise_on, manual, marker) = {
        let ctl = hub.control.lock().expect("control poisoned");
        (ctl.cruise_on, ctl.manual.view(now), ctl.boot_marker.clone())
    };

    // 注意：patrol_status_frame / nav_view 内部会再锁 control。
    let patrol_frame = hub.patrol_status_frame();
    let mut nav_full = hub.nav_view();

    let (
        chassis_v,
        battery,
        imu,
        cmds,
        ds_view,
        safety_v,
        moving,
        nodes,
        lidar_detail,
        scan_hz,
        image_fps,
        nav_fb,
        nav_fb_t,
        plan_error,
    ) = {
        let raw = raw_slot().lock().expect("raw poisoned");
        let chassis_v = chassis_view_of(&raw, now);
        let mut battery = raw.bat_filter.build_view(chassis_v.voltage_v);
        match fresh_charging(&raw, now) {
            Some(true) => {
                battery.charging = true;
                battery.text = "充电中";
            }
            Some(false) => {
                battery.charging = false;
                if battery.state == "ok" {
                    battery.text = "放电";
                }
            }
            None => {
                battery.charging = false;
                battery.state = "unknown";
                battery.text = "无数据";
            }
        }
        let (imu_state, imu_age) = freshness(raw.imu_t, now, IMU_TIMEOUT_S);
        let imu = ImuView {
            state: imu_state,
            age: imu_age,
            hz: raw.imu_hz.map(|h| (h * 10.0).round() / 10.0),
        };
        let cmds = CmdViews {
            nav: cmd_view_of(&raw, 0, now),
            demo: cmd_view_of(&raw, 1, now),
            manual: cmd_view_of(&raw, 2, now),
            auto: cmd_view_of(&raw, 3, now),
        };
        let ds_view = drive_safety_view_of(raw.drive_safety.as_ref(), raw.drive_safety_t, now);
        let safety_v = raw.safety.clone().unwrap_or(Value::Null);
        let moving = raw
            .moving
            .clone()
            .filter(|_| raw.moving_t.is_some_and(|t| now.saturating_sub(t) < 2000))
            .map(|bins| bins.into_iter().map(|b| json!(b)).collect::<Vec<_>>())
            .unwrap_or_default();
        // 相机/雷达须同时有发布者和新鲜数据帧；底盘按 6s 探测窗口；
        // c50c_uart3_node = 参数服务在线（safety.online）；
        // web_bridge = 垫片 10s 帧批活性（契约修订：旧实现恒 online）。
        let seen_recent = |t: Option<u64>| {
            t.is_some_and(|t| (now.saturating_sub(t) as f64) / 1000.0 < NODE_ONLINE_S)
        };
        let bridge_up = raw
            .last_batch_ms
            .is_some_and(|t| now.saturating_sub(t) < BRIDGE_OFFLINE_MS);
        let safety_online = raw
            .safety
            .as_ref()
            .and_then(|s| s.get("online"))
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let scan_frames = media::global().snapshot().scan_seq;
        let nodes = NodesView {
            camera_node: if seen_recent(raw.nodes_seen.camera_node)
                && freshness(raw.image_rate.last_frame_ms, now, IMAGE_TIMEOUT_S).0 == "fresh"
            {
                "online"
            } else {
                "offline"
            },
            lidar_node: if seen_recent(raw.nodes_seen.lidar_node)
                && freshness(raw.scan_rate.last_frame_ms, now, SCAN_TIMEOUT_S).0 == "fresh"
            {
                "online"
            } else {
                "offline"
            },
            c50c_uart3_node: if safety_online { "online" } else { "offline" },
            chassis_status_node: if seen_recent(raw.nodes_seen.chassis_status_node) {
                "online"
            } else {
                "offline"
            },
            web_bridge: if bridge_up { "online" } else { "offline" },
            scan_without_node: scan_frames > 0 && !seen_recent(raw.nodes_seen.lidar_node),
        };
        // 雷达诊断明细（fake.rs:816-822 同位；ros 模式来自 /diagnostics 的
        // lidar 条目，DIAG_TIMEOUT=3.0 内 fresh）。
        let lidar_detail = match raw.lidar_diag.as_ref() {
            Some(d) => {
                let (dstate, _) = freshness(raw.diag_t, now, DIAG_TIMEOUT_S);
                json!({
                    "state": d.state,
                    "reason": d.reason,
                    "age_s": d.age_s,
                    "coverage": d.coverage,
                    "reconnects": d.reconnects,
                    "port": d.port,
                    "frames_ok": d.frames_ok,
                    "frames_bad": d.frames_bad,
                    "level": d.level,
                    "message": d.message,
                    "diag_state": dstate,
                })
            }
            None => Value::Null,
        };
        let scan_hz = raw.scan_rate.value();
        let image_fps = raw.image_rate.value();
        let nav_fb = raw.nav_feedback.as_ref().map(|f| {
            json!({
                "rid": f.rid,
                "dist": f.dist,
                "eta": f.eta,
                "x": f.x,
                "y": f.y,
            })
        });
        let nav_fb_t = raw.nav_feedback_t;
        let plan_error = raw.last_plan_error.clone();
        (
            chassis_v,
            battery,
            imu,
            cmds,
            ds_view,
            safety_v,
            moving,
            nodes,
            lidar_detail,
            scan_hz,
            image_fps,
            nav_fb,
            nav_fb_t,
            plan_error,
        )
    };

    // 导航视图叠加：feedback / feedback_age / plan_error / safety（旧
    // status_payload: view['nav'] = NG.nav_view(ds_view)，fake.rs:763-766 同）。
    if let Value::Object(map) = &mut nav_full {
        let fb_age = nav_fb_t
            .map(|t| json!(round2(now.saturating_sub(t) as f64 / 1000.0)))
            .unwrap_or(Value::Null);
        map.insert("feedback".into(), nav_fb.unwrap_or(Value::Null));
        map.insert("feedback_age".into(), fb_age);
        map.insert("plan_error".into(), json!(plan_error));
        map.insert(
            "safety".into(),
            serde_json::to_value(&ds_view).unwrap_or(Value::Null),
        );
    }

    // 任务状态机（console_views.py::task_state；battery_low 旧实现硬编码
    // False——本版本无回充节点，不冒充）。
    let nav_fresh = cmds.nav.state == "fresh";
    let nav_vx = cmds.nav.vx_m_s.unwrap_or(0.0);
    let nav_wz = cmds.nav.wz_rad_s.unwrap_or(0.0);
    let nav_age = if nav_fresh { cmds.nav.age } else { None };
    let patrol_fresh = patrol_frame.get("status").and_then(Value::as_str) == Some("running");
    let task_state = TaskState::decide(
        nav_fresh,
        nav_vx,
        nav_wz,
        nav_age,
        manual.active,
        false,
        patrol_fresh,
    );
    let channel = chassis_v.state == "fresh"
        || safety_v
            .get("online")
            .and_then(Value::as_bool)
            .unwrap_or(false);
    let task = TaskView {
        state: task_state.as_str(),
        text: task_state.text(),
        cmd_vx: if nav_fresh { cmds.nav.vx_m_s } else { None },
        cmd_wz: if nav_fresh { cmds.nav.wz_rad_s } else { None },
        channel,
        manual: Some(manual),
    };

    let media_stat = {
        let media = media::global().snapshot();
        (media.scan_valid, media.scan_seq)
    };
    let boot = boot_view(&marker);
    let srv_epoch = *SRV_EPOCH.get_or_init(|| store.snapshot().srv_epoch);

    let payload = StatusPayload {
        t: "status",
        mode: "ros",
        chassis: chassis_v,
        imu,
        cmd: cmds,
        safety: safety_v,
        drive_safety: ds_view,
        nav: nav_full,
        scan_hz,
        image_fps,
        scan_frames: json!(media_stat.1),
        scan_valid: json!(media_stat.0),
        // 网络信息与音频设备使用最近一次采样，未采到为 null。
        network: crate::netinfo::snapshot(),
        audio: audio_view(),
        sys: crate::sysinfo::snapshot(),
        host: Value::Null,
        lidar_detail,
        boot,
        srv_epoch,
        nodes,
        task,
        battery,
        cruise: CruiseView {
            on: cruise_on,
            available: raw_last_batch_ms()
                .is_some_and(|t| now.saturating_sub(t) < BRIDGE_OFFLINE_MS),
        },
        patrol: patrol_frame,
        moving,
    };
    store.update(|st| *st = payload);
}

pub(crate) fn raw_last_batch_ms() -> Option<u64> {
    raw_slot().lock().expect("raw poisoned").last_batch_ms
}

// ---------------------------------------------------------------------------
// 测试辅助：全局状态重置
// ---------------------------------------------------------------------------

/// Reset all process-global ros state to a clean baseline for tests so that
/// results do not depend on execution order (serial or parallel).
/// 为测试将全部进程级 ros 全局状态重置到干净基线，使结果不依赖执行顺序
/// （串行或并行）。
#[cfg(test)]
pub(crate) fn reset_globals_for_test() {
    {
        let mut raw = raw_slot().lock().unwrap_or_else(|e| e.into_inner());
        *raw = Raw::new();
    }
    {
        let mut st = queue_slot().st.lock().unwrap_or_else(|e| e.into_inner());
        st.next_id = 1;
        st.ring.clear();
        st.patrol_slot = None;
        st.last_cursor = 0;
    }
    {
        let mut intent = intent_slot().lock().unwrap_or_else(|e| e.into_inner());
        *intent = Intent {
            last_authorize: None,
            manual_stream: false,
            last_manual: None,
            last_cruise: None,
            last_patrol_frame_ms: 0,
            rid_seq: 0,
        };
    }
    acks_slot()
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .clear();
    safety::global().reset_for_test();
    ENABLED.store(false, Ordering::Relaxed);
}

// ---------------------------------------------------------------------------
// 测试
// ---------------------------------------------------------------------------

#[cfg(test)]
mod sensor_display_tests {
    use super::*;

    #[test]
    fn audio_status_combines_last_probe_with_live_microphone() {
        let _guard = crate::test_support::lock_globals();
        let cfg = Config {
            fake: false,
            port: 0,
            password_sha256: None,
            admin_token: None,
            bridge_token: None,
            boot_marker: std::path::PathBuf::from("/tmp/iir-audio-status-test-boot"),
        };
        safety::init_hub(&cfg);
        let store = crate::state::init_global("ros");
        reset_globals_for_test();

        let previous = AUDIO_PROBE.lock().unwrap().take();
        assemble_status();
        let missing = store.snapshot().audio;
        *AUDIO_PROBE.lock().unwrap() = Some(AudioProbe {
            devices: DevicePresence {
                speaker: true,
                mic_board: false,
                mic_usb: true,
            },
            volume: Some(42),
        });
        assemble_status();
        let present = store.snapshot().audio;
        *AUDIO_PROBE.lock().unwrap() = previous;
        reset_globals_for_test();

        assert_eq!(missing, Value::Null);
        assert_eq!(
            present,
            json!({
                "speaker": true,
                "mic_board": false,
                "mic_usb": true,
                "volume": 42,
                "mic": crate::mic::status_snapshot(),
            }),
        );
    }

    #[test]
    fn sensor_status_requires_recent_frames() {
        let _guard = crate::test_support::lock_globals();
        let cfg = Config {
            fake: false,
            port: 0,
            password_sha256: None,
            admin_token: None,
            bridge_token: None,
            boot_marker: std::path::PathBuf::from("/tmp/iir-sensor-status-test-boot"),
        };
        safety::init_hub(&cfg);
        let store = crate::state::init_global("ros");
        reset_globals_for_test();

        let probe = json!({"nodes_seen": {"camera_node": true, "lidar_node": true}});
        assert!(apply_probe(&probe));
        assemble_status();
        let nodes = store.snapshot().nodes;
        assert_eq!(nodes.camera_node, "offline");
        assert_eq!(nodes.lidar_node, "offline");

        {
            let now = safety::now_ms();
            let mut raw = raw_slot().lock().expect("raw poisoned");
            raw.image_rate.tick(now);
            raw.scan_rate.tick(now);
        }
        assemble_status();
        let nodes = store.snapshot().nodes;
        assert_eq!(nodes.camera_node, "online");
        assert_eq!(nodes.lidar_node, "online");

        std::thread::sleep(std::time::Duration::from_millis(3_100));
        assert!(apply_probe(&probe));
        assemble_status();
        let nodes = store.snapshot().nodes;
        assert_eq!(nodes.camera_node, "offline");
        assert_eq!(nodes.lidar_node, "offline");
        reset_globals_for_test();
    }
}
