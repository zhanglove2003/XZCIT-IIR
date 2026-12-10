//! `/ws/video` 媒体流通道（蓝图 §4.3 序列图）。
//!
//! 只推显示数据，不处理任何控制消息——控制与停车不经此路
//! （web_debug.py::_video_loop，2026-11-14 控制与视频分离）：
//! - 10Hz `{"t":"scan","p":[[deg,r],...],"hz":10.0,"n":有效点数,"all":总点数}`；
//! - 1Hz 且仅 seq 变化时 `{"t":"map", ... ,"d":"<zlib+base64>","seq":...,
//!   "pose":{x,y,th}}` 占据栅格（`d` 键名按蓝图 §4.3 序列图逐字）；
//! - 5Hz `{"t":"pose","pose":{...},"pose_age":...,"map_age":...}` 位姿；
//! - 仅存在「已登录且在控制页」会话时 `{"t":"img","d":...,"w":384,"h":216,
//!   "fps":16.0,"mime":"image/png"}` 相机帧（看/开分离：点云与栅格免登录
//!   直推，相机只在控制页显示）。
//!
//! 慢客户端丢帧降级（web_debug.py::_video_loop + VIDEO_DROP_LIMIT）：
//! - 出站队列满 → 丢弃本帧（显示数据可丢）并计数，连续丢满
//!   `VIDEO_DROP_LIMIT` 帧主动断开，前端自动重连；
//! - 发送超时 `DISPLAY_SEND_TIMEOUT_S`（500ms）说明可能发生部分写入，
//!   字节流不再可信，同样断开本连接。

use axum::extract::ws::{Message, WebSocket, WebSocketUpgrade};
use axum::response::Response;
use futures_util::{SinkExt, StreamExt};
use serde_json::json;
use tokio::sync::{mpsc, watch};

use crate::media::{self, MediaSnapshot, PoseSnapshot};
use crate::safety;

/// 状态轮询周期（ms）：与旧实现一致的主循环节拍。
const LOOP_PERIOD_MS: u64 = 20;
/// 扫描点推送周期（ms）：整圈约 8KB，画面上限 10Hz（web_debug.py:2408-2410）。
const SCAN_PERIOD_MS: u64 = 100;
/// 地图推送周期（ms）：SLAM 栅格变化不快，1Hz 且仅在 seq 变化时推。
const MAP_PERIOD_MS: u64 = 1000;
/// 位姿推送周期（ms）：静态地图下独立轻量 pose 帧按 5Hz 推。
const POSE_PERIOD_MS: u64 = 200;
/// Image push period (ms): ~16 fps cap for smooth JPEG preview over /ws/video.
/// 图像推送周期（ms）：约 16 fps 上限，兼顾流畅实时预览与带宽占用。
const IMG_PERIOD_MS: u64 = 60;
/// 显示帧发送可写等待时限（ms）。
const DISPLAY_SEND_TIMEOUT_MS: u64 = 500;
/// 连续丢弃多少帧后主动断开（慢客户端降级）。
const VIDEO_DROP_LIMIT: u32 = 60;
/// 出站队列容量。
const OUTBOUND_CAP: usize = 8;

/// `/ws/video` 端点。
pub async fn endpoint(upgrade: WebSocketUpgrade) -> Response {
    upgrade.on_upgrade(|socket| handle_socket(socket))
}

pub async fn handle_socket(socket: WebSocket) {
    let (mut sink, mut stream) = socket.split();
    let (tx, mut rx) = mpsc::channel::<Message>(OUTBOUND_CAP);
    let (close_tx, close_rx) = watch::channel(false);

    // 读侧只负责检测关闭：慢客户端断开时尽快终结推送循环。
    let reader = tokio::spawn(async move {
        while let Some(Ok(msg)) = stream.next().await {
            if matches!(msg, Message::Close(_)) {
                break;
            }
        }
        let _ = close_tx.send(true);
    });
    let _ = reader; // 主循环退出、sink 落地后自然结束

    let mut frames = VideoFrames::default();
    let mut drops: u32 = 0;

    let mut close_rx = close_rx;
    let mut ticker = tokio::time::interval(std::time::Duration::from_millis(LOOP_PERIOD_MS));
    ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);

    loop {
        tokio::select! {
            changed = close_rx.changed() => {
                if changed.is_err() || *close_rx.borrow() {
                    break;
                }
            }
            // 出站队列 → 套接字：带时限发送，超时即断开（部分写入不可信）。
            out = rx.recv() => {
                let Some(msg) = out else { break };
                let send = tokio::time::timeout(
                    std::time::Duration::from_millis(DISPLAY_SEND_TIMEOUT_MS),
                    sink.send(msg),
                ).await;
                match send {
                    Ok(Ok(())) => drops = 0,
                    Ok(Err(_)) | Err(_) => break,
                }
            }
            _ = ticker.tick() => {
                if *close_rx.borrow() {
                    break;
                }
                let now = safety::now_ms();
                let media = media::global().snapshot();
                for frame in frames.build(now, &media, || safety::global().has_live_control()) {
                    match tx.try_send(Message::Text(frame.into())) {
                        Ok(()) => drops = 0,
                        Err(mpsc::error::TrySendError::Full(_)) => drops += 1,
                        Err(mpsc::error::TrySendError::Closed(_)) => {
                            drops = VIDEO_DROP_LIMIT;
                            break;
                        }
                    }
                }
                if drops >= VIDEO_DROP_LIMIT {
                    // 慢客户端降级：主动断开，页面会自动重连（web_debug.py:2500-2505）。
                    crate::log_warn!("视频客户端连续 {VIDEO_DROP_LIMIT} 帧不可写，主动断开（慢客户端降级）");
                    break;
                }
            }
        }
    }

    // 关闭 WebSocket：向对端发送 Close 帧。
    let _ = sink.send(Message::Close(None)).await;
    let _ = rx.close();
}

#[derive(Default)]
struct FrameCursor {
    last: u64,
    next: u64,
}

impl FrameCursor {
    fn ready(&self, version: u64, now: u64) -> bool {
        version != self.last && now >= self.next
    }

    fn advance(&mut self, version: u64, now: u64, period: u64) {
        self.last = version;
        self.next = now + period;
    }
}

#[derive(Default)]
struct VideoFrames {
    image: FrameCursor,
    scan: FrameCursor,
    map: FrameCursor,
    pose: FrameCursor,
}

impl VideoFrames {
    /// Build one tick of outbound frames in image, scan, map, pose order.
    fn build(
        &mut self,
        now: u64,
        media: &MediaSnapshot,
        has_live_control: impl FnOnce() -> bool,
    ) -> Vec<String> {
        let mut out = Vec::with_capacity(4);

        // The Web UI hides the preview once WHEP connects.
        if self.image.ready(media.image_seq, now)
            && !media.image_b64.is_empty()
            && has_live_control()
        {
            self.image.advance(media.image_seq, now, IMG_PERIOD_MS);
            out.push(
                json!({
                    "t": "img",
                    "d": media.image_b64.as_ref(),
                    "w": media.image_w,
                    "h": media.image_h,
                    "fps": media.image_fps,
                    "mime": media.image_mime,
                })
                .to_string(),
            );
        }

        // 雷达点云：10Hz 上限，新帧才推。
        if self.scan.ready(media.scan_seq, now) && !media.scan.is_empty() {
            self.scan.advance(media.scan_seq, now, SCAN_PERIOD_MS);
            let pts: Vec<[f64; 2]> = media.scan.iter().map(|(d, r)| [*d, *r]).collect();
            out.push(
                json!({
                    "t": "scan",
                    "p": pts,
                    "hz": media.scan_hz,
                    "n": media.scan_valid,
                    "all": media.scan.len(),
                })
                .to_string(),
            );
        }

        // 占据栅格：seq 变化才推，1Hz 上限；位姿与栅格同帧携带。
        if media.grid.seq != 0 && self.map.ready(media.grid.seq, now) {
            self.map.advance(media.grid.seq, now, MAP_PERIOD_MS);
            self.pose
                .advance(media.pose.map_or(0, |pose| pose.seq), now, POSE_PERIOD_MS);
            let grid_age = unix_now() - media.grid.grid_t_unix;
            out.push(
                json!({
                    "t": "map",
                    "seq": media.grid.seq,
                    "w": media.grid.w,
                    "h": media.grid.h,
                    "res": media.grid.res,
                    "ox": media.grid.ox,
                    "oy": media.grid.oy,
                    "age": (grid_age * 100.0).round() / 100.0,
                    "d": media.grid.data_b64.as_ref(),
                    "pose": pose_value(media.pose),
                    "pose_age": pose_age_value(media.pose, now),
                })
                .to_string(),
            );
        } else if let Some(pose) = media.pose
            && self.pose.ready(pose.seq, now)
        {
            // 静态地图模式下单独推实时位姿（5Hz，避免重复发送整幅栅格）。
            self.pose.advance(pose.seq, now, POSE_PERIOD_MS);
            let map_age = unix_now() - media.grid.grid_t_unix;
            out.push(
                json!({
                    "t": "pose",
                    "pose": pose_value(Some(pose)),
                    "pose_age": pose_age_value(Some(pose), now),
                    "map_age": (map_age * 100.0).round() / 100.0,
                })
                .to_string(),
            );
        }

        out
    }
}

fn pose_value(pose: Option<PoseSnapshot>) -> serde_json::Value {
    let (x, y, th) = pose.map_or((0.0, 0.0, 0.0), |pose| pose.position);
    json!({
        "x": (x * 1000.0).round() / 1000.0,
        "y": (y * 1000.0).round() / 1000.0,
        "th": (th * 10000.0).round() / 10000.0,
    })
}

fn pose_age_value(pose: Option<PoseSnapshot>, now: u64) -> Option<f64> {
    pose.map(|pose| {
        let age = pose.age_ms(now) as f64 / 1000.0;
        (age * 100.0).round() / 100.0
    })
}

fn unix_now() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::media::{GridSnapshot, MediaStore};

    #[test]
    fn a_pose_at_zero_is_available_and_updates_within_the_same_millisecond() {
        let media = MediaStore::default();
        let mut frames = VideoFrames::default();
        assert!(frames.build(0, &media.snapshot(), || false).is_empty());

        media.publish_pose((1.0, 2.0, 0.5), || 0);
        let initial = frames.build(0, &media.snapshot(), || false);
        assert_eq!(initial.len(), 1);
        let initial: serde_json::Value = serde_json::from_str(&initial[0]).unwrap();
        assert_eq!(initial["pose_age"], 0.0);

        media.publish_pose((3.0, 4.0, 0.5), || 0);
        let updated = frames.build(200, &media.snapshot(), || false);
        assert_eq!(updated.len(), 1);
        let updated: serde_json::Value = serde_json::from_str(&updated[0]).unwrap();
        assert_eq!(updated["pose"], json!({"x": 3.0, "y": 4.0, "th": 0.5}));
        assert_eq!(updated["pose_age"], 0.2);
    }

    #[test]
    fn a_map_consumes_the_pose_for_this_connection_but_not_for_other_viewers() {
        let media = MediaStore::default();
        media.publish_grid(GridSnapshot {
            seq: 1,
            w: 3,
            h: 2,
            res: 0.05,
            ox: 0.0,
            oy: 0.0,
            data_b64: "grid".into(),
            grid_t_unix: 0.0,
        });
        media.publish_pose((1.2344, -0.6784, 0.12346), || 900);
        let snapshot = media.snapshot();
        let mut first = VideoFrames::default();
        let frames = first.build(1000, &snapshot, || panic!("no image to authorize"));
        assert_eq!(frames.len(), 1);
        let map: serde_json::Value = serde_json::from_str(&frames[0]).unwrap();
        assert_eq!(map["t"], "map");
        assert_eq!(map["pose"], json!({"x": 1.234, "y": -0.678, "th": 0.1235}));
        assert_eq!(map["pose_age"], 0.1);

        assert!(first.build(1000, &snapshot, || false).is_empty());
        assert_eq!(
            VideoFrames::default()
                .build(1000, &snapshot, || false)
                .len(),
            1
        );

        media.publish_pose((2.0, 3.0, 0.5), || 1050);
        let mut snapshot = media.snapshot();
        snapshot.grid = std::sync::Arc::new(GridSnapshot {
            seq: 2,
            w: 3,
            h: 2,
            res: 0.05,
            ox: 0.0,
            oy: 0.0,
            data_b64: "grid".into(),
            grid_t_unix: 0.0,
        });
        assert!(first.build(1199, &snapshot, || false).is_empty());
        let frames = first.build(1200, &snapshot, || false);
        assert_eq!(frames.len(), 1);
        let pose: serde_json::Value = serde_json::from_str(&frames[0]).unwrap();
        assert_eq!(pose["t"], "pose");
        assert_eq!(pose["pose_age"], 0.15);

        media.publish_image("image", 9, 6, "image/png", 15.0);
        media.publish_scan(vec![(0.0, 1.0)], 1, 10.0);
        let frames = VideoFrames::default().build(1200, &media.snapshot(), || true);
        let kinds: Vec<_> = frames
            .iter()
            .map(|frame| serde_json::from_str::<serde_json::Value>(frame).unwrap()["t"].clone())
            .collect();
        assert_eq!(kinds, ["img", "scan", "map"]);
    }

    #[test]
    fn skipped_images_remain_pending_until_control_is_live() {
        let media = MediaStore::default();
        media.publish_image("image", 9, 6, "image/png", 15.0);
        media.publish_scan(vec![(0.0, 1.0)], 1, 10.0);
        let snapshot = media.snapshot();
        let mut frames = VideoFrames::default();

        let observer = frames.build(500, &snapshot, || false);
        assert_eq!(observer.len(), 1);
        let scan: serde_json::Value = serde_json::from_str(&observer[0]).unwrap();
        assert_eq!(scan["t"], "scan");

        let operator = frames.build(500, &snapshot, || true);
        assert_eq!(operator.len(), 1);
        let image: serde_json::Value = serde_json::from_str(&operator[0]).unwrap();
        assert_eq!(image["t"], "img");
        assert!(
            frames
                .build(500, &snapshot, || panic!("same frame"))
                .is_empty()
        );

        media.publish_image("new", 9, 6, "image/png", 15.0);
        let snapshot = media.snapshot();
        assert!(
            frames
                .build(559, &snapshot, || panic!("throttled"))
                .is_empty()
        );
        assert_eq!(frames.build(560, &snapshot, || true).len(), 1);
    }
}
