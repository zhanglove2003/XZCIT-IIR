//! ros 模式桥接层：`/bridge` 两端点 + 帧落库 + 出口命令队列 + 20Hz 看护装配。
//!
//! 数据面（契约 frameMap）：垫片（deploy/ros_bridge_shim.py）逐字复刻旧
//! web_debug.py Bridge 的订阅与转换，把「垫片帧」批量 POST 到
//! `POST /bridge/frames`；本模块按 FakeEngine 的写入路径落库——
//! img/scan/map/pose 写 `fake::media_slot()`（Arc 换新 = last-wins，
//! fake.rs:269-298 同款），状态类帧写本模块原始缓存 `Raw`，由 20Hz
//! 装配任务折算进 `StateStore.update`（state.rs:400-404），最终由
//! ws_video.rs 的既有节流逻辑推给浏览器。
//!
//! 控制面（契约 commandMap）：hub 侧状态机在 safety.rs（fake/ros 共用）；
//! ros 模式在「意图对账」模式下派生 ROS 出口命令——所有 Control 变更点
//! （ws_control handler、20Hz 看护 tick 的三个状态转变、conn_closed）写
//! 出口意图，20Hz tick 末尾统一对账差量派发；垫片经
//! `GET /bridge/commands` 长轮询取走并发布到 ROS 话题。
//!
//! 安全边界：
//! - 令牌：环境变量 `OPI_BRIDGE_TOKEN`，`X-Bridge-Token` 头，常数时间
//!   比较（safety.rs::ct_eq 模式）；401 不区分「缺/错」且不回显令牌。
//!   Web-Next 绑 0.0.0.0（main.rs:174），无令牌的裸端点会被同网段任意
//!   主机伪造（上行注入假状态、下行偷走 nav_goal 驱动实车）。
//! - 边沿触发命令（rearm_request / ultrasonic_rearm / nav_goal /
//!   nav_cancel）永不随 cursor 补投重放——重放陈旧解停请求会在无用户
//!   动作时解锁下游 guard（guard_bridge.py:195-211,258-261 语义）。
//! - 活性：>10s 无任何帧批（含 probe）→ nodes.web_bridge=offline；窗口
//!   必须大于垫片 probe 周期（3s）并留余量，防传感器静默时抖动。
//!
//! 与旧实现的对齐点（行号见旧仓库 Web/opi_robot/）：
//! - 新鲜度常数：SCAN/IMAGE/DIAG/CHASSIS/IMU/CMD（web_debug.py:805-812）；
//! - drive_safety_view 的 ttl 语义（web_debug.py:2027-2052）；
//! - 里程积分 trapezoid + 0.5s 丢帧上限（chassis_status.py:59-89）；
//! - guard_authorize 按值去重（web_debug.py:900-906）；
//! - 巡逻 rid 推进：accepted→pending、succeeded→index+1/回绕 laps+1、
//!   failed/cancelled→锁停、锁停中迟到接受→立即取消（patrol.py:521-581）；
//! - 15s 在途未接受超时锁停（patrol.py:613-620）。

pub(crate) use std::collections::{HashMap, VecDeque};
pub(crate) use std::io::Read as _;
pub(crate) use std::sync::atomic::{AtomicBool, Ordering};
pub(crate) use std::sync::{Arc, Mutex, OnceLock};
pub(crate) use std::time::{Duration, Instant};

pub(crate) use axum::Router;
pub(crate) use axum::body::Bytes;
pub(crate) use axum::extract::{DefaultBodyLimit, Query};
pub(crate) use axum::http::{HeaderMap, StatusCode, header};
pub(crate) use axum::response::{IntoResponse, Response};
pub(crate) use axum::routing::{get, post};
pub(crate) use serde_json::{Value, json};

pub(crate) use crate::Config;
pub(crate) use crate::fake::{self, GridPub};
pub(crate) use crate::safety::{self, Hub};
pub(crate) use crate::state::{
    BatteryView, ChassisView, CmdView, CmdViews, CruiseView, DriveSafetyView, ImuView, NodesView,
    StateStore, StatusPayload, TaskState, TaskView,
};

// ---------------------------------------------------------------------------
// 常数（对齐旧实现与契约）
// ---------------------------------------------------------------------------

/// 单批帧数上限（契约 endpointContract①）。
pub const FRAME_BATCH_MAX: usize = 256;
/// 请求体上限：8MB（图像 base64 主要体积；垫片与 Web-Next 同板走回环）。
pub const BODY_LIMIT_BYTES: usize = 8 * 1024 * 1024;
/// 垫片活性窗口（ms）：>10s 无任何帧批（含 probe）判 offline。必须大于
/// 垫片 probe 周期（3s）并留余量，防传感器静默但垫片健康时抖动。
pub const BRIDGE_OFFLINE_MS: u64 = 10_000;
/// patrol_status frame push period (ms): push Hub snapshots at 2 Hz so ROS
/// subscribers stay fresh within the 2 s OTA window and expire fail-closed.
/// patrol_status 帧捎带周期（ms）：以 2 Hz 推送 Hub 快照，在 2 秒 OTA 窗口内保持新鲜并支持断链失败关闭。
pub const PATROL_FRAME_PERIOD_MS: u64 = 500;
/// 命令环形保留条数（契约 endpointContract②）。
pub const CMD_RING_MAX: usize = 256;
/// 命令确认（cmd_ack）等待时限（ms）。
pub const CMD_ACK_TIMEOUT_MS: u64 = 2000;
/// 全局重定位（numpy 扫描-地图匹配）ack 等待时限（ms）：垫片经子进程跑
/// 独立 Python 避开 GIL 争用（小核 ~4–5s），子进程超时上限 30s 再留余量。
pub const RELOCALIZE_ACK_TIMEOUT_MS: u64 = 35_000;
/// 长轮询等待上限（ms）：契约 wait_ms=20000 缺省，钳到 30s 防连接被中间
/// 设备掐断。
pub const CMD_WAIT_MAX_MS: u64 = 30_000;

// 旧 web_debug.py:805-812 的新鲜度常数（秒）。
const SCAN_TIMEOUT_S: f64 = 1.5;
const IMAGE_TIMEOUT_S: f64 = 3.0;
const DIAG_TIMEOUT_S: f64 = 3.0;
const CHASSIS_TIMEOUT_S: f64 = 2.0;
const IMU_TIMEOUT_S: f64 = 2.0;
const CMD_TIMEOUT_S: f64 = 1.0;
/// 节点在线窗口（web_debug.py::node_view 默认 6.0s）。
const NODE_ONLINE_S: f64 = 6.0;
/// 里程积分最大步长（chassis_status.py:53 MAX_STEP_S = 0.5）。
const MILEAGE_MAX_STEP_S: f64 = 0.5;
/// 点选导航目标范围（nav_goal.py:26-29；地图栅格 584×256@0.05，原点
/// -8.28,-8.03，覆盖已扫区留余量）。
pub const GOAL_MIN_X: f64 = -8.0;
pub const GOAL_MAX_X: f64 = 22.0;
pub const GOAL_MIN_Y: f64 = -8.0;
pub const GOAL_MAX_Y: f64 = 8.0;
/// 目标与车的最小间距（nav_goal.py:31 GOAL_MIN_DIST_M——旧代码里是
/// 未被引用的死常量，契约 risks#7 要求 ros 模式落成真校验）。
pub const GOAL_MIN_DIST_M: f64 = 0.3;

// ---------------------------------------------------------------------------

mod http;
mod inputs;
mod model;
mod patrol_nav;
mod queue;
mod status;
#[cfg(test)]
mod tests;

pub(crate) use http::*;
pub(crate) use inputs::*;
pub(crate) use model::*;
pub(crate) use patrol_nav::*;
pub(crate) use queue::*;
pub(crate) use status::*;

// 全局开关与令牌
// ---------------------------------------------------------------------------

pub(crate) static ENABLED: AtomicBool = AtomicBool::new(false);
pub(crate) static TOKEN: OnceLock<Option<String>> = OnceLock::new();
/// 服务端纪元缓存（装配用，避免 20Hz 整份克隆 StateStore）。
pub(crate) static SRV_EPOCH: OnceLock<i64> = OnceLock::new();

/// ros 模式是否已装配（ws_control据此分叉 fake/ros 出口）。
pub fn enabled() -> bool {
    ENABLED.load(Ordering::Relaxed)
}

/// Return `(ota_valid, nav_client_ready)` from live shim telemetry in ROS mode.
/// 在 ROS 模式下依据实时垫片遥测返回 `(ota_valid, nav_client_ready)`。
///
/// Fake mode has no external ROS bridge and returns `(true, true)`.
/// Fake 模式无外部 ROS 桥接，返回 `(true, true)`。
pub fn ota_nav_evidence(now_ms: u64) -> (bool, bool) {
    if !enabled() {
        return (true, true);
    }
    let raw = raw_slot().lock().expect("raw poisoned");
    let bridge_up = raw
        .last_batch_ms
        .is_some_and(|t| now_ms.saturating_sub(t) < BRIDGE_OFFLINE_MS);
    let nav_ready = raw.nav_ready
        && raw
            .nav_ready_t
            .is_some_and(|t| now_ms.saturating_sub(t) < BRIDGE_OFFLINE_MS);
    (bridge_up, bridge_up && nav_ready)
}

pub(crate) fn init_token(cfg: &Config) {
    let _ = TOKEN.get_or_init(|| cfg.bridge_token.clone());
}

/// 令牌校验：`X-Bridge-Token` 头，常数时间比较（safety.rs::ct_eq 模式）。
/// 401 不区分「缺/错」，不回显令牌（防探测）。
pub(crate) fn token_ok(headers: &HeaderMap) -> bool {
    let Some(configured) = TOKEN.get().and_then(Option::as_deref) else {
        // 未配置令牌：拒绝一切（fail-closed；maybe_start 会打警告）。
        return false;
    };
    let Some(provided) = headers.get("x-bridge-token").and_then(|v| v.to_str().ok()) else {
        return false;
    };
    safety::ct_eq(provided.as_bytes(), configured.as_bytes())
}
