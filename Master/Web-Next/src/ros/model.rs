use super::*;

// 小工具：定窗频率计 / 里程积分
// ---------------------------------------------------------------------------

/// 固定窗口频率计（web_debug.py:1104-1123 RateMeter 的移植）。
/// 窗口到期才更新，避免抖动。
#[derive(Default)]
pub(crate) struct RateMeter {
    pub(crate) window_s: f64,
    pub(crate) n: u64,
    pub(crate) t0_ms: Option<u64>,
    pub(crate) last_frame_ms: Option<u64>,
    pub(crate) hz: f64,
}

impl RateMeter {
    pub(crate) fn new(window_s: f64) -> Self {
        Self {
            window_s,
            n: 0,
            t0_ms: None,
            last_frame_ms: None,
            hz: 0.0,
        }
    }
    /// 记一次到达，返回当前频率（窗口内保持上次值）。t0 用 Option：
    /// safety::now_ms() 在进程启动的头几毫秒就是合法的 0，不能用 0 当
    /// 「未起始」哨兵。
    pub(crate) fn tick(&mut self, now_ms: u64) -> f64 {
        self.last_frame_ms = Some(now_ms);
        if self.t0_ms.is_none() {
            self.t0_ms = Some(now_ms);
        }
        self.n += 1;
        let dt = now_ms.saturating_sub(self.t0_ms.unwrap_or(now_ms)) as f64 / 1000.0;
        if dt >= self.window_s {
            self.hz = (self.n as f64 / dt * 10.0).round() / 10.0;
            self.n = 0;
            self.t0_ms = Some(now_ms);
        }
        self.hz
    }
    pub(crate) fn value(&self) -> f64 {
        self.hz
    }
}

/// 里程积分器（chassis_status.py:59-89 MileageIntegrator 的移植）：
/// 对固件上报 vx 做 trapezoid 时间积分；停车不增长，丢帧期间（dt 超过
/// max_step_s）不计入。软件积分，不是轮式里程计。
#[derive(Default)]
pub(crate) struct MileageIntegrator {
    pub(crate) last_t_ms: Option<u64>,
    pub(crate) last_vx: Option<f64>,
    pub(crate) distance_m: f64,
}

impl MileageIntegrator {
    pub(crate) fn update(&mut self, vx_mm_s: i64, now_ms: u64) {
        let vx = vx_mm_s as f64 / 1000.0;
        if let Some(t) = self.last_t_ms {
            let dt = (now_ms.saturating_sub(t)) as f64 / 1000.0;
            if (0.0..=MILEAGE_MAX_STEP_S).contains(&dt) {
                let prev = self.last_vx.unwrap_or(vx);
                self.distance_m += (0.5 * (prev + vx)).abs() * dt;
            }
        }
        self.last_t_ms = Some(now_ms);
        self.last_vx = Some(vx);
    }
    pub(crate) fn trip(&self) -> f64 {
        self.distance_m
    }
}

pub(crate) fn round2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

pub(crate) fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

pub(crate) fn round4(v: f64) -> f64 {
    (v * 10000.0).round() / 10000.0
}

// ---------------------------------------------------------------------------
// 原始缓存（状态类帧的落库点，20Hz 装配任务折算进 StateStore）
// ---------------------------------------------------------------------------

/// `/diagnostics` 里底盘状态的解析结果（chassis.py:62-90 的键名候选匹配
/// 由垫片完成；hub 只收转换后的垫片帧字段）。level/message 属契约帧字段，
/// 旧 chassis_view 同样不渲染，仅落库备查。
#[allow(dead_code)]
pub(crate) struct ChassisRaw {
    pub(crate) voltage_mv: Option<i64>,
    pub(crate) vx_mm_s: Option<i64>,
    pub(crate) vy_mm_s: Option<i64>,
    pub(crate) yaw_rate_mrad_s: Option<i64>,
    pub(crate) stop_flag: Option<i64>,
    pub(crate) ultrasonic_front_mm: Option<i64>,
    pub(crate) level: Option<i64>,
    pub(crate) message: String,
}

/// 雷达诊断（sensors.py:39-63 parse_diagnostic 的垫片侧产物）。
pub(crate) struct LidarDiagRaw {
    pub(crate) level: Option<i64>,
    pub(crate) message: String,
    pub(crate) state: String,
    pub(crate) reason: String,
    pub(crate) age_s: Option<f64>,
    pub(crate) coverage: Option<f64>,
    pub(crate) reconnects: Option<i64>,
    pub(crate) port: String,
    pub(crate) frames_ok: Option<i64>,
    pub(crate) frames_bad: Option<i64>,
}

/// 一路速度命令回显（web_debug.py::on_cmd + _copy_twist）。vy 属契约帧
/// 字段；CmdView 只展示 vx/wz（chassis.py::cmd_view 同）。
#[allow(dead_code)]
pub(crate) struct CmdRaw {
    pub(crate) vx: f64,
    pub(crate) vy: f64,
    pub(crate) wz: f64,
}

/// navigate_to_pose 反馈（nav_goal.py:248-269 的字段）。
pub(crate) struct NavFeedbackRaw {
    pub(crate) rid: String,
    pub(crate) dist: Option<f64>,
    pub(crate) eta: Option<f64>,
    pub(crate) x: Option<f64>,
    pub(crate) y: Option<f64>,
}

/// 探测帧的节点可见时间戳（hub 单调毫秒；None=最近一次探测不在线）。
#[derive(Default)]
pub(crate) struct NodesSeen {
    pub(crate) camera_node: Option<u64>,
    pub(crate) lidar_node: Option<u64>,
    pub(crate) chassis_status_node: Option<u64>,
}

/// Exponential smoothing and monotonic discharge ratchet for battery display.
/// 对电池展示电压与电量做指数滤波及放电单调锁存，避免 ADC 毛刺引发数值上下跳变。
#[derive(Default)]
pub(crate) struct BatteryDisplayFilter {
    pub(crate) ema_v: Option<f64>,
    pub(crate) display_v: Option<f64>,
    pub(crate) display_pct: Option<i64>,
    pub(crate) was_charging: Option<bool>,
}

impl BatteryDisplayFilter {
    /// Update filter with a raw millivolt reading; discharge values only stay flat or decrease.
    /// 输入底盘原始毫伏值并更新平滑显示值；非充电状态下仅允许持平或下降，绝不反弹递增。
    pub(crate) fn update(&mut self, voltage_mv: i64, charging: Option<bool>) {
        if voltage_mv <= 0 {
            return;
        }
        let raw_v = voltage_mv as f64 / 1000.0;
        let filtered = match self.ema_v {
            // Reset EMA on first frame or a large step (e.g. charger/battery swap >= 0.8 V).
            // 首帧或发生大于等于 0.8 V 跃变（如插拔充电器/换电）时立即重置滤波基准。
            None => raw_v,
            Some(prev) if (raw_v - prev).abs() >= 0.8 => raw_v,
            Some(prev) => prev + 0.08 * (raw_v - prev),
        };
        self.ema_v = Some(filtered);

        let entering_charge = charging == Some(true) && self.was_charging != Some(true);
        if entering_charge {
            self.ema_v = Some(raw_v);
        }
        let cand_v = (filtered * 10.0).round() / 10.0;
        let cand_pct = crate::state::BatteryView::from_voltage(Some(cand_v))
            .percent
            .unwrap_or(0);

        match (self.display_v, self.display_pct) {
            (None, _) | (_, None) => {
                self.display_v = Some(cand_v);
                self.display_pct = Some(cand_pct);
            }
            (Some(prev_v), Some(prev_pct)) => {
                if charging != Some(false) {
                    // Charging or unknown: show the filtered voltage in either direction.
                    // 充电或状态未知时，显示滤波后的电压升降。
                    let next_v = if entering_charge {
                        (raw_v * 10.0).round() / 10.0
                    } else {
                        cand_v
                    };
                    self.display_v = Some(next_v);
                    self.display_pct =
                        crate::state::BatteryView::from_voltage(Some(next_v)).percent;
                } else if self.was_charging == Some(true) {
                    // Unplugged charger: re-anchor discharge ratchet to current settled voltage.
                    // 拔下充电器退出充电态时，重新锚定当前静置电压作为新的放电下降基准。
                    self.display_v = Some(cand_v);
                    self.display_pct = Some(cand_pct);
                } else if filtered <= prev_v - 0.08 {
                    // Apply 80 mV hysteresis before stepping display down by 0.1 V; never step up.
                    // 放电时仅在滤波值低于当前显示值 80 mV 以上才向下步进，严禁回升跳变。
                    let next_v = cand_v.min(prev_v);
                    let next_pct = crate::state::BatteryView::from_voltage(Some(next_v))
                        .percent
                        .unwrap_or(cand_pct);
                    self.display_v = Some(next_v);
                    self.display_pct = Some(prev_pct.min(next_pct));
                }
            }
        }
        self.was_charging = charging;
    }

    /// Build `BatteryView` from the stabilized display state.
    /// 基于平滑单调锁存后的显示电压与电量构造前端电池视图。
    pub(crate) fn build_view(&self, raw_fresh_v: Option<f64>) -> BatteryView {
        if raw_fresh_v.is_none() {
            return BatteryView::no_data();
        }
        let Some(v) = self.display_v else {
            return BatteryView::from_voltage(raw_fresh_v);
        };
        let mut view = BatteryView::from_voltage(Some(v));
        if let Some(pct) = self.display_pct {
            view.percent = Some(pct);
        }
        view
    }
}

/// 全部状态类帧的原始缓存。时间戳一律 hub 单调毫秒（safety::now_ms），
/// 不信任垫片上报的 mono_ms。
#[derive(Default)]
/// 时间戳一律 Option<u64>（hub 单调毫秒）：None=从未收到——safety::now_ms()
/// 启动头几毫秒就是 0，不能用 0 当「从未」哨兵。
pub(crate) struct Raw {
    pub(crate) chassis: Option<ChassisRaw>,
    pub(crate) chassis_t: Option<u64>,
    pub(crate) bat_filter: BatteryDisplayFilter,
    pub(crate) dock_charging: Option<bool>,
    pub(crate) dock_charging_t: Option<u64>,
    pub(crate) lidar_diag: Option<LidarDiagRaw>,
    pub(crate) diag_t: Option<u64>,
    pub(crate) imu_hz: Option<f64>,
    pub(crate) imu_t: Option<u64>,
    /// nav / demo / manual / auto 四路命令回显。
    pub(crate) cmds: [Option<CmdRaw>; 4],
    pub(crate) cmd_t: [Option<u64>; 4],
    pub(crate) nav_seen_t: Option<u64>,
    pub(crate) drive_safety: Option<Value>,
    pub(crate) drive_safety_t: Option<u64>,
    pub(crate) moving: Option<Vec<i64>>,
    pub(crate) moving_t: Option<u64>,
    pub(crate) nodes_seen: NodesSeen,
    /// Whether the shim's NavigateToPose action client sees a live server.
    /// 垫片 NavigateToPose 动作客户端是否检测到在线服务端。
    pub(crate) nav_ready: bool,
    /// Hub monotonic ms timestamp of the latest nav_ready observation.
    /// 最近一次 nav_ready 观测的 Hub 单调毫秒时间戳。
    pub(crate) nav_ready_t: Option<u64>,
    pub(crate) safety: Option<Value>,
    pub(crate) safety_seen_t: Option<u64>,
    pub(crate) nav_feedback: Option<NavFeedbackRaw>,
    pub(crate) nav_feedback_t: Option<u64>,
    /// 最近一次 nav_result 携带的 Nav2 error_code 文本。
    pub(crate) last_plan_error: String,
    /// 最近一次帧批到达时刻（web_bridge 活性判定）。
    pub(crate) last_batch_ms: Option<u64>,
    pub(crate) mileage: MileageIntegrator,
    /// 雷达/相机 2s 窗口实测（web_debug.py:1338-1346,1285-1293）；
    /// 底盘 1s 窗口（web_debug.py:1107 RateMeter 缺省）。
    pub(crate) scan_rate: RateMeter,
    pub(crate) image_rate: RateMeter,
    pub(crate) chassis_rate: RateMeter,
}

impl Raw {
    pub(crate) fn new() -> Self {
        Self {
            scan_rate: RateMeter::new(2.0),
            image_rate: RateMeter::new(2.0),
            chassis_rate: RateMeter::new(1.0),
            ..Default::default()
        }
    }
}

pub(crate) static RAW: OnceLock<Mutex<Raw>> = OnceLock::new();

pub(crate) fn raw_slot() -> &'static Mutex<Raw> {
    RAW.get_or_init(|| Mutex::new(Raw::new()))
}

// ---------------------------------------------------------------------------
