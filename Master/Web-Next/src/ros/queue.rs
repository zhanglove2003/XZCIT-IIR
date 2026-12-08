use super::*;

// 出口命令队列（GET /bridge/commands 长轮询的数据源）
// ---------------------------------------------------------------------------

pub(crate) struct QueuedCmd {
    pub(crate) id: u64,
    pub(crate) body: Value,
    /// 值语义幂等命令（license_forward / guard_authorize / manual_cmd /
    /// manual_zero / cruise_enable）：可按 cursor 补投。边沿触发命令
    /// （rearm_request / ultrasonic_rearm / nav_goal / nav_cancel /
    /// patrol_status）false——投递一次即出队，永不重放。
    pub(crate) replayable: bool,
    pub(crate) delivered: bool,
}

pub(crate) struct QueueInner {
    pub(crate) next_id: u64,
    pub(crate) ring: VecDeque<QueuedCmd>,
    /// patrol_status 最新帧槽位（等价旧 _patrol['publisher'] 的 10Hz 流：
    /// 只有最新一帧有意义，未投递就被下一帧顶替）。
    pub(crate) patrol_slot: Option<Value>,
    /// 垫片最近一次轮询声明的 cursor（cmds_pending 判定基准）。
    pub(crate) last_cursor: u64,
}

/// 出口命令队列：单消费者（垫片），Notify 即时唤醒长轮询。
pub struct CommandQueue {
    pub(crate) st: Mutex<QueueInner>,
    pub(crate) notify: tokio::sync::Notify,
}

pub(crate) static QUEUE: OnceLock<CommandQueue> = OnceLock::new();

pub(crate) fn queue_slot() -> &'static CommandQueue {
    QUEUE.get_or_init(|| CommandQueue {
        st: Mutex::new(QueueInner {
            next_id: 1,
            ring: VecDeque::new(),
            patrol_slot: None,
            last_cursor: 0,
        }),
        notify: tokio::sync::Notify::new(),
    })
}

impl CommandQueue {
    /// 入队一条出口命令，返回命令 id。命令体会带上自身 id（垫片的
    /// cmd_ack 按 id 回执：ultrasonic_rearm / cruise_enable 需要垫片如实
    /// 回报发布成败，契约 commandMap 两行）。
    pub(crate) fn push(&self, body: Value, replayable: bool) -> u64 {
        let mut st = self.st.lock().expect("queue poisoned");
        let id = st.next_id;
        st.next_id += 1;
        let mut body = body;
        if let Value::Object(map) = &mut body {
            map.insert("id".into(), json!(id));
        }
        st.ring.push_back(QueuedCmd {
            id,
            body,
            replayable,
            delivered: false,
        });
        while st.ring.len() > CMD_RING_MAX {
            // 溢出丢最老，但优先丢已投递条目：ring 中 delivered==true 的一定
            // 是值语义命令（边沿命令投递即出队，见 poll 的 retain），补投已
            // 消费过，再丢不损补投语义；未投递的值语义命令（license_forward
            // 10Hz 积压）尽可能保留（评审 low：环形溢出区分 delivered）。
            // 全为未投递时才丢最老——方向 fail-safe：下游 guard 有 350ms
            // 许可超时锁停兜底，丢帧不丢安全性。
            let drop_idx = st.ring.iter().position(|c| c.delivered).unwrap_or(0);
            st.ring.remove(drop_idx);
        }
        drop(st);
        self.notify.notify_one();
        id
    }

    /// patrol_status 特殊入队：只保留最新一帧（顶替未投递的旧帧）。
    pub(crate) fn push_patrol_frame(&self, frame: Value) {
        let mut st = self.st.lock().expect("queue poisoned");
        st.patrol_slot = Some(json!({ "c": "patrol_status", "frame": frame }));
        drop(st);
        self.notify.notify_one();
    }

    /// bridge_hello（垫片重连）：清空未投递命令。由新许可流自然重新武装
    /// guard，避免旧积压错序（契约 endpointContract②修订）。
    pub(crate) fn clear_undelivered(&self) {
        let mut st = self.st.lock().expect("queue poisoned");
        st.ring.retain(|c| c.delivered);
        if st.last_cursor >= st.next_id {
            st.last_cursor = 0;
        }
        st.patrol_slot = None;
    }

    /// 是否还有垫片没见过的命令（POST /bridge/frames 响应的 cmds_pending，
    /// 供垫片立即转命令轮询）。
    pub(crate) fn pending(&self) -> bool {
        let st = self.st.lock().expect("queue poisoned");
        st.patrol_slot.is_some()
            || st
                .ring
                .iter()
                .any(|c| c.id > st.last_cursor && (c.replayable || !c.delivered))
    }

    /// 长轮询：返回 (cmds, new_cursor)。值语义命令按 cursor 补投；边沿
    /// 命令投递即出队。`wait_ms` 内无命令返回空表。
    pub(crate) async fn poll(&self, cursor: u64, wait_ms: u64) -> (Vec<Value>, u64) {
        let deadline = Instant::now() + Duration::from_millis(wait_ms.min(CMD_WAIT_MAX_MS));
        let mut eff_cursor = cursor;
        loop {
            {
                let mut st = self.st.lock().expect("queue poisoned");
                if eff_cursor >= st.next_id {
                    // 垫片带着上一代 web_next 进程的旧 cursor 来轮询（例如单边
                    // 重启 web_next 后 next_id 从 1 重新计数）：自动归零同步。
                    eff_cursor = 0;
                    st.last_cursor = 0;
                } else {
                    st.last_cursor = st.last_cursor.max(eff_cursor);
                }
                let mut out = Vec::new();
                if let Some(frame) = st.patrol_slot.take() {
                    out.push(frame);
                }
                let mut max_id = 0u64;
                for c in st.ring.iter_mut() {
                    if c.id > eff_cursor && (c.replayable || !c.delivered) {
                        out.push(c.body.clone());
                        c.delivered = true;
                        max_id = c.id;
                    }
                }
                // 边沿命令投递即出队（不再占用环形容量）。
                st.ring.retain(|c| c.replayable || !c.delivered);
                if !out.is_empty() {
                    return (out, max_id.max(eff_cursor));
                }
            }
            let now = Instant::now();
            if now >= deadline {
                return (Vec::new(), eff_cursor);
            }
            let _ = tokio::time::timeout(deadline - now, self.notify.notified()).await;
        }
    }
}

// ---------------------------------------------------------------------------
// 出口意图（意图对账模式：hub 维护 last_emitted，tick 末尾对账差量派发）
// ---------------------------------------------------------------------------

pub(crate) struct Intent {
    /// 最近一次发给下游的 guard_authorize 值（按值去重，
    /// web_debug.py:900-906）。None=未知（启动 / bridge_hello 后）。
    pub(crate) last_authorize: Option<bool>,
    /// 手动命令流是否处于「垫片正在 10Hz 重发」状态（manual_zero 之后的
    /// 对账基准）。
    pub(crate) manual_stream: bool,
    /// 最近一次发出去的手动 (vx, wz)。
    pub(crate) last_manual: Option<(f64, f64)>,
    /// 最近一次发出去的 cruise_enable 值。
    pub(crate) last_cruise: Option<bool>,
    /// 上次 patrol_status 帧捎带时刻。
    pub(crate) last_patrol_frame_ms: u64,
    /// rid 序号源（p…/m… 前缀区分巡逻/手动目标）。
    pub(crate) rid_seq: u64,
}

pub(crate) static INTENT: OnceLock<Mutex<Intent>> = OnceLock::new();

pub(crate) fn intent_slot() -> &'static Mutex<Intent> {
    INTENT.get_or_init(|| {
        Mutex::new(Intent {
            last_authorize: None,
            manual_stream: false,
            last_manual: None,
            last_cruise: None,
            last_patrol_frame_ms: 0,
            rid_seq: 0,
        })
    })
}

/// 锁停事件后的立即撤回（对齐旧 patrol_downstream_lock_stop：
/// web_debug.py:935-947 第一动作撤下游鉴权）。置 last_authorize=Some(false)
/// 后，tick 对账在许可恢复前不会再把它顶回 True。
pub(crate) fn force_authorize_false() {
    let mut intent = intent_slot().lock().expect("intent poisoned");
    force_authorize_false_locked(&mut intent);
}

/// 持 intent 锁版本的撤回。std Mutex 非重入：nav_housekeeping 的 15s 在途
/// 超时分支与 nav_result 的 _fail 分支都在已持有 intent_slot 的上下文里
/// 撤回，若走自锁版本会重入 lock() 自死锁——tick 线程卡死导致三看护/
/// manual_zero 对账/巡逻推进/状态装配全停，guard_authorize(false) 与
/// nav_cancel 永不发出（评审 high-2）。
pub(crate) fn force_authorize_false_locked(intent: &mut Intent) {
    queue_slot().push(json!({ "c": "guard_authorize", "value": false }), true);
    intent.last_authorize = Some(false);
}

// ---------------------------------------------------------------------------
// 命令确认（cmd_ack）：ultrasonic_rearm / cruise_enable 需要垫片如实回报
// 发布成败（契约 commandMap 两行的「不假装已恢复」要求）。
// ---------------------------------------------------------------------------

pub(crate) static ACKS: OnceLock<Mutex<HashMap<u64, tokio::sync::oneshot::Sender<Value>>>> =
    OnceLock::new();

pub(crate) fn acks_slot() -> &'static Mutex<HashMap<u64, tokio::sync::oneshot::Sender<Value>>> {
    ACKS.get_or_init(|| Mutex::new(HashMap::new()))
}

/// 投递一条需要垫片确认的命令并等待 cmd_ack。超时/断连按失败处理，
/// 由调用方如实回显（不假装成功）。replayable 按契约 commandMap 的补投
/// 列：cruise_enable=是（垫片重连且 cursor 未达时补投）、
/// ultrasonic_rearm=否（单发边沿，重放会在无用户动作时清超声门锁）。
pub(crate) async fn push_and_wait_ack(
    body: Value,
    replayable: bool,
    timeout_ms: u64,
) -> Result<Value, String> {
    let id = queue_slot().push(body, replayable);
    let (tx, rx) = tokio::sync::oneshot::channel::<Value>();
    let registered = {
        let mut acks = acks_slot().lock().expect("acks poisoned");
        // 同 id 极不可能重复（单调分配），防御性覆盖旧发送端。
        acks.insert(id, tx).is_none()
    };
    let _ = registered;
    match tokio::time::timeout(Duration::from_millis(timeout_ms), rx).await {
        Ok(Ok(ack)) => Ok(ack),
        _ => {
            acks_slot().lock().expect("acks poisoned").remove(&id);
            Err(format!(
                "垫片未在 {}ms 内确认命令（断连或离线）",
                timeout_ms
            ))
        }
    }
}

// ---------------------------------------------------------------------------
