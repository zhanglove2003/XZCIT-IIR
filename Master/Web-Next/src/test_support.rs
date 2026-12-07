//! Test-only cross-module helpers.
//! 仅测试使用的跨模块共享辅助。

use std::sync::{Mutex, MutexGuard};

/// Process-wide serialization gate for tests that touch global singletons
/// (`safety::HUB`, `ros::RAW/QUEUE/INTENT/ACKS` and other `OnceLock` state).
/// The default parallel harness runs tests from different modules
/// concurrently; sharing one gate makes those global-state tests mutually
/// exclusive, removing cross-module state races and the cascading
/// `PoisonError` they cause.
/// 触碰全局单例（`safety::HUB`、`ros::RAW/QUEUE/INTENT/ACKS` 等 `OnceLock`
/// 状态）的测试统一经过此串行门闩。默认并行测试框架会并发运行不同模块的
/// 用例，共享同一门闩即可让这些全局态测试互斥，消除跨模块状态竞争及由其
/// 引发的连锁 `PoisonError`。
pub(crate) static GLOBAL_TEST_LOCK: Mutex<()> = Mutex::new(());

/// Acquire the global test lock, tolerating poison from a prior panicking test.
/// 获取全局测试锁；容忍先前 panic 的用例造成的锁中毒。
pub(crate) fn lock_globals() -> MutexGuard<'static, ()> {
    GLOBAL_TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner())
}
