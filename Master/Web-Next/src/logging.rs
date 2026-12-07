//! Minimal, dependency-free structured logging for Web-Next.
//!
//! Chosen as scheme C: no new crate in `Cargo.toml`/`Cargo.lock` (keeps offline
//! and `aarch64-unknown-linux-musl` cross-compilation intact). Emits one line
//! `<ts> <LEVEL> [<module>] <message>` to stderr, filtered by `RUST_LOG`.
//!
//! 极简、零依赖的结构化日志（方案 C）：不向 `Cargo.toml`/`Cargo.lock` 新增
//! crate（守护离线与 `aarch64-unknown-linux-musl` 交叉编译）。向 stderr 输出
//! 单行 `<时间戳> <级别> [<模块>] <消息>`，按 `RUST_LOG` 过滤。

use std::sync::OnceLock;

/// Log severity, ordered from most to least severe.
/// 日志级别，按严重程度从高到低有序。
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Level {
    Error = 0,
    Warn = 1,
    Info = 2,
    Debug = 3,
}

static LEVEL: OnceLock<Level> = OnceLock::new();

/// Parse a `RUST_LOG` level (case-insensitive, trimmed); invalid defaults to Info.
/// 解析 `RUST_LOG` 级别（大小写不敏感、去空白）；非法值降级为 Info。
pub(crate) fn parse_level(s: &str) -> Level {
    match s.trim().to_ascii_lowercase().as_str() {
        "error" => Level::Error,
        "warn" => Level::Warn,
        "debug" => Level::Debug,
        "info" => Level::Info,
        _ => Level::Info,
    }
}

/// Initialize the global level from `RUST_LOG` (idempotent; defaults to Info).
/// 由 `RUST_LOG` 初始化全局级别（幂等；缺省 Info）。
pub fn init_from_env() {
    let level = std::env::var("RUST_LOG")
        .map(|v| parse_level(&v))
        .unwrap_or(Level::Info);
    let _ = LEVEL.set(level);
}

/// Whether a message at `level` should be emitted under the current threshold.
/// 在当前阈值下，`level` 级别的消息是否应输出。
pub fn enabled(level: Level) -> bool {
    level <= *LEVEL.get().unwrap_or(&Level::Info)
}

fn level_tag(level: Level) -> &'static str {
    match level {
        Level::Error => "ERROR",
        Level::Warn => "WARN",
        Level::Info => "INFO",
        Level::Debug => "DEBUG",
    }
}

/// Format and write one log line to stderr (never panics; write errors ignored).
/// 格式化并写出一行日志到 stderr（永不 panic；忽略写入错误）。
pub fn write(level: Level, module: &str, args: std::fmt::Arguments<'_>) {
    use std::io::Write as _;
    let (secs, millis) = match std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH) {
        Ok(d) => (d.as_secs(), d.subsec_millis()),
        Err(_) => (0, 0),
    };
    let mut err = std::io::stderr();
    let _ = writeln!(
        err,
        "{}.{:03} {} [{}] {}",
        secs,
        millis,
        level_tag(level),
        module,
        args
    );
}

#[macro_export]
macro_rules! log_error {
    ($($arg:tt)*) => {{
        if $crate::logging::enabled($crate::logging::Level::Error) {
            $crate::logging::write(
                $crate::logging::Level::Error,
                module_path!(),
                format_args!($($arg)*),
            );
        }
    }};
}

#[macro_export]
macro_rules! log_warn {
    ($($arg:tt)*) => {{
        if $crate::logging::enabled($crate::logging::Level::Warn) {
            $crate::logging::write(
                $crate::logging::Level::Warn,
                module_path!(),
                format_args!($($arg)*),
            );
        }
    }};
}

#[macro_export]
macro_rules! log_info {
    ($($arg:tt)*) => {{
        if $crate::logging::enabled($crate::logging::Level::Info) {
            $crate::logging::write(
                $crate::logging::Level::Info,
                module_path!(),
                format_args!($($arg)*),
            );
        }
    }};
}

#[macro_export]
macro_rules! log_debug {
    ($($arg:tt)*) => {{
        if $crate::logging::enabled($crate::logging::Level::Debug) {
            $crate::logging::write(
                $crate::logging::Level::Debug,
                module_path!(),
                format_args!($($arg)*),
            );
        }
    }};
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_level_defaults_and_cases() {
        assert_eq!(parse_level(""), Level::Info);
        assert_eq!(parse_level("  INFO "), Level::Info);
        assert_eq!(parse_level("error"), Level::Error);
        assert_eq!(parse_level("WARN"), Level::Warn);
        assert_eq!(parse_level("Debug"), Level::Debug);
        assert_eq!(parse_level("garbage"), Level::Info);
    }

    #[test]
    fn level_ordering() {
        assert!(Level::Error < Level::Warn);
        assert!(Level::Warn < Level::Info);
        assert!(Level::Info < Level::Debug);
    }
}
