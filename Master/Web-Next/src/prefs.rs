//! Robot preference single-source-of-truth (SSOT).
//!
//! Persists operator preferences to one JSON file with atomic writes, exposes a
//! process-wide store, and provides pure helpers consumed by the control and
//! camera paths. Loading never panics: missing or invalid files fall back to the
//! built-in defaults and are logged as warnings.
//!
//! 机器人偏好单一真源（SSOT）。以原子写入把操作员偏好持久化到单个 JSON 文件，
//! 暴露进程级存储，并提供控制与相机链路使用的纯函数。加载永不 panic：文件缺失
//! 或非法时回退内置默认值并记录告警。

use std::path::{Path, PathBuf};
use std::sync::{OnceLock, RwLock};

use serde::{Deserialize, Serialize};

/// Default camera rotation in degrees (corrects the inverted camera mounting).
/// 相机默认旋转角度（纠正倒装相机安装）。
pub const DEFAULT_ROTATION_DEG: u16 = 180;
/// Default externally-facing Caddy web port; Web-Next itself listens on 8088.
/// 默认 Caddy 对外服务端口；Web-Next 自身固定监听 8088。
pub const DEFAULT_WEB_PORT: u16 = 8443;
pub(crate) const MIN_WEB_PORT: u16 = 1024;
pub(crate) const INVALID_WEB_PORT: &str = "invalid_web_port";
/// Default preference file path, overridable via `IIR_PREFS_FILE`.
/// 默认偏好文件路径，可用 `IIR_PREFS_FILE` 覆盖。
const DEFAULT_PREFS_FILE: &str = "/opt/iir/shared/state/robot_prefs.json";

/// Persisted robot preferences. Field names align with the JSON on disk.
/// 持久化的机器人偏好，字段名与磁盘 JSON 一致。
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Prefs {
    pub manual_steer_invert: bool,
    pub camera_rotation_deg: u16,
    pub rtsp_publish_url: String,
    pub web_port: u16,
    pub force_https: bool,
}

impl Default for Prefs {
    fn default() -> Self {
        Prefs {
            manual_steer_invert: false,
            camera_rotation_deg: DEFAULT_ROTATION_DEG,
            rtsp_publish_url: String::new(),
            web_port: DEFAULT_WEB_PORT,
            force_https: true,
        }
    }
}

/// Partial update; missing fields are left unchanged.
/// 部分更新；缺省字段保持不变。
#[derive(Deserialize)]
pub struct PrefsPatch {
    pub manual_steer_invert: Option<bool>,
    pub camera_rotation_deg: Option<u16>,
    pub rtsp_publish_url: Option<String>,
    pub web_port: Option<u16>,
    pub force_https: Option<bool>,
}

/// In-memory snapshot backed by an atomic on-disk file.
/// 由原子落盘文件支撑的内存快照。
pub struct PrefsStore {
    path: PathBuf,
    prefs: RwLock<Prefs>,
}

impl PrefsStore {
    /// Load from `path` or fall back to defaults; never panics.
    /// 从 `path` 加载或回退默认值；永不 panic。
    pub fn new(path: PathBuf) -> Self {
        let prefs = Self::load_or_default(&path);
        PrefsStore {
            path,
            prefs: RwLock::new(prefs),
        }
    }

    fn load_or_default(path: &Path) -> Prefs {
        match std::fs::read_to_string(path) {
            Ok(text) => match serde_json::from_str::<Prefs>(&text) {
                Ok(prefs) if validate(&prefs).is_ok() => prefs,
                Ok(_) => {
                    crate::log_warn!("robot_prefs 字段非法，回退默认值：{}", path.display());
                    Prefs::default()
                }
                Err(e) => {
                    crate::log_warn!("robot_prefs 解析失败，回退默认值：{} ({e})", path.display());
                    Prefs::default()
                }
            },
            Err(_) => Prefs::default(),
        }
    }

    /// Return a clone of the current preferences (never fails).
    /// 返回当前偏好的克隆（永不失败）。
    pub fn snapshot(&self) -> Prefs {
        self.prefs.read().expect("prefs lock poisoned").clone()
    }

    /// Apply a validated patch atomically; on any error nothing changes on disk
    /// or in memory.
    /// 原子应用校验后的补丁；任何错误时磁盘与内存均不变。
    pub fn update(&self, patch: PrefsPatch) -> Result<Prefs, String> {
        let mut guard = self
            .prefs
            .write()
            .map_err(|_| "prefs_poisoned".to_string())?;
        let mut next = guard.clone();
        if let Some(v) = patch.manual_steer_invert {
            next.manual_steer_invert = v;
        }
        if let Some(v) = patch.camera_rotation_deg {
            next.camera_rotation_deg = v;
        }
        if let Some(v) = patch.rtsp_publish_url {
            next.rtsp_publish_url = v;
        }
        if let Some(v) = patch.web_port {
            next.web_port = v;
        }
        if let Some(v) = patch.force_https {
            next.force_https = v;
        }
        validate(&next)?;
        let json =
            serde_json::to_string_pretty(&next).map_err(|_| "serialize_failed".to_string())?;
        write_atomic(&self.path, &json)?;
        *guard = next.clone();
        Ok(next)
    }
}

/// Access the process-wide preference store, lazily initialized once.
/// 访问进程级偏好存储，惰性初始化一次。
pub fn global() -> &'static PrefsStore {
    static STORE: OnceLock<PrefsStore> = OnceLock::new();
    STORE.get_or_init(|| {
        let path = std::env::var("IIR_PREFS_FILE")
            .ok()
            .filter(|v| !v.is_empty())
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from(DEFAULT_PREFS_FILE));
        PrefsStore::new(path)
    })
}

/// Pure steering mirror: negate `wz` when `invert` is true.
/// 纯转向镜像：`invert` 为真时对 `wz` 取反。
pub fn steer_wz(wz: f64, invert: bool) -> f64 {
    if invert { -wz } else { wz }
}

/// Validate all preference fields, returning a stable error code on failure.
/// 校验全部偏好字段，失败时返回稳定的错误码。
fn validate(prefs: &Prefs) -> Result<(), String> {
    if !matches!(prefs.camera_rotation_deg, 0 | 90 | 180 | 270) {
        return Err("invalid_rotation".to_string());
    }
    validate_web_port(prefs.web_port).map_err(str::to_owned)?;
    let url = &prefs.rtsp_publish_url;
    if !url.is_empty() && !url.starts_with("rtsp://") && !url.starts_with("rtsps://") {
        return Err("invalid_rtsp_url".to_string());
    }
    Ok(())
}

/// Validate the externally-facing Caddy port.
/// 校验 Caddy 对外端口。
pub(crate) fn validate_web_port(port: u16) -> Result<(), &'static str> {
    if port < MIN_WEB_PORT {
        return Err(INVALID_WEB_PORT);
    }
    Ok(())
}

/// Write `contents` to a sibling temp file then rename for atomicity.
/// 先写同目录临时文件再 rename，保证原子性。
fn write_atomic(path: &Path, contents: &str) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent).map_err(|_| "write_failed".to_string())?;
        }
    }
    let tmp = path.with_extension("tmp");
    {
        use std::io::Write;
        let mut file = std::fs::File::create(&tmp).map_err(|_| "write_failed".to_string())?;
        file.write_all(contents.as_bytes())
            .map_err(|_| "write_failed".to_string())?;
        file.sync_all().map_err(|_| "write_failed".to_string())?;
    }
    std::fs::rename(&tmp, path).map_err(|_| "write_failed".to_string())?;
    Ok(())
}
/// Test-only: replace the in-memory snapshot without touching disk.
/// 仅测试：直接替换内存快照（不写盘），便于验证依赖偏好的行为分支。
#[cfg(test)]
impl PrefsStore {
    pub(crate) fn set_in_memory_for_test(&self, prefs: Prefs) {
        *self.prefs.write().unwrap_or_else(|e| e.into_inner()) = prefs;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU64, Ordering};

    /// Build a unique temp file path per call so parallel tests never collide.
    /// 每次调用生成唯一临时文件路径，避免并行测试相互干扰。
    fn unique_tmp(tag: &str) -> PathBuf {
        static SEQ: AtomicU64 = AtomicU64::new(0);
        let seq = SEQ.fetch_add(1, Ordering::Relaxed);
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        std::env::temp_dir().join(format!(
            "iir_prefs_{}_{}_{}_{}.json",
            tag,
            std::process::id(),
            nanos,
            seq
        ))
    }

    fn patch(
        manual_steer_invert: Option<bool>,
        camera_rotation_deg: Option<u16>,
        rtsp_publish_url: Option<&str>,
        web_port: Option<u16>,
        force_https: Option<bool>,
    ) -> PrefsPatch {
        PrefsPatch {
            manual_steer_invert,
            camera_rotation_deg,
            rtsp_publish_url: rtsp_publish_url.map(str::to_string),
            web_port,
            force_https,
        }
    }

    #[test]
    fn default_values_match_contract() {
        let p = Prefs::default();
        assert!(!p.manual_steer_invert);
        assert_eq!(p.camera_rotation_deg, DEFAULT_ROTATION_DEG);
        assert_eq!(p.camera_rotation_deg, 180);
        assert!(p.rtsp_publish_url.is_empty());
        assert_eq!(p.web_port, DEFAULT_WEB_PORT);
        assert_eq!(p.web_port, 8443);
        assert!(p.force_https);
    }

    #[test]
    fn steer_wz_only_negates_when_inverted() {
        assert_eq!(steer_wz(0.7, false), 0.7);
        assert_eq!(steer_wz(0.7, true), -0.7);
        assert_eq!(steer_wz(-0.4, false), -0.4);
        assert_eq!(steer_wz(-0.4, true), 0.4);
        assert_eq!(steer_wz(0.0, false), 0.0);
        assert_eq!(steer_wz(0.0, true), 0.0);
        assert!(steer_wz(f64::NAN, true).is_nan());
    }

    #[test]
    fn update_persists_atomically_and_reloads() {
        let path = unique_tmp("persist");
        let store = PrefsStore::new(path.clone());
        // Missing file falls back to defaults.
        assert_eq!(store.snapshot(), Prefs::default());

        let updated = store
            .update(patch(
                Some(true),
                Some(90),
                Some("rtsp://10.0.0.5:8554/cam"),
                Some(9000),
                Some(false),
            ))
            .expect("valid update accepted");
        assert!(updated.manual_steer_invert);
        assert_eq!(updated.camera_rotation_deg, 90);
        assert_eq!(updated.web_port, 9000);
        assert!(!updated.force_https);
        assert_eq!(store.snapshot(), updated);

        // Disk holds the same valid JSON and no temp file is left behind.
        let text = std::fs::read_to_string(&path).expect("file written");
        let on_disk: Prefs = serde_json::from_str(&text).expect("valid json on disk");
        assert_eq!(on_disk, updated);
        assert!(
            !path.with_extension("tmp").exists(),
            "temp file renamed away"
        );

        // A fresh store reloads the persisted value.
        let reloaded = PrefsStore::new(path.clone());
        assert_eq!(reloaded.snapshot(), updated);

        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn partial_patch_leaves_other_fields_unchanged() {
        let path = unique_tmp("partial");
        let store = PrefsStore::new(path.clone());
        store
            .update(patch(Some(true), None, None, None, None))
            .expect("valid partial update");
        let s = store.snapshot();
        assert!(s.manual_steer_invert);
        assert_eq!(s.camera_rotation_deg, DEFAULT_ROTATION_DEG);
        assert_eq!(s.web_port, DEFAULT_WEB_PORT);
        assert!(s.force_https);
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn invalid_rotation_rejected_without_mutation() {
        let path = unique_tmp("badrot");
        let store = PrefsStore::new(path.clone());
        store
            .update(patch(Some(true), Some(90), None, Some(9000), None))
            .expect("seed valid state");
        let before = store.snapshot();

        let err = store
            .update(patch(None, Some(45), None, None, None))
            .expect_err("rotation 45 rejected");
        assert_eq!(err, "invalid_rotation");
        assert_eq!(store.snapshot(), before, "in-memory unchanged");
        let on_disk: Prefs =
            serde_json::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap();
        assert_eq!(on_disk, before, "disk unchanged");
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn invalid_port_and_url_rejected_but_boundaries_accepted() {
        let path = unique_tmp("badfields");
        let store = PrefsStore::new(path.clone());
        assert_eq!(
            store
                .update(patch(None, None, None, Some(80), None))
                .unwrap_err(),
            "invalid_web_port"
        );
        assert_eq!(
            store
                .update(patch(None, None, None, Some(1023), None))
                .unwrap_err(),
            "invalid_web_port"
        );
        assert_eq!(
            store
                .update(patch(None, None, Some("http://x"), None, None))
                .unwrap_err(),
            "invalid_rtsp_url"
        );
        // Boundaries and accepted URL schemes pass through.
        store
            .update(patch(None, None, None, Some(1024), None))
            .unwrap();
        store
            .update(patch(None, None, None, Some(65535), None))
            .unwrap();
        store
            .update(patch(None, None, Some("rtsp://a"), None, None))
            .unwrap();
        store
            .update(patch(None, None, Some("rtsps://b"), None, None))
            .unwrap();
        store
            .update(patch(None, None, Some(""), None, None))
            .unwrap();
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn load_invalid_json_falls_back_to_defaults() {
        let path = unique_tmp("badjson");
        std::fs::write(&path, b"{not valid json").unwrap();
        let store = PrefsStore::new(path.clone());
        assert_eq!(store.snapshot(), Prefs::default());
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn load_out_of_range_field_falls_back_to_defaults() {
        let path = unique_tmp("badfield");
        std::fs::write(
            &path,
            br#"{"manual_steer_invert":true,"camera_rotation_deg":45,"rtsp_publish_url":"","web_port":8443,"force_https":true}"#,
        )
        .unwrap();
        let store = PrefsStore::new(path.clone());
        assert_eq!(store.snapshot(), Prefs::default());
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn load_valid_file_is_used() {
        let path = unique_tmp("valid");
        std::fs::write(
            &path,
            br#"{"manual_steer_invert":true,"camera_rotation_deg":90,"rtsp_publish_url":"rtsp://h:8554/c","web_port":9443,"force_https":false}"#,
        )
        .unwrap();
        let s = PrefsStore::new(path.clone()).snapshot();
        assert!(s.manual_steer_invert);
        assert_eq!(s.camera_rotation_deg, 90);
        assert_eq!(s.rtsp_publish_url, "rtsp://h:8554/c");
        assert_eq!(s.web_port, 9443);
        assert!(!s.force_https);
        let _ = std::fs::remove_file(&path);
    }

    #[test]
    fn update_creates_missing_parent_dirs() {
        let base = unique_tmp("nested");
        let path = base.join("a/b/prefs.json");
        let store = PrefsStore::new(path.clone());
        store
            .update(patch(None, Some(180), None, None, None))
            .unwrap();
        assert!(path.exists(), "prefs file created under new dirs");
        let _ = std::fs::remove_dir_all(&base);
    }
}
