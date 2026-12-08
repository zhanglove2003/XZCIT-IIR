use std::path::Path;
use std::path::PathBuf;
use std::time::Duration;

static OPERATION_LOCK: tokio::sync::Mutex<()> = tokio::sync::Mutex::const_new(());

pub async fn operation_lock() -> tokio::sync::MutexGuard<'static, ()> {
    OPERATION_LOCK.lock().await
}

async fn run_control(script: &Path, action: &str) -> Result<String, String> {
    let mut command = tokio::process::Command::new("bash");
    command.arg(script).arg(action).kill_on_drop(true);
    let output = tokio::time::timeout(Duration::from_secs(100), command.output())
        .await
        .map_err(|_| "地图录入操作超时，请刷新状态".to_string())?
        .map_err(|error| format!("无法运行地图录入服务：{error}"))?;
    if output.status.success() {
        Ok(String::from_utf8_lossy(&output.stdout).trim().to_string())
    } else {
        let detail = String::from_utf8_lossy(&output.stderr);
        Err(format!("地图录入操作失败：{}", detail.trim()))
    }
}

fn script() -> Result<PathBuf, String> {
    std::env::var_os("IIR_DEPLOY_DIR")
        .map(|path| PathBuf::from(path).join("mapping-control.sh"))
        .ok_or_else(|| "未配置地图录入服务路径".to_string())
}

pub async fn control(action: &str) -> Result<String, String> {
    run_control(&script()?, action).await
}

pub async fn navigation_blocked() -> Result<bool, String> {
    match control("status").await?.as_str() {
        "idle" | "failed" => Ok(false),
        "recording" | "busy" => Ok(true),
        other => Err(format!("未知地图录入状态：{other}")),
    }
}

pub async fn navigation_error() -> Option<String> {
    match navigation_blocked().await {
        Ok(false) => None,
        Ok(true) => Some("地图录入期间不能启动导航或巡航".into()),
        Err(error) => Some(error),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::fs::PermissionsExt;

    #[tokio::test]
    async fn mapping_control_returns_result_and_reports_save_failure() {
        let dir = std::env::temp_dir().join(format!("iir-map-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let script = dir.join("mapping-control.sh");
        std::fs::write(&script, "#!/bin/sh\nif [ \"$1\" = stop ]; then echo save-failed >&2; exit 1; fi\necho recording\n").unwrap();
        std::fs::set_permissions(&script, std::fs::Permissions::from_mode(0o700)).unwrap();
        assert_eq!(run_control(&script, "start").await.unwrap(), "recording");
        assert!(
            run_control(&script, "stop")
                .await
                .unwrap_err()
                .contains("save-failed")
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
