//! 车体喇叭：测试提示音 + 音量调节。
//!
//! 板上事实（2026-11-22）：喇叭挂 es8388 编解码器（card2，`pcmC2D0p`），
//! 系统里没装 PulseAudio/PipeWire，所以走 **raw ALSA**：`aplay` 播放 +
//! `amixer` 调 `PCM` 混音控件的音量（0–192，线性）。
//!
//! 不依赖 wav 文件：测试音是现场生成的 48 kHz/16 bit 单声道正弦，
//! 写进临时文件再交给 aplay（`aplay` 不接受 stdin 的 WAV 头）。三声
//! 用同一次播放（音频里自带静音间隔），避免连起三个进程把 CPU 打满。
//!
//! 安全边界：所有外部命令带超时，失败原样回传错误字符串，不 panic；
//! 阻塞调用只在 spawn_blocking 里跑，不占 tokio worker。

use std::path::PathBuf;
use std::sync::{Mutex, OnceLock};
use std::time::Duration;

use serde_json::{Value, json};

use crate::wav;

/// 提示音参数：3 声 880 Hz / 120 ms，间隔 90 ms（总时长 ~0.54 s）。
const TONE_HZ: f64 = 880.0;
const TONE_MS: u32 = 120;
const TONE_COUNT: u32 = 3;
const GAP_MS: u32 = 90;
const RATE: u32 = 48_000;

/// 外部命令超时：播放 ~0.6 s，留足余量；amixer 远快于此。
const CMD_TIMEOUT: Duration = Duration::from_secs(8);

/// es8388 声卡号（`/proc/asound/cards` 里带 es8388 的那张）；找不到退回
/// card 2（板上实测编号，见 audio.rs 顶部注释）。
fn card() -> u32 {
    super::audio::es8388_card().unwrap_or(2)
}

/// 生成一次测试音 wav（三声，同一次播放），返回临时文件路径。
fn write_test_tone() -> std::io::Result<PathBuf> {
    let rate = RATE as usize;
    let tone_n = rate * TONE_MS as usize / 1000;
    let gap_n = rate * GAP_MS as usize / 1000;
    let fade = rate / 100; // 10 ms 淡入淡出，避免爆音
    let frame_bytes = usize::from(wav::BYTES_PER_FRAME);
    let audio_frames = tone_n * TONE_COUNT as usize + gap_n * (TONE_COUNT - 1) as usize;
    let mut pcm = Vec::with_capacity(audio_frames * frame_bytes);
    for k in 0..TONE_COUNT {
        for i in 0..tone_n {
            let mut a = 1.0f64;
            if i < fade {
                a = i as f64 / fade as f64;
            } else if i + fade > tone_n {
                a = (tone_n - i) as f64 / fade as f64;
            }
            let s = 12_000.0 * a * (std::f64::consts::TAU * TONE_HZ * i as f64 / rate as f64).sin();
            pcm.extend_from_slice(&(s as i16).to_le_bytes());
        }
        if k + 1 < TONE_COUNT {
            pcm.resize(pcm.len() + gap_n * frame_bytes, 0);
        }
    }

    let path = std::env::temp_dir().join(format!("wbnext-speaker-{}.wav", std::process::id()));
    wav::write_pcm16_mono(std::fs::File::create(&path)?, &pcm, RATE)?;
    Ok(path)
}

/// 跑一条外部命令；超时/启动失败都折算成 Err(消息)。
fn run(cmd: &str, args: &[String]) -> Result<String, String> {
    let mut child = std::process::Command::new(cmd)
        .args(args)
        .stdout(std::process::Stdio::piped())
        .stderr(std::process::Stdio::piped())
        .spawn()
        .map_err(|e| format!("无法启动 {cmd}：{e}"))?;
    let deadline = std::time::Instant::now() + CMD_TIMEOUT;
    loop {
        match child.try_wait() {
            Ok(Some(st)) => {
                let out = child.wait_with_output().map_err(|e| e.to_string())?;
                let text = String::from_utf8_lossy(&out.stderr).trim().to_string();
                return if st.success() {
                    Ok(text)
                } else {
                    Err(if text.is_empty() {
                        format!("{cmd} 退出码 {:?}", st.code())
                    } else {
                        text
                    })
                };
            }
            Ok(None) if std::time::Instant::now() < deadline => {
                std::thread::sleep(Duration::from_millis(20));
            }
            Ok(None) => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(format!("{cmd} 超时（{}s）", CMD_TIMEOUT.as_secs()));
            }
            Err(e) => return Err(format!("{cmd} 运行失败：{e}")),
        }
    }
}

/// Sink used when IIR_AUDIO_SINK is unset. The old `iir_aec_sink` virtual sink is
/// gone: echo cancellation happens inside the microphone module, so announcements
/// go straight to the ES8388 codec, whose audible output is the headphone port.
/// 未设置 IIR_AUDIO_SINK 时的默认播放端。旧的 iir_aec_sink 虚拟 sink 已取消：
/// 回声消除在麦克风模块内完成，播报直接走 ES8388 编解码器，其可出声通路是耳机口。
const DEFAULT_PULSE_SINK: &str = "alsa_output.platform-es8388-sound.stereo-fallback";

/// Choose playback CLI and args: PulseAudio sink in WP5 mode, raw ALSA otherwise.
/// 根据是否处于 WP5/PulseAudio 环境选择播放命令（WP5 走 paplay 混音至配置的 sink，避免与对讲争抢声卡）。
fn playback_command(
    use_pulse: bool,
    sink_override: Option<&str>,
    alsa_card: u32,
    wav_path: &str,
) -> (&'static str, Vec<String>, String) {
    if use_pulse {
        let sink = sink_override
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .unwrap_or(DEFAULT_PULSE_SINK);
        return (
            "paplay",
            vec!["--device".into(), sink.to_string(), wav_path.to_string()],
            format!("pulse:{sink}"),
        );
    }
    let dev = format!("plughw:{alsa_card},0");
    (
        "aplay",
        vec!["-q".into(), "-D".into(), dev.clone(), wav_path.to_string()],
        dev,
    )
}

/// 播放三声测试音。阻塞 ~0.6 s，调用方放进 spawn_blocking。
pub fn play_test_tone() -> Result<Value, String> {
    let path = write_test_tone().map_err(|e| format!("生成测试音失败：{e}"))?;
    let pulse_env = std::env::var("PULSE_SERVER")
        .ok()
        .is_some_and(|v| !v.trim().is_empty());
    let sink_env = std::env::var("IIR_AUDIO_SINK").ok();
    let use_pulse = crate::interaction::enabled() || pulse_env;
    let wav_str = path.display().to_string();
    let (cmd, args, dev) = playback_command(use_pulse, sink_env.as_deref(), card(), &wav_str);
    let res = run(cmd, &args);
    let _ = std::fs::remove_file(&path);
    res.map(|_| json!({ "device": dev, "tones": TONE_COUNT }))
}

/// 跑 amixer 取 stdout（`sget` 的正文在 stdout，run() 只回 stderr）。
fn amixer_stdout(args: &[&str]) -> Result<String, String> {
    let mut full_args = vec!["-c".to_string(), card().to_string()];
    full_args.extend(args.iter().map(|s| s.to_string()));
    let out = std::process::Command::new("amixer")
        .args(&full_args)
        .output()
        .map_err(|e| format!("无法启动 amixer：{e}"))?;
    let err = String::from_utf8_lossy(&out.stderr).trim().to_string();
    if !out.status.success() {
        return Err(if err.is_empty() {
            "amixer 执行失败".into()
        } else {
            err
        });
    }
    Ok(String::from_utf8_lossy(&out.stdout).to_string())
}

/// 当前音量百分比（0–100）：读 `amixer sget PCM` 的 `[NN%]`。
pub fn volume_percent() -> Result<u32, String> {
    let text = amixer_stdout(&["sget", "PCM"])?;
    parse_percent(&text).ok_or_else(|| "无法解析音量".to_string())
}

/// 从 `amixer` 输出里抽第一个 `[NN%]`。
fn parse_percent(text: &str) -> Option<u32> {
    let start = text.find('[')?;
    let rest = &text[start + 1..];
    let end = rest.find('%')?;
    rest[..end].trim().parse().ok()
}

/// 音量缓存的进程级单例槽（读/写共用，别各开一个 static）。
fn volume_slot() -> &'static Mutex<Option<u32>> {
    static V: OnceLock<Mutex<Option<u32>>> = OnceLock::new();
    V.get_or_init(|| Mutex::new(None))
}

/// 当前音量（0–100）。首个请求时从 amixer 读真值并缓存，之后由
/// `set_volume` 维护——5 s 一次的状态探测因此只 fork 一次进程，不持续
/// 吃 CPU。读不到（本机没有 amixer）就回 None，让 UI 显示「—」。
pub fn cached_volume() -> Option<u32> {
    let m = volume_slot();
    if let Ok(g) = m.lock() {
        if let Some(v) = *g {
            return Some(v);
        }
    }
    let v = volume_percent().ok()?;
    remember_volume(v);
    Some(v)
}

/// 记下刚设置成功的音量。
fn remember_volume(v: u32) {
    let m = volume_slot();
    if let Ok(mut g) = m.lock() {
        *g = Some(v);
    }
}

/// 设置音量：把百分比换成 amixer 的原始刻度（0–192）。
pub fn set_volume(pct: u32) -> Result<u32, String> {
    let pct = pct.min(100);
    run(
        "amixer",
        &[
            "-c".into(),
            card().to_string(),
            "sset".into(),
            "PCM".into(),
            format!("{pct}%"),
        ],
    )?;
    // 回读实际值：amixer 会把百分比取整到原始刻度，回读保证滑块显示的是真值
    let applied = volume_percent().unwrap_or(pct);
    remember_volume(applied);
    Ok(applied)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_percent_reads_alsa_brackets() {
        let s = "Simple mixer control 'PCM',0\n  Front Left: 134 [70%] [-29.00dB]\n  Front Right: 134 [70%] [-29.00dB]";
        assert_eq!(parse_percent(s), Some(70));
        assert_eq!(parse_percent("no brackets"), None);
        assert_eq!(parse_percent("[100%] [0.00dB]"), Some(100));
    }

    #[test]
    fn test_tone_is_valid_wav() {
        let p = write_test_tone().unwrap();
        let bytes = std::fs::read(&p).unwrap();
        std::fs::remove_file(&p).ok();
        assert_eq!(&bytes[0..4], b"RIFF");
        assert_eq!(&bytes[8..12], b"WAVE");
        assert_eq!(
            u32::from_le_bytes(bytes[24..28].try_into().unwrap()),
            48_000
        );
        assert_eq!(&bytes[36..40], b"data");

        let tone_bytes = 5_760 * 2;
        let gap_bytes = 4_320 * 2;
        let data_len = 3 * tone_bytes + 2 * gap_bytes;
        assert_eq!(
            u32::from_le_bytes(bytes[40..44].try_into().unwrap()),
            data_len as u32
        );
        let pcm = &bytes[44..];
        assert_eq!(pcm.len(), data_len);
        let tone = &pcm[..tone_bytes];
        assert_eq!(&tone[..2], &[0, 0]);
        assert!(tone.iter().any(|&byte| byte != 0));
        for section in pcm[tone_bytes..].chunks_exact(gap_bytes + tone_bytes) {
            let (gap, repeated_tone) = section.split_at(gap_bytes);
            assert!(gap.iter().all(|&byte| byte == 0));
            assert_eq!(repeated_tone, tone);
        }
    }

    #[test]
    fn playback_command_uses_the_configured_sink_in_wp5() {
        let (cmd, args, dev) = playback_command(true, None, 2, "/tmp/test.wav");
        assert_eq!(cmd, "paplay");
        assert_eq!(args, vec!["--device", DEFAULT_PULSE_SINK, "/tmp/test.wav"]);
        assert_eq!(dev, format!("pulse:{DEFAULT_PULSE_SINK}"));

        let (cmd2, args2, dev2) = playback_command(true, Some("custom_sink"), 2, "/tmp/test.wav");
        assert_eq!(cmd2, "paplay");
        assert_eq!(args2, vec!["--device", "custom_sink", "/tmp/test.wav"]);
        assert_eq!(dev2, "pulse:custom_sink");

        let (cmd3, args3, dev3) = playback_command(false, None, 2, "/tmp/test.wav");
        assert_eq!(cmd3, "aplay");
        assert_eq!(args3, vec!["-q", "-D", "plughw:2,0", "/tmp/test.wav"]);
        assert_eq!(dev3, "plughw:2,0");
    }
}
