//! ALSA 设备探测：读取 `/proc/asound/cards`、`/dev/snd/pcm*` 和 `/sys/class`。
//! ROS 状态装配负责定期采样，录音和播放通过这里定位设备。
//!
//! 板上事实（2026-11-22）：RK3588 有 4 张声卡——HDMI/DP 无外接喇叭、
//! es8388（card2：播放 pcmC2D0p = 车体喇叭，采集 pcmC2D0c = 板载麦克
//! 风）、USB 摄像头（card3：采集 pcmC3D0c）。没有独立的"矩阵麦克风"
//! 设备——若后续接入（如 ReSpeaker），新采集卡出现在 /proc/asound 里
//! 即可被 mic_usb 计入。
//!
//! 探测只读取文件系统，由调用方在阻塞线程中执行。

use std::path::Path;

const ALSA_CARDS: &str = "/proc/asound/cards";

/// 当前选定的录音采集设备（声卡号 + ALSA 设备串 + 简洁来源标签）。
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CaptureTarget {
    pub card: u32,
    pub alsa_dev: String,
    pub label: &'static str,
}

/// 外置/阵列麦在 `/proc/asound/cards` 中优先匹配的关键词（小写；排除普通摄像头）。
const PREFERRED_MIC_KEYWORDS: &[&str] = &[
    "timesintelli",
    "respeaker",
    "array",
    "xfm",
    "seeed",
    "mic",
    "uac",
    "headset",
    "usb audio",
    "usb-audio",
];

struct AlsaCard {
    index: u32,
    id: String,
    description: String,
}

/// es8388 声卡号（车体喇叭所在卡）；找不到返回 None，由调用方决定回退。
/// speaker.rs 靠它定位 aplay/amixer 的 `-c` 参数。
pub fn es8388_card() -> Option<u32> {
    es8388_index(&read_cards(ALSA_CARDS))
}

fn es8388_index(cards: &[AlsaCard]) -> Option<u32> {
    cards
        .iter()
        .find(|card| card.id.contains("es8388"))
        .map(|card| card.index)
}

fn read_cards(path: impl AsRef<Path>) -> Vec<AlsaCard> {
    let Ok(text) = std::fs::read_to_string(path) else {
        return Vec::new();
    };
    parse_cards(&text)
}

/// 声卡编号和 ID 位于首行，续行可能包含外置麦克风的完整设备描述。
fn parse_cards(text: &str) -> Vec<AlsaCard> {
    let mut cards: Vec<AlsaCard> = Vec::new();
    for line in text.lines() {
        let mut parts = line.split_whitespace();
        let Some(first) = parts.next() else { continue };
        if let Ok(index) = first.parse::<u32>() {
            let id = parts
                .next()
                .unwrap_or_default()
                .trim_matches(['[', ']'])
                .to_owned();
            cards.push(AlsaCard {
                index,
                id,
                description: line.to_ascii_lowercase(),
            });
        } else if let Some(last) = cards.last_mut() {
            last.description.push(' ');
            last.description.push_str(&line.to_ascii_lowercase());
        }
    }
    cards
}

/// 解析 `pcmC<card>D<dev>p|c` 设备名 → (声卡号, 设备号, 是否播放设备)。
/// controlC*/seq/timer 等非 pcm 节点返回 None。
fn classify_pcm_dev(name: &str) -> Option<(u32, u32, bool)> {
    let rest = name.strip_prefix("pcmC")?;
    let (card_s, tail) = rest.split_once('D')?;
    let card = card_s.parse::<u32>().ok()?;
    if let Some(dev_s) = tail.strip_suffix('p') {
        let dev = dev_s.parse::<u32>().ok()?;
        Some((card, dev, true))
    } else if let Some(dev_s) = tail.strip_suffix('c') {
        let dev = dev_s.parse::<u32>().ok()?;
        Some((card, dev, false))
    } else {
        None
    }
}

/// 解析 `pcmC<card>D<dev>p|c` 设备名 → (声卡号, 是否播放设备)。
#[cfg(test)]
fn classify_pcm(name: &str) -> Option<(u32, bool)> {
    classify_pcm_dev(name).map(|(card, _, playback)| (card, playback))
}

/// 判断指定声卡是否为外置 USB 麦克风/阵列麦（排除板载 es8388 与 USB 摄像头空音频节点）。
fn is_usb_mic_card(card: u32, es_card: Option<u32>, cards: &[AlsaCard], sys_class: &Path) -> bool {
    let sound_device =
        std::fs::canonicalize(sys_class.join(format!("sound/card{card}/device"))).ok();
    let camera_audio = sound_device
        .as_deref()
        .and_then(Path::parent)
        .is_some_and(|parent| {
            std::fs::read_dir(sys_class.join("video4linux")).is_ok_and(|entries| {
                entries.flatten().any(|entry| {
                    std::fs::canonicalize(entry.path().join("device"))
                        .ok()
                        .as_deref()
                        .and_then(Path::parent)
                        == Some(parent)
                })
            })
        });
    Some(card) != es_card
        && !camera_audio
        && cards.iter().any(|candidate| {
            candidate.index == card
                && !candidate.description.contains("webcam")
                && !candidate.description.contains("camera")
                && PREFERRED_MIC_KEYWORDS
                    .iter()
                    .any(|kw| candidate.description.contains(kw))
        })
}

/// 择优选择外置 USB 矩阵麦克风录音设备（排除板载 es8388 与无麦摄像头）。
fn select_capture_device(
    cards: &[AlsaCard],
    capture_pcms: &[(u32, u32)],
    es_card: Option<u32>,
) -> Option<CaptureTarget> {
    let mut pcms = capture_pcms.to_vec();
    pcms.sort_unstable();

    if let Some(&(card, dev)) = pcms
        .iter()
        .find(|&&(card, _)| is_usb_mic_card(card, es_card, cards, Path::new("/sys/class")))
    {
        return Some(CaptureTarget {
            card,
            alsa_dev: format!("plughw:{card},{dev}"),
            label: "USB 麦",
        });
    }

    None
}

/// 探测当前外置 USB 矩阵麦克风 ALSA 录音设备。
pub fn capture_device() -> Option<CaptureTarget> {
    let entries = std::fs::read_dir("/dev/snd").ok()?;
    let mut capture_pcms = Vec::new();
    for entry in entries.flatten() {
        let name = entry.file_name();
        if let Some((card, dev, false)) = classify_pcm_dev(&name.to_string_lossy()) {
            capture_pcms.push((card, dev));
        }
    }
    let cards = read_cards(ALSA_CARDS);
    select_capture_device(&cards, &capture_pcms, es8388_index(&cards))
}

#[derive(Clone, Copy)]
pub(crate) struct DevicePresence {
    pub(crate) speaker: bool,
    pub(crate) mic_board: bool,
    pub(crate) mic_usb: bool,
}

/// 喇叭挂 es8388，外置矩阵麦克风通过 `is_usb_mic_card` 排除 USB 摄像头。
pub(crate) fn probe_devices() -> Option<DevicePresence> {
    let cards = read_cards(ALSA_CARDS);
    let es = es8388_index(&cards);
    let (mut speaker, mut mic_board, mut mic_usb) = (false, false, false);
    let entries = std::fs::read_dir("/dev/snd").ok()?;
    for entry in entries.flatten() {
        let name = entry.file_name();
        let Some((card, _, playback)) = classify_pcm_dev(&name.to_string_lossy()) else {
            continue;
        };
        let is_es = es == Some(card);
        if playback {
            if is_es {
                speaker = true;
            }
        } else if is_es {
            mic_board = true;
        } else if is_usb_mic_card(card, es, &cards, Path::new("/sys/class")) {
            mic_usb = true;
        }
    }
    Some(DevicePresence {
        speaker,
        mic_board,
        mic_usb,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn card_of_finds_es8388_style_line() {
        // 模拟 /proc/asound/cards 的行格式（缩进 + [名字]），验证行解析
        let dir = std::env::temp_dir().join(format!("wbnext-audio-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let cards = dir.join("cards");
        std::fs::write(
            &cards,
            concat!(
                "  0 [rockchiphdmi0  ]: rockchip-hdmi0 - es8388 reference only\n",
                "                      HDMI driver continuation\n",
                "  2 [rockchipes8388  ]: rockchip_es8388 - rockchip,es8388\n",
                "  4 [device  ]: USB-Audio - External device\n",
                "                Timesintelli USB Audio Device\n",
            ),
        )
        .unwrap();
        let parsed = read_cards(&cards);
        let onboard = es8388_index(&parsed);
        assert_eq!(onboard, Some(2));
        assert_eq!(es8388_index(&read_cards(dir.join("missing-cards"))), None);
        assert!(parsed[0].description.ends_with("hdmi driver continuation"));
        assert!(
            parsed[2]
                .description
                .ends_with("timesintelli usb audio device")
        );
        assert!(is_usb_mic_card(4, onboard, &parsed, &dir));
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn classify_pcm_parses_alsa_device_names() {
        assert_eq!(classify_pcm("pcmC2D0p"), Some((2, true))); // es8388 播放=喇叭
        assert_eq!(classify_pcm("pcmC2D0c"), Some((2, false))); // es8388 采集=板载麦
        assert_eq!(classify_pcm("pcmC3D0c"), Some((3, false))); // 摄像头 USB 麦
        assert_eq!(classify_pcm("pcmC0D0p"), Some((0, true))); // HDMI（不算喇叭）
        assert_eq!(classify_pcm("controlC2"), None);
        assert_eq!(classify_pcm("seq"), None);
        assert_eq!(classify_pcm("timer"), None);
    }

    #[test]
    fn classify_pcm_dev_parses_multi_devices() {
        assert_eq!(classify_pcm_dev("pcmC3D12c"), Some((3, 12, false)));
        assert_eq!(classify_pcm_dev("pcmC2D0p"), Some((2, 0, true)));
        assert_eq!(classify_pcm_dev("pcmC2D0x"), None);
        assert_eq!(classify_pcm_dev("controlC3"), None);
    }

    #[test]
    fn select_capture_device_priority_order() {
        let cards = parse_cards(concat!(
            "2 [rockchipes8388 ]: rockchip_es8388 - rockchip,es8388\n",
            "3 [webcam ]: usb-audio - hd 720p webcam\n",
            "4 [device ]: usb-audio - usb audio device timesintelli usb audio device\n",
        ));
        // Timesintelli 矩阵麦 + Webcam + es8388 -> 选中 Timesintelli (card 4)
        assert_eq!(
            select_capture_device(&cards, &[(2, 0), (3, 0), (4, 0)], Some(2)),
            Some(CaptureTarget {
                card: 4,
                alsa_dev: "plughw:4,0".into(),
                label: "USB 麦"
            })
        );
        // 拔掉矩阵麦后（仅剩 Webcam + 板载 es8388）-> 视为无可用矩阵麦克风 (None)
        assert_eq!(
            select_capture_device(&cards, &[(2, 0), (3, 0)], Some(2)),
            None
        );
        assert_eq!(select_capture_device(&cards, &[(3, 0)], Some(2)), None);
        assert_eq!(select_capture_device(&cards, &[(2, 0)], Some(2)), None);
        assert_eq!(select_capture_device(&cards, &[], Some(2)), None);
        assert!(is_usb_mic_card(4, Some(2), &cards, Path::new("/sys/class")));
        assert!(!is_usb_mic_card(
            3,
            Some(2),
            &cards,
            Path::new("/sys/class")
        ));
        assert!(!is_usb_mic_card(
            2,
            Some(2),
            &cards,
            Path::new("/sys/class")
        ));
    }

    #[test]
    fn usb_camera_audio_is_not_a_matrix_microphone() {
        use std::os::unix::fs::symlink;
        let root = std::env::temp_dir().join(format!("wbnext-camera-audio-{}", std::process::id()));
        let sound = root.join("class/sound/card3");
        let video = root.join("class/video4linux/video0");
        let usb = root.join("devices/usb/5-1");
        std::fs::create_dir_all(&sound).unwrap();
        std::fs::create_dir_all(&video).unwrap();
        std::fs::create_dir_all(usb.join("5-1:1.2")).unwrap();
        std::fs::create_dir_all(usb.join("5-1:1.0")).unwrap();
        symlink(usb.join("5-1:1.2"), sound.join("device")).unwrap();
        symlink(usb.join("5-1:1.0"), video.join("device")).unwrap();
        let cards = parse_cards("3 [DH1080P]: USB-Audio - DH-1080P");
        assert!(!is_usb_mic_card(3, None, &cards, &root.join("class")));
        std::fs::remove_file(video.join("device")).unwrap();
        assert!(is_usb_mic_card(3, None, &cards, &root.join("class")));
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn probe_requires_a_readable_sound_device_directory() {
        assert_eq!(
            probe_devices().is_some(),
            std::fs::read_dir("/dev/snd").is_ok()
        );
    }
}
