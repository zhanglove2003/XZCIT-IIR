#!/usr/bin/env bash
set -u

AUDIO_DIR="${HOME}/.local/share/iir"
SINK="${IIR_AUDIO_SINK:-alsa_output.platform-es8388-sound.stereo-fallback}"

# 确保 ES8388 声卡未静音（避免部分板子出厂默认 Output 1/2=0% 或 Speaker=off）
if command -v amixer >/dev/null 2>&1; then
    amixer -c rockchipes8388 sset 'Output 1' 90% >/dev/null 2>&1 || true
    amixer -c rockchipes8388 sset 'Output 2' 90% >/dev/null 2>&1 || true
    amixer -c rockchipes8388 sset 'PCM' 100% >/dev/null 2>&1 || true
    amixer -c rockchipes8388 sset 'Headphone' on >/dev/null 2>&1 || true
    amixer -c rockchipes8388 sset 'Speaker' on >/dev/null 2>&1 || true
    amixer -c rockchipes8388 sset 'Left Mixer Left' on >/dev/null 2>&1 || true
    amixer -c rockchipes8388 sset 'Right Mixer Right' on >/dev/null 2>&1 || true
fi

play_wav() {
    local file="${AUDIO_DIR}/$1"
    if [ -s "$file" ]; then
        /usr/bin/paplay --device="$SINK" "$file" || true
    fi
}

echo "[selfcheck] greeting"
play_wav "boot-greeting.wav"

if [ -e /dev/iir_chassis ] || [ -e /dev/ttyACM0 ]; then
    echo "[selfcheck] ultrasonic: online"
    play_wav "boot-check-ultrasonic.wav"
else
    echo "[selfcheck] ultrasonic: offline"
fi

if [ -e /dev/iir_lidar ] || ls /dev/serial/by-id/*CP210* >/dev/null 2>&1 || lsusb -d 10c4:ea60 >/dev/null 2>&1; then
    echo "[selfcheck] lidar: online"
    play_wav "boot-check-lidar.wav"
else
    echo "[selfcheck] lidar: offline"
fi

if [ -e /dev/iir_chassis ] || systemctl --user is-active --quiet iir-chassis.service; then
    echo "[selfcheck] chassis: online"
    play_wav "boot-check-chassis.wav"
else
    echo "[selfcheck] chassis: offline"
fi

if [ -e /dev/video0 ] || lsusb -d 5843:7884 >/dev/null 2>&1; then
    echo "[selfcheck] camera: online"
    play_wav "boot-check-camera.wav"
else
    echo "[selfcheck] camera: offline"
fi

if lsusb -d cafe:4110 >/dev/null 2>&1; then
    echo "[selfcheck] audio: online"
    play_wav "boot-check-audio.wav"
else
    echo "[selfcheck] audio: offline"
fi

net_ok=0
for _ in $(seq 1 15); do
    if ip -4 -o addr show scope global | grep -q 'inet '; then
        net_ok=1
        break
    fi
    sleep 1
done

if [ "$net_ok" -eq 1 ]; then
    echo "[selfcheck] network: online"
    play_wav "boot-check-network.wav"
else
    echo "[selfcheck] network: offline"
fi
