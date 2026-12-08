#!/usr/bin/env bash
set -euo pipefail

# 单机一键部署：开机语音自检 + WiFi 优先级与静态 IP + ES8388 取消静音 + sync 落盘。
# 用法:
#   IIR_WWSXS_PSK=... IIR_HOTSPOT_Z_PSK=... IIR_OPI_PSK=... bash deploy/fleet-voice-net-setup.sh [WWSXS静态IP]
# 若本机已有对应 WiFi profile，未传密码环境变量时自动继承既有密码。

run_sudo() {
    if sudo -n true 2>/dev/null; then
        sudo "$@"
    elif [ -n "${IIR_SUDO_PASS:-}" ]; then
        printf '%s\n' "$IIR_SUDO_PASS" | sudo -S -p '' "$@"
    else
        sudo "$@"
    fi
}

SRC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
STATIC_IP="${1:-}"
GATEWAY="${IIR_WWSXS_GATEWAY:-192.168.110.1}"
DNS_SERVERS="${IIR_WWSXS_DNS:-192.168.110.1 223.5.5.5}"

if [ -z "$STATIC_IP" ]; then
    EXISTING="$(nmcli -g ipv4.addresses con show 'WWSXS-5G' 2>/dev/null | head -n1 | cut -d/ -f1 || true)"
    if [ -n "$EXISTING" ]; then
        STATIC_IP="$EXISTING"
    else
        echo "错误：未检测到现有 WWSXS-5G 静态 IP，请显式传参，例如：bash $0 192.168.110.72" >&2
        exit 1
    fi
fi

echo "==> [1/2] 部署开机语音与硬件自检..."
mkdir -p "$HOME/.local/share/iir" "$HOME/.local/bin" "$HOME/.config/systemd/user" "$HOME/.config/iir"
for wav in "$SRC_DIR"/sounds/*.wav; do
    install -D -m 0644 "$wav" "$HOME/.local/share/iir/$(basename "$wav")"
done
install -D -m 0755 "$SRC_DIR/boot-selfcheck.sh" "$HOME/.local/bin/iir-boot-selfcheck.sh"
install -D -m 0644 "$SRC_DIR/systemd/iir-boot-greeting.service" "$HOME/.config/systemd/user/iir-boot-greeting.service"

ENV_FILE="$HOME/.config/iir/wp5.env"
touch "$ENV_FILE"
grep -q '^IIR_AUDIO_SINK=' "$ENV_FILE" || echo 'IIR_AUDIO_SINK=alsa_output.platform-es8388-sound.stereo-fallback' >> "$ENV_FILE"
grep -q '^PULSE_SERVER=' "$ENV_FILE" || echo 'PULSE_SERVER=unix:/run/user/1000/pulse/native' >> "$ENV_FILE"

if command -v amixer >/dev/null 2>&1; then
    amixer -c rockchipes8388 sset 'Output 1' 90% >/dev/null 2>&1 || true
    amixer -c rockchipes8388 sset 'Output 2' 90% >/dev/null 2>&1 || true
    amixer -c rockchipes8388 sset 'PCM' 100% >/dev/null 2>&1 || true
    amixer -c rockchipes8388 sset 'Headphone' on >/dev/null 2>&1 || true
    amixer -c rockchipes8388 sset 'Speaker' on >/dev/null 2>&1 || true
    amixer -c rockchipes8388 sset 'Left Mixer Left' on >/dev/null 2>&1 || true
    amixer -c rockchipes8388 sset 'Right Mixer Right' on >/dev/null 2>&1 || true
    run_sudo alsactl store >/dev/null 2>&1 || true
fi

systemctl --user daemon-reload
systemctl --user enable iir-boot-greeting.service

echo "==> [2/2] 配置 WiFi 优先级与静态 IP (${STATIC_IP}/24)..."
read_existing_psk() {
    local name="$1"
    run_sudo nmcli -s -g 802-11-wireless-security.psk con show "$name" 2>/dev/null | head -n1 || true
}

ensure_wifi() {
    local name="$1"
    run_sudo nmcli con show "$name" >/dev/null 2>&1 || run_sudo nmcli con add type wifi ifname wlan0 con-name "$name" ssid "$name" >/dev/null
}

configure_wifi() {
    local name="$1"
    local prio="$2"
    local psk="$3"
    local mode="$4"

    ensure_wifi "$name"
    local args=(
        wifi.mode infrastructure
        wifi.ssid "$name"
        wifi-sec.key-mgmt wpa-psk
        wifi-sec.auth-alg open
        ipv6.method auto
        connection.autoconnect yes
        connection.autoconnect-priority "$prio"
    )
    if [ -n "$psk" ]; then
        args+=(wifi-sec.psk "$psk")
    fi
    if [ "$mode" = "static" ]; then
        args+=(ipv4.method manual ipv4.addresses "${STATIC_IP}/24" ipv4.gateway "$GATEWAY" ipv4.dns "$DNS_SERVERS")
    else
        args+=(ipv4.method auto)
    fi
    run_sudo nmcli con modify "$name" "${args[@]}"
}

IIR_WWSXS_PASS="${IIR_WWSXS_PSK:-$(read_existing_psk 'WWSXS-5G')}"
if [ -z "$IIR_WWSXS_PASS" ]; then
    IIR_WWSXS_PASS="$(read_existing_psk 'WWSXS')"
fi
IIR_Z_PASS="${IIR_HOTSPOT_Z_PSK:-$(read_existing_psk 'Z')}"
IIR_OPI_PASS="${IIR_OPI_PSK:-$(read_existing_psk 'OPI')}"

configure_wifi "WWSXS-5G" 100 "$IIR_WWSXS_PASS" static
configure_wifi "WWSXS" 80 "$IIR_WWSXS_PASS" static
configure_wifi "Z" 50 "$IIR_Z_PASS" dhcp
if [ -n "$IIR_OPI_PASS" ] || run_sudo nmcli con show "OPI" >/dev/null 2>&1; then
    configure_wifi "OPI" 40 "$IIR_OPI_PASS" dhcp
fi

# 强制刷盘，避免 Orange Pi ext4 commit=600 下直接断电导致新文件变 0 字节
sync

echo "==> 部署完成 ($(hostname))："
ls -la "$HOME/.config/systemd/user/iir-boot-greeting.service" "$HOME/.local/bin/iir-boot-selfcheck.sh" "$HOME/.local/share/iir/"
nmcli -f NAME,TYPE,AUTOCONNECT,AUTOCONNECT-PRIORITY,DEVICE con show
