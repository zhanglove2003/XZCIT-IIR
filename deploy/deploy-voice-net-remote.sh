#!/usr/bin/env bash
set -euo pipefail

# 远程一键部署：推送开机语音自检与 WiFi 优先级脚本到目标小车并执行。
# 用法:
#   IIR_WWSXS_PSK=... IIR_HOTSPOT_Z_PSK=... IIR_OPI_PSK=... bash deploy/deploy-voice-net-remote.sh <目标小车IP> [WWSXS静态IP]

if [ $# -lt 1 ]; then
    echo "用法: bash $0 <目标小车IP> [WWSXS静态IP]" >&2
    exit 1
fi

TARGET_IP="$1"
STATIC_IP="${2:-}"
DEPLOY_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SSH_KEY="${IIR_SSH_KEY:-$HOME/.ssh/iir_newcar_ed25519}"
SSH_USER="${IIR_SSH_USER:-orangepi}"
SSH_OPTS=(-o BatchMode=yes -o ConnectTimeout=5 -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -i "$SSH_KEY")

echo "==> 推送语音与网络部署包到 ${SSH_USER}@${TARGET_IP}..."
ssh "${SSH_OPTS[@]}" "${SSH_USER}@${TARGET_IP}" "rm -rf /tmp/iir-boot-voice && mkdir -p /tmp/iir-boot-voice/sounds /tmp/iir-boot-voice/systemd"
scp "${SSH_OPTS[@]}" "$DEPLOY_DIR"/sounds/*.wav "${SSH_USER}@${TARGET_IP}:/tmp/iir-boot-voice/sounds/"
scp "${SSH_OPTS[@]}" "$DEPLOY_DIR/boot-selfcheck.sh" "$DEPLOY_DIR/fleet-voice-net-setup.sh" "${SSH_USER}@${TARGET_IP}:/tmp/iir-boot-voice/"
scp "${SSH_OPTS[@]}" "$DEPLOY_DIR/systemd/iir-boot-greeting.service" "${SSH_USER}@${TARGET_IP}:/tmp/iir-boot-voice/systemd/"

REMOTE_ENV=""
for var in IIR_WWSXS_PSK IIR_HOTSPOT_Z_PSK IIR_OPI_PSK IIR_SUDO_PASS IIR_WWSXS_GATEWAY IIR_WWSXS_DNS; do
    if [ -n "${!var:-}" ]; then
        REMOTE_ENV+="${var}=$(printf '%q' "${!var}") "
    fi
done

ssh "${SSH_OPTS[@]}" "${SSH_USER}@${TARGET_IP}" "${REMOTE_ENV}bash /tmp/iir-boot-voice/fleet-voice-net-setup.sh $(printf '%q' "$STATIC_IP") && rm -rf /tmp/iir-boot-voice"
