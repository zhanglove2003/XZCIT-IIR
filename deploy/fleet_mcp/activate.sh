#!/usr/bin/env bash
set -euo pipefail

release=${1:?release directory required}
tree="$release/tree"
config="$HOME/.config/iir"
units="$HOME/.config/systemd/user"
env_file="$config/wp5.env"
backup="$release/backup"
test -f "$env_file"
mkdir -p "$backup" "$units"
cp -p "$env_file" "$backup/wp5.env"
active=()
for unit in iir-chassis iir-nav iir-camera iir-camera-bridge iir-web iir-gateway iir-ota-agent iir-https iir-web-bridge iir-audio iir-interaction-ros iir-asr iir-vision-rknn; do
  if systemctl --user is-active --quiet "$unit.service"; then
    active+=("$unit.service")
  fi
done
printf '%s\n' "${active[@]}" > "$backup/active-units.txt"
if systemctl --user is-active --quiet iir-nav.service && ! systemctl --user is-active --quiet iir-chassis.service; then
  echo '导航正在运行而底盘服务已停止；请先处理服务状态。' >&2
  exit 1
fi
for unit in iir.target iir-camera.service iir-camera-bridge.service iir-mapping.service; do
  if [ -e "$units/$unit" ]; then cp -p "$units/$unit" "$backup/$unit"; fi
  install -m 0644 "$tree/deploy/systemd/$unit" "$units/$unit"
done

python3 - "$env_file" "$release" <<'PY'
from pathlib import Path
import sys

path = Path(sys.argv[1])
release = Path(sys.argv[2])
tree = release / 'tree'
updates = {
    'ROS_LOCALHOST_ONLY': '1',
    'IIR_DEPLOY_DIR': str(tree / 'deploy'),
    'IIR_WEB_BIN': str(tree / 'Master/Web-Next/target/aarch64-unknown-linux-musl/release/web_next'),
    'IIR_WEB_BRIDGE': str(tree / 'Master/Web-Next/deploy/ros_bridge_shim.py'),
    'IIR_ROS_WS_SETUP': str(tree / 'Master/ROS/ros2_ws/install/setup.bash'),
}
lines = []
camera = {}
for line in path.read_text().splitlines():
    key = line.split('=', 1)[0]
    if key in ('IIR_CAMERA_DEVICE', 'IIR_CAMERA_WIDTH', 'IIR_CAMERA_HEIGHT'):
        camera[key] = line.split('=', 1)[1]
    if key not in updates:
        lines.append(line)
for key, value in {'IIR_CAMERA_DEVICE': 'auto', 'IIR_CAMERA_WIDTH': '1280',
                   'IIR_CAMERA_HEIGHT': '720'}.items():
    if key not in camera:
        lines.append(f'{key}={value}')
for key, value in updates.items():
    lines.append(f'{key}={value}')
tmp = path.with_suffix('.env.fleet-tmp')
tmp.write_text('\n'.join(lines) + '\n')
tmp.chmod(0o600)
tmp.replace(path)
PY

install_dropin() {
  local unit="$1" name="$2" contents="$3"
  local dir="$units/$unit.d"
  mkdir -p "$dir" "$backup/$unit.d"
  if [ -f "$dir/$name" ]; then cp -p "$dir/$name" "$backup/$unit.d/$name"; fi
  printf '%s\n' "$contents" > "$dir/$name"
}

install_dropin iir-web.service 99-iir-fleet-deploy.conf "[Service]
Environment=IIR_WEB_BIN=$tree/Master/Web-Next/target/aarch64-unknown-linux-musl/release/web_next"
install_dropin iir-web-bridge.service 99-iir-fleet-deploy.conf "[Service]
Environment=IIR_WEB_BRIDGE=$tree/Master/Web-Next/deploy/ros_bridge_shim.py"
install_dropin iir-camera-bridge.service 99-iir-fleet-deploy.conf "[Service]
Environment=IIR_CAMERA_ENCODER=rockchip
Environment=PATH=$release/rockchip/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
install_dropin iir-https.service 99-iir-fleet-deploy.conf "[Service]
ExecStart=
ExecStart=/usr/bin/env \${IIR_CADDY_BIN} run --config $tree/deploy/Caddyfile --adapter caddyfile"
install_dropin iir-ota-agent.service 99-iir-fleet-deploy.conf "[Service]
WorkingDirectory=$tree/Master/OTA
ExecStart=
ExecStart=/usr/bin/env \${IIR_DEPLOY_DIR}/run-ota-agent.sh"
install_dropin iir-audio.service 99-iir-fleet-deploy.conf "[Service]
Environment=PYTHONPATH=$tree/Master/ROS/ros2_ws/src/iir_interaction"
systemctl --user daemon-reload
for unit in "${active[@]}"; do
  systemctl --user restart "$unit"
done
for unit in iir-web.service iir-https.service iir-web-bridge.service; do
  if ! systemctl --user is-active --quiet "$unit"; then
    systemctl --user start "$unit"
  fi
done
for unit in "${active[@]}"; do
  if ! systemctl --user is-active --quiet "$unit"; then
    echo "服务未运行：$unit；备份目录：$backup" >&2
    exit 1
  fi
done
printf '配置与单元备份：%s\n' "$backup"
printf '已重启原本运行的服务：%s\n' "${active[*]}"
