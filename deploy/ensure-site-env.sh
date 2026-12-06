#!/usr/bin/env bash
# Idempotent site-level guard for the fleet wp5.env after OTA rewrites it.
# 现场级 wp5.env 守护：OTA 覆盖配置后执行一遍即可恢复关键项。
#
# Guarantees (missing keys are appended; existing values are never touched):
# 保证项（缺失才追加；已有值一律不改动）：
#   ROS_LOCALHOST_ONLY=1               # multi-car DDS isolation / 多车 DDS 隔离
#   IIR_CAMERA_DEVICE=/dev/iir_camera  # camera udev role symlink / 相机 udev 角色别名
#
# Usage / 用法:
#   ensure-site-env.sh [--check] [--env-file PATH]
#     --check            verify only; exit 1 when a key is missing / 仅校验，缺失返回 1
#     --env-file PATH    override the env file path / 指定环境文件路径
#   IIR_SITE_ENV_FILE    env hook for tests / 测试用环境钩子
#
# Never prints file contents, so tokens stay out of logs / 不回显文件内容，令牌不进日志。
# Does NOT restart services; it only prints the restart hints / 不重启服务，只打印提示。
set -euo pipefail

ENV_FILE="${IIR_SITE_ENV_FILE:-${XDG_CONFIG_HOME:-$HOME/.config}/iir/wp5.env}"
MODE="apply"

while [ $# -gt 0 ]; do
  case "$1" in
    --check)
      MODE="check"
      shift
      ;;
    --env-file)
      [ $# -ge 2 ] || { echo "error: --env-file needs a value" >&2; exit 2; }
      ENV_FILE="$2"
      shift 2
      ;;
    *)
      echo "error: unknown option: $1" >&2
      exit 2
      ;;
  esac
done

if [ ! -f "$ENV_FILE" ]; then
  if [ "$MODE" = "check" ]; then
    echo "check: FAIL (env file missing: $ENV_FILE)" >&2
    exit 1
  fi
  mkdir -p "$(dirname "$ENV_FILE")"
  : > "$ENV_FILE"
  echo "created: $ENV_FILE" >&2
fi

missing=0

ensure_key() {
  key="$1"
  value="$2"
  if grep -qE "^${key}=" "$ENV_FILE"; then
    echo "present: ${key}" >&2
  elif [ "$MODE" = "check" ]; then
    echo "missing: ${key}" >&2
    missing=1
  else
    printf '%s=%s\n' "$key" "$value" >> "$ENV_FILE"
    echo "appended: ${key}" >&2
  fi
}

ensure_key ROS_LOCALHOST_ONLY 1
ensure_key IIR_CAMERA_DEVICE /dev/iir_camera

if [ ! -e /dev/iir_camera ]; then
  echo "warn: /dev/iir_camera not found; check the deployed udev rule 60-iir.rules" >&2
fi

if [ "$MODE" != "check" ]; then
  chmod 600 "$ENV_FILE"
  # Restart hints only; service restarts interrupt navigation and stay manual.
  # 仅打印重启提示；重启会中断导航，保持人工触发。
  echo "hint: systemctl --user restart iir-camera.service   # camera device" >&2
  echo "hint: systemctl --user stop iir-chassis.service iir.target && rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* && systemctl --user start iir.target   # dds isolation" >&2
fi

exit "$missing"
