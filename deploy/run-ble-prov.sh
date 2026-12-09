#!/usr/bin/env bash
# Start the BLE provisioning daemon (python -m app inside Master/BLE).
# 启动 BLE 配网守护（在 Master/BLE 内执行 python -m app）。
set -euo pipefail
: "${IIR_DEPLOY_DIR:?}" "${IIR_PYTHON:?}"
root=$(cd "$IIR_DEPLOY_DIR/.." && pwd)
# systemd does not expand env vars in WorkingDirectory; change directory here.
# systemd 的 WorkingDirectory 不展开环境变量；由本启动脚本切换目录。
cd "$root/Master/BLE"
# Make the shared iir_common package importable (admin token source).
# 让共享的 iir_common 包可被导入（管理员令牌来源）。
export PYTHONPATH="$root/Master:${PYTHONPATH:-}"
exec "$IIR_PYTHON" -m app