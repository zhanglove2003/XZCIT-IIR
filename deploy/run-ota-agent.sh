#!/usr/bin/env bash
# Start the OTA agent from its source directory without a systemd WorkingDirectory.
# 从源码目录启动 OTA 代理，不依赖 systemd WorkingDirectory。
#
# systemd does not expand environment variables in WorkingDirectory, so the
# launcher changes directory explicitly before exec.
# systemd 的 WorkingDirectory 不展开环境变量，因此由启动脚本在 exec 前显式切换目录。
set -euo pipefail
: "${IIR_DEPLOY_DIR:?}" "${IIR_PYTHON:?}"
root=$(cd "$IIR_DEPLOY_DIR/.." && pwd)
cd "$root/Master/OTA"
# Make the shared iir_common package importable.
# 让共享的 iir_common 包可被导入。
export PYTHONPATH="$root/Master:${PYTHONPATH:-}"
exec "$IIR_PYTHON" -m OTA.app
