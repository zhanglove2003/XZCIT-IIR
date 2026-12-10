#!/usr/bin/env bash
# Start the OTA agent from its source directory without a systemd WorkingDirectory.
# 从源码目录启动 OTA 代理，不依赖 systemd WorkingDirectory。
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/launch-python-service.sh" OTA standalone "$@"
