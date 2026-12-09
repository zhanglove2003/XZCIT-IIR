#!/usr/bin/env bash
# Start the BLE provisioning daemon from its deployed source directory.
# 从部署源码目录启动 BLE 配网守护。
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/launch-python-service.sh" BLE standalone "$@"
