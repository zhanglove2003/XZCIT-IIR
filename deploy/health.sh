#!/usr/bin/env bash
# Health check for core IIR driving and operational units (used by host OTA rollback gate).
# Non-essential peripheral units in iir.target Wants= do not fail whole-release health.
# 核心行驶与运维链路健康探针（供上位机 OTA 自动回滚门控使用）；
# 位于 iir.target Wants= 的非行驶必需外设服务不触发整机回滚。
set -euo pipefail
: "${IIR_DEPLOY_DIR:?}"
systemctl --user is-active \
    iir-chassis.service \
    iir-nav.service \
    iir-gateway.service \
    iir-web.service \
    iir-web-bridge.service \
    iir-https.service
python3 "$IIR_DEPLOY_DIR/wait-ready.py" web
python3 "$IIR_DEPLOY_DIR/wait-ready.py" gateway
