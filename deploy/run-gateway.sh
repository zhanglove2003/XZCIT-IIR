#!/usr/bin/env bash
# Start the inspection Gateway with ROS 2 telemetry libraries available.
# 在 ROS 2 遥测库可用的环境下启动巡检 Gateway。
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/launch-python-service.sh" Gateway ros "$@"
