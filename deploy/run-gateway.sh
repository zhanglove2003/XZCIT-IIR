#!/usr/bin/env bash
# Start the inspection Gateway with ROS 2 telemetry libraries available.
# 在 ROS 2 遥测库可用的环境下启动巡检 Gateway。
#
# The Gateway subscribes to /battery_state, /nav/heartbeat and the other OTA
# interlock sources, so rclpy and the generated interfaces must be on the
# virtual environment's PYTHONPATH.
# Gateway 需要订阅 /battery_state、/nav/heartbeat 等 OTA 互锁来源，因此必须
# 让虚拟环境能够导入 rclpy 与生成的接口包。
set -euo pipefail
: "${IIR_DEPLOY_DIR:?}" "${IIR_PYTHON:?}" "${IIR_ROS_SETUP:?}" "${IIR_ROS_WS_SETUP:?}"
root=$(cd "$IIR_DEPLOY_DIR/.." && pwd)
launcher_dir=$(cd "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
# systemd does not expand env vars in WorkingDirectory; change directory here.
# systemd 的 WorkingDirectory 不展开环境变量；由本启动脚本切换目录。
cd "$root/Master/Gateway"
source "$launcher_dir/ros-environment.sh"
# Make the shared iir_common package importable; set after sourcing ROS so the
# ROS setup scripts cannot drop it from PYTHONPATH.
# 让共享的 iir_common 包可被导入；置于 source ROS 之后，避免被 ROS 环境覆盖。
export PYTHONPATH="$root/Master:${PYTHONPATH:-}"
exec "$IIR_PYTHON" -m Gateway.app
