#!/usr/bin/env bash
# Start the camera RTSP bridge with ROS 2 message libraries available.
# 在 ROS 2 消息库可用的环境下启动相机 RTSP 桥。
#
# The bridge subscribes to /image_raw/compressed, so rclpy and sensor_msgs must
# be importable; the virtual environment alone does not provide them, hence the
# ROS setup scripts are sourced first (same pattern as run-gateway.sh).
# 桥订阅 /image_raw/compressed，需要可导入 rclpy 与 sensor_msgs；仅虚拟环境
# 不提供这些模块，因此先 source ROS 环境脚本（与 run-gateway.sh 同一做法）。
set -euo pipefail
: "${IIR_DEPLOY_DIR:?}" "${IIR_PYTHON:?}" "${IIR_ROS_SETUP:?}" "${IIR_ROS_WS_SETUP:?}"
set +u
source "$IIR_ROS_SETUP"
source "$IIR_ROS_WS_SETUP"
set -u
root=$(cd "$IIR_DEPLOY_DIR/.." && pwd)
export PYTHONPATH="$root/Master:${PYTHONPATH:-}"
exec "$IIR_PYTHON" "$IIR_DEPLOY_DIR/camera_rtsp_bridge.py"
