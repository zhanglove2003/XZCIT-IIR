#!/usr/bin/env bash
# Start capture-only inspection through the installed ROS 2 workspace.
# 通过已安装的 ROS 2 工作空间启动纯巡检抓拍。
set -euo pipefail
: "${IIR_ROS_SETUP:?}" "${IIR_ROS_WS_SETUP:?}"
set +u
source "$IIR_ROS_SETUP"
source "$IIR_ROS_WS_SETUP"
set -u
launch_args=(
    "backend:=passthrough"
    "capture_dir:=${IIR_CAPTURE_DIR:-$HOME/.cache/iir/captures}"
)
exec ros2 launch iir_vision_rknn inspection_vision.launch.py "${launch_args[@]}"
