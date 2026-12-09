#!/usr/bin/env bash
# Start camera capture independently of navigation and mapping.
set -euo pipefail
: "${IIR_ROS_SETUP:?}" "${IIR_ROS_WS_SETUP:?}"
set +u
source "$IIR_ROS_SETUP"
source "$IIR_ROS_WS_SETUP"
set -u
exec ros2 launch opi_robot camera.launch.py \
    "video_device:=${IIR_CAMERA_DEVICE:-/dev/v4l/by-id/usb-HD_720P_Webcam_HD_720P_Webcam_20130901-video-index0}" \
    "width:=${IIR_CAMERA_WIDTH:-640}" "height:=${IIR_CAMERA_HEIGHT:-480}"
