#!/usr/bin/env bash
# Start the C50C chassis serial bridge (c50c_uart3) over /dev/iir_chassis with protocol_v3.
# Loaded via /opt/iir/current by default and configurable via environment variables.
# 通过 /dev/iir_chassis 与 protocol_v3 启动 C50C 底盘串口桥（c50c_uart3）；
# 默认从 /opt/iir/current 加载，并支持通过环境变量覆盖所有关键运行参数。
set -euo pipefail

IIR_DEPLOY_DIR="${IIR_DEPLOY_DIR:-/opt/iir/current/deploy}"
root=$(cd "$IIR_DEPLOY_DIR/.." && pwd)
IIR_ROS_SETUP="${IIR_ROS_SETUP:-/opt/ros/humble/setup.bash}"
IIR_ROS_WS_SETUP="${IIR_ROS_WS_SETUP:-$root/Master/ROS/ros2_ws/install/setup.bash}"

device="${IIR_CHASSIS_DEVICE:-/dev/iir_chassis}"
baudrate="${IIR_CHASSIS_BAUDRATE:-115200}"
protocol="${IIR_CHASSIS_PROTOCOL:-v3}"
drive_enable="${IIR_CHASSIS_DRIVE_ENABLE:-true}"
drive_input_enable="${IIR_CHASSIS_DRIVE_INPUT_ENABLE:-true}"
drive_fd_authorised="${IIR_CHASSIS_DRIVE_FD_AUTHORISED:-true}"
odom_enable="${IIR_CHASSIS_ODOM_ENABLE:-true}"
odom_tf_enable="${IIR_CHASSIS_ODOM_TF_ENABLE:-false}"
gyro_bias_enable="${IIR_CHASSIS_GYRO_BIAS_ENABLE:-true}"
tick_period="${IIR_CHASSIS_TICK_PERIOD_S:-0.02}"
max_linear_mps="${IIR_CHASSIS_MAX_LINEAR_MPS:-1.0}"
max_angular_rad_s="${IIR_CHASSIS_MAX_ANGULAR_RAD_S:-1.0}"

# Fail closed when the runtime udev serial symlink is missing; never fall back to the ISP port.
# 运行串口符号链接缺失时立即失败退出，严禁回退到 ISP 刷写口。
if [ ! -e "$device" ]; then
    printf 'Chassis serial device missing: %s\n' "$device" >&2
    exit 1
fi

set +u
source "$IIR_ROS_SETUP"
source "$IIR_ROS_WS_SETUP"
set -u

cd "$root"
exec ros2 run c50c_uart3 c50c_uart3_node --ros-args \
    -p device:="$device" \
    -p baudrate:="$baudrate" \
    -p drive_firmware_protocol:="$protocol" \
    -p drive_enable:="$drive_enable" \
    -p drive_input_enable:="$drive_input_enable" \
    -p drive_fd_authorised:="$drive_fd_authorised" \
    -p odom_enable:="$odom_enable" \
    -p odom_tf_enable:="$odom_tf_enable" \
    -p gyro_bias_enable:="$gyro_bias_enable" \
    -p drive_tick_period_s:="$tick_period" \
    -p drive_max_linear_mps:="$max_linear_mps" \
    -p drive_max_angular_rad_s:="$max_angular_rad_s"
