#!/usr/bin/env bash
# Start the existing perception and odometry sources with SLAM, without Nav2.
set -euo pipefail

: "${IIR_DEPLOY_DIR:?}" "${IIR_ROS_SETUP:?}" "${IIR_ROS_WS_SETUP:?}"
root=$(cd "$IIR_DEPLOY_DIR/.." && pwd)
mkdir -p "$HOME/.cache/iir"
exec 9>"$HOME/.cache/iir/nav-mapping.lock"
if ! flock -n 9; then
    printf '建图或导航服务正在运行，无法开始地图录入\n' >&2
    exit 1
fi

lidar_port="${IIR_LIDAR_PORT:-/dev/iir_lidar}"
if [[ ! -c "$lidar_port" ]]; then
    printf '未找到雷达串口：%s\n' "$lidar_port" >&2
    exit 1
fi
set +u
source "$IIR_ROS_SETUP"
source "$IIR_ROS_WS_SETUP"
set -u

pids=()
cleanup() {
    local pid
    for pid in "${pids[@]}"; do
        pkill -TERM -P "$pid" 2>/dev/null || true
        kill -TERM "$pid" 2>/dev/null || true
    done
    wait 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 0' INT TERM

ros2 launch opi_robot robot.launch.py \
    "lidar_port:=$lidar_port" enable_cmd_vel:=false \
    "body_half_length:=${IIR_BODY_HALF_LENGTH:-0.2}" \
    "body_half_width:=${IIR_BODY_HALF_WIDTH:-0.2}" \
    "body_center_x:=${IIR_BODY_CENTER_X:--0.08}" &
pids+=("$!")
ros2 run tf2_ros static_transform_publisher \
    --x 0.105 --y 0 --z 0.25 --qx 0 --qy 0 --qz 0 --qw 1 \
    --frame-id base_link --child-frame-id laser &
pids+=("$!")
ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_filter_node \
    --params-file "${IIR_EKF_PARAMS:-$root/Master/ROS/config/ekf.yaml}" &
pids+=("$!")

wait_topic() {
    local topic="$1"
    shift
    if ! timeout 25s ros2 topic echo --once "$topic" "$@" >/dev/null; then
        printf '地图录入未收到数据：%s\n' "$topic" >&2
        return 1
    fi
}
wait_topic /scan --qos-reliability best_effort
wait_topic /odom_candidate

ros2 run slam_toolbox async_slam_toolbox_node --ros-args \
    --params-file /opt/ros/humble/share/slam_toolbox/config/mapper_params_online_async.yaml \
    -p use_sim_time:=false -p base_frame:=base_link &
pids+=("$!")
wait_topic /map --qos-durability transient_local --qos-reliability reliable
systemd-notify --ready

wait -n "${pids[@]}"
printf '地图录入进程意外退出\n' >&2
exit 1
