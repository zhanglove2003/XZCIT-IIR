#!/usr/bin/env bash
# Start the existing perception and odometry sources with SLAM, without Nav2.
set -euo pipefail

: "${IIR_DEPLOY_DIR:?}" "${IIR_ROS_SETUP:?}" "${IIR_ROS_WS_SETUP:?}"
root=$(cd "$IIR_DEPLOY_DIR/.." && pwd)
source "$(dirname -- "${BASH_SOURCE[0]}")/nav-mapping-common.sh"
acquire_nav_mapping_lock '建图或导航服务正在运行，无法开始地图录入'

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

configure_perception "$root" "$lidar_port" false
"${robot_command[@]}" &
pids+=("$!")
"${laser_tf_command[@]}" &
pids+=("$!")
"${ekf_command[@]}" &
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
