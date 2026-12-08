# Shared deployment configuration for the mutually exclusive ROS stacks.
# 导航与建图两个互斥 ROS 栈共用的部署配置。

acquire_nav_mapping_lock() {
    # AMCL and SLAM cannot both publish map->odom. Keep fd 9 open in the caller.
    # AMCL 与 SLAM 不能同时发布 map->odom；由调用端持有文件描述符 9。
    mkdir -p "$HOME/.cache/iir"
    exec 9>"$HOME/.cache/iir/nav-mapping.lock"
    if ! flock -n 9; then
        printf '%s\n' "$1" >&2
        return 1
    fi
}

configure_perception() {
    local release_root="$1" lidar_port="$2" enable_cmd_vel="$3"
    robot_command=(
        ros2 launch opi_robot robot.launch.py
        "lidar_port:=$lidar_port"
        "enable_cmd_vel:=$enable_cmd_vel"
        "body_half_length:=${IIR_BODY_HALF_LENGTH:-0.2}"
        "body_half_width:=${IIR_BODY_HALF_WIDTH:-0.2}"
        "body_center_x:=${IIR_BODY_CENTER_X:--0.08}"
    )
    ekf_params="${IIR_EKF_PARAMS:-$release_root/Master/ROS/config/ekf.yaml}"
    ekf_command=(ros2 run robot_localization ekf_node --ros-args
                 -r __node:=ekf_filter_node --params-file "$ekf_params")
}

# Static laser transform measured for C50C-V4.3.
# C50C-V4.3 实测激光雷达静态外参。
laser_tf_command=(
    ros2 run tf2_ros static_transform_publisher
    --x 0.105 --y 0 --z 0.25 --qx 0 --qy 0 --qz 0 --qw 1
    --frame-id base_link --child-frame-id laser
)
