#!/usr/bin/env bash
# Start navigation perception, EKF, and the Nav2 localization/navigation stack.
# Loaded via /opt/iir/current by default and configurable via environment variables.
# 启动 opi_robot（雷达/融合）、EKF 与 Nav2 定位/导航栈；
# 默认从 /opt/iir/current 加载，并支持环境变量覆盖。
set -euo pipefail

IIR_DEPLOY_DIR="${IIR_DEPLOY_DIR:-/opt/iir/current/deploy}"
root=$(cd "$IIR_DEPLOY_DIR/.." && pwd)
# $root keeps the logical "current" component, so the deployment root (which holds
# current / previous / site-nav-assets.json) must come from the string form, not
# from $root. Exported so both launch files resolve tiers 3-4 identically.
# $root 保留逻辑路径中的 current，因此部署根（含 current / previous /
# site-nav-assets.json）必须由字符串推导，不能取自 $root；导出后两个 launch 文件
# 按同一部署根解析第 3、4 级。
base_dir=$(dirname "$(dirname "$IIR_DEPLOY_DIR")")
export IIR_BASE_DIR="$base_dir"
IIR_ROS_SETUP="${IIR_ROS_SETUP:-/opt/ros/humble/setup.bash}"
IIR_ROS_WS_SETUP="${IIR_ROS_WS_SETUP:-$root/Master/ROS/ros2_ws/install/setup.bash}"

# AMCL and SLAM both publish map->odom; only one stack may own it.
mkdir -p "$HOME/.cache/iir"
exec 9>"$HOME/.cache/iir/nav-mapping.lock"
if ! flock -n 9; then
    printf '建图或导航服务正在运行，无法启动导航\n' >&2
    exit 1
fi

if [ -n "${IIR_LIDAR_PORT:-}" ]; then
    lidar_port="$IIR_LIDAR_PORT"
elif [ -e /dev/iir_lidar ]; then
    lidar_port="/dev/iir_lidar"
else
    lidar_port="/dev/ttyUSB0"
fi
enable_cmd_vel="${IIR_NAV_ENABLE_CMD_VEL:-true}"
body_half_length="${IIR_BODY_HALF_LENGTH:-0.2}"
body_half_width="${IIR_BODY_HALF_WIDTH:-0.2}"
body_center_x="${IIR_BODY_CENTER_X:--0.08}"


ekf_params="${IIR_EKF_PARAMS:-$root/Master/ROS/config/ekf.yaml}"
loc_launch="${IIR_LOC_LAUNCH:-$root/Master/ROS/nav2/nav2_localization.launch.py}"
loc_params="${IIR_LOC_PARAMS:-$root/Master/ROS/config/localization_params.yaml}"
nav_launch="${IIR_NAV_LAUNCH:-$root/Master/ROS/nav2/nav2_navigation.launch.py}"
nav2_params="${IIR_NAV2_PARAMS:-$root/Master/ROS/nav2/nav2_params_20261120.yaml}"
relay_script="${IIR_NAV_RELAY_SCRIPT:-$root/Master/ROS/nav2/nav_relay.py}"
# Nav2 assets (map / keepout mask / behaviour trees) resolve through a five-tier
# priority so an upgraded robot keeps the site map, mask and trees it already has:
#   1. explicit IIR_* override; 2. absolute path recorded in the params file;
#   3. site paths frozen in $IIR_BASE_DIR/site-nav-assets.json by the OTA agent;
#   4. absolute path recorded in the previous release tree; 5. repo-shipped default.
# Nav2 资产（地图 / 禁行掩膜 / 行为树）按五级优先级解析，升级后仍沿用站点自有资产：
#   1. 显式 IIR_* 覆盖；2. params 文件里记录的绝对路径；3. OTA 固化在
#   $IIR_BASE_DIR/site-nav-assets.json 里的站点路径；4. previous 发布树里记录的
#   绝对路径；5. 发布树内置默认值。
# 站点绝对路径缺失时直接失败，绝不静默退回“全部通行”的默认掩膜。
asset_paths="$root/Master/ROS/nav2/nav2_asset_paths.py"
nav_maps="$root/Master/ROS/config/maps/c50c-field-20261120"

resolve_asset() {
    python3 "$asset_paths" --name "$1" --explicit "${2:-}" --key "$3" \
        --default "$4" --params "$5" --base-dir "$base_dir"
}

map_yaml=$(resolve_asset map_yaml "${IIR_MAP_YAML:-}" \
    'map_server.ros__parameters.yaml_filename' \
    "$nav_maps/c50c-field-20261120.yaml" "$loc_params")
keepout_yaml=$(resolve_asset keepout_yaml "${IIR_KEEPOUT_YAML:-}" \
    'filter_mask_server.ros__parameters.yaml_filename' \
    "$nav_maps/c50c-field-20261120_keepout.yaml" "$nav2_params")
bt_to_pose_xml=$(resolve_asset bt_to_pose_xml "${IIR_BT_TO_POSE_XML:-}" \
    'bt_navigator.ros__parameters.default_nav_to_pose_bt_xml' \
    "$root/Master/ROS/nav2/bt_navigate_to_pose_no_spin_backup.xml" "$nav2_params")
bt_through_poses_xml=$(resolve_asset bt_through_poses_xml "${IIR_BT_THROUGH_POSES_XML:-}" \
    'bt_navigator.ros__parameters.default_nav_through_poses_bt_xml' \
    "$root/Master/ROS/nav2/bt_navigate_through_poses_no_spin_backup.xml" "$nav2_params")
nav_max_speed="${IIR_NAV_MAX_SPEED:-0.12}"
nav_min_turning_radius="${IIR_NAV_MIN_TURNING_RADIUS:-0.0}"

# Fail closed on missing configuration files instead of letting Nav2 start with
# dangling defaults.
# 配置缺失时直接失败，避免 Nav2 带着悬空默认值启动。
for cfg in "$ekf_params" "$loc_params" "$nav2_params" "$map_yaml" \
           "$keepout_yaml" "$bt_to_pose_xml" "$bt_through_poses_xml"; do
    if [ ! -f "$cfg" ]; then
        printf '缺少导航配置文件：%s\n' "$cfg" >&2
        exit 1
    fi
done

set +u
source "$IIR_ROS_SETUP"
source "$IIR_ROS_WS_SETUP"
set -u

cd "$root"

pids=()
cleanup() {
    local sig="${1:-INT}"
    for pid in "${pids[@]}"; do
        if kill -0 "$pid" 2>/dev/null; then
            # Terminate descendants of ros2 launch wrappers before stopping the wrapper itself.
            # 在停止 ros2 launch 包装进程前清理其子进程树，防止残留 amcl/ekf/lidar 进程冲突。
            pkill "-$sig" -P "$pid" 2>/dev/null || true
            kill "-$sig" "$pid" 2>/dev/null || true
        fi
    done
    # Give Nav2/launch nodes up to 2 s for graceful shutdown, then force-kill stragglers
    # so host OTA restarts stay well within the 30 s rollback budget.
    # 最多等待 2 秒让 Nav2/launch 优雅退出，超时即强杀残留子进程以满足 30 秒 OTA 回滚时限。
    local i alive
    for i in $(seq 1 20); do
        alive=0
        for pid in "${pids[@]}"; do
            if kill -0 "$pid" 2>/dev/null; then
                alive=1
                break
            fi
        done
        [ "$alive" -eq 0 ] && break
        sleep 0.1
    done
    for pid in "${pids[@]}"; do
        if kill -0 "$pid" 2>/dev/null; then
            pkill -KILL -P "$pid" 2>/dev/null || true
            kill -KILL "$pid" 2>/dev/null || true
        fi
    done
    wait 2>/dev/null || true
}
trap 'cleanup INT; exit 0' INT TERM

# 1. opi_robot (lidar and fusion).
# 1. 启动 opi_robot（雷达与融合节点）。
robot_launch_args=(
    "lidar_port:=$lidar_port"
    "enable_cmd_vel:=$enable_cmd_vel"
    "body_half_length:=$body_half_length"
    "body_half_width:=$body_half_width"
    "body_center_x:=$body_center_x"

)
ros2 launch opi_robot robot.launch.py "${robot_launch_args[@]}" &
pids+=("$!")

# 2. Static TFs measured for C50C-V4.3 (laser, ultrasonic_front, imu_link).
# 2. 发布 C50C-V4.3 实测静态外参变换（雷达、前置超声波、IMU）。
ros2 run tf2_ros static_transform_publisher \
    --x 0.105 --y 0 --z 0.25 --qx 0 --qy 0 --qz 0 --qw 1 \
    --frame-id base_link --child-frame-id laser &
pids+=("$!")

ros2 run tf2_ros static_transform_publisher \
    --x 0.20 --y 0 --z 0.055 --qx 0 --qy 0 --qz 0 --qw 1 \
    --frame-id base_link --child-frame-id ultrasonic_front &
pids+=("$!")

ros2 run tf2_ros static_transform_publisher \
    --x 0 --y 0 --z 0.05 --qx 0 --qy 0 --qz 0 --qw 1 \
    --frame-id base_link --child-frame-id imu_link &
pids+=("$!")

# 3. EKF odometry fusion node (/odom_candidate + /imu/data_raw -> odom->base_link TF).
# 3. 启动 EKF 里程计融合节点（融合编码器候选里程计与 IMU 角速度）。
ros2 run robot_localization ekf_node --ros-args \
    -r __node:=ekf_filter_node \
    --params-file "$ekf_params" &
pids+=("$!")

# 4. Nav2 localization (map_server + AMCL) and navigation stack (controller/planner/relay).
# 4. 启动 Nav2 定位栈（map_server + AMCL）与导航控制栈（规划/控制/滞回中继）。
ros2 launch "$loc_launch" \
    params_file:="$loc_params" \
    map_yaml:="$map_yaml" \
    use_sim_time:=false \
    autostart:=true &
pids+=("$!")

ros2 launch "$nav_launch" \
    params_file:="$nav2_params" \
    keepout_yaml:="$keepout_yaml" \
    bt_to_pose_xml:="$bt_to_pose_xml" \
    bt_through_poses_xml:="$bt_through_poses_xml" \
    relay_script:="$relay_script" \
    use_sim_time:=false \
    autostart:=true \
    start_relay:=true \
    max_speed:="$nav_max_speed" \
    min_turning_radius:="$nav_min_turning_radius" &
pids+=("$!")

# Exit non-zero if any supervised navigation process exits unexpectedly so systemd restarts the unit.
# 监控子进程存活状态，任意核心子进程异常退出即清理并非零退出以便 systemd 重启恢复。
wait -n "${pids[@]}"
rc=$?
cleanup INT
exit "$rc"
