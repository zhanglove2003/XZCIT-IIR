#!/usr/bin/env bash
set -euo pipefail

release=${1:?release directory required}
tree="$release/tree"
workspace="$tree/Master/ROS/ros2_ws"
test -f /opt/ros/humble/setup.bash
test -f /opt/iir/current/Master/ROS/ros2_ws/install/setup.bash
test -x "$tree/Master/Web-Next/target/aarch64-unknown-linux-musl/release/web_next"
test -x "$release/rockchip/bin/gst-launch-1.0"
test -x /opt/iir/current/third_party/caddy/caddy

set +u
source /opt/ros/humble/setup.bash
source /opt/iir/current/Master/ROS/ros2_ws/install/setup.bash
set -u
if [ "${2:-}" = "--precheck" ]; then
  missing=()
  for package in rclpy sensor_msgs diagnostic_msgs nav_msgs geometry_msgs tf2_ros std_msgs \
      visualization_msgs nav2_msgs std_srvs robot_localization slam_toolbox; do
    if ! ros2 pkg prefix "$package" >/dev/null 2>&1; then missing+=("$package"); fi
  done
  if [ ${#missing[@]} -ne 0 ]; then
    printf 'TARGET_MISSING_ROS_PACKAGES %s\n' "${missing[*]}"
  else
    printf 'ROS dependencies present\n'
  fi
  exit 0
fi
colcon --log-base "$release/colcon-log" build --base-paths "$workspace/src" \
  --packages-select iir_interfaces c50c_odom c50c_uart3 opi_robot iir_vision_rknn iir_interaction iir_navigation \
  --build-base "$workspace/build" --install-base "$workspace/install"

export LD_LIBRARY_PATH="$release/rockchip/sysroot/usr/lib/aarch64-linux-gnu:$release/rockchip/sysroot/lib/aarch64-linux-gnu:$release/rockchip/prefix/lib"
export GST_PLUGIN_SYSTEM_PATH_1_0="$release/rockchip/sysroot/usr/lib/aarch64-linux-gnu/gstreamer-1.0:$release/rockchip/prefix/lib/aarch64-linux-gnu/gstreamer-1.0"
export GST_PLUGIN_SCANNER_1_0="$release/rockchip/sysroot/usr/lib/aarch64-linux-gnu/gstreamer1.0/gstreamer-1.0/gst-plugin-scanner"
export GST_REGISTRY_1_0="$release/gst-registry.bin"
"$release/rockchip/sysroot/usr/bin/gst-inspect-1.0" mpph264enc >/dev/null
set -a
source "$HOME/.config/iir/wp5.env"
if [ -f "$HOME/.config/iir/fleet-https-20261205.env" ]; then
  source "$HOME/.config/iir/fleet-https-20261205.env"
fi
set +a
/opt/iir/current/third_party/caddy/caddy validate --config "$tree/deploy/Caddyfile" --adapter caddyfile >/dev/null
printf '构建和 Rockchip 编码插件检查通过。\n'
