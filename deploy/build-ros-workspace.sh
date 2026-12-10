#!/usr/bin/env bash
set -euo pipefail

# The installer and fleet stage build the same deployment packages.
# 装机和车队部署构建相同的一组发布包。
workspace=${1:?ROS workspace required}
shift
exec colcon "$@" build --base-paths "$workspace/src" \
    --packages-select iir_interfaces iir_lidar_geometry c50c_odom c50c_uart3 opi_robot \
        iir_vision_rknn iir_interaction iir_navigation \
    --build-base "$workspace/build" --install-base "$workspace/install"
