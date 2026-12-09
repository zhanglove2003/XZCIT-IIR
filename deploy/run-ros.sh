#!/usr/bin/env bash
set -euo pipefail
: "${IIR_ROS_SETUP:?}" "${IIR_ROS_WS_SETUP:?}"
source "$(dirname -- "${BASH_SOURCE[0]}")/ros-environment.sh"
exec ros2 run iir_interaction interaction_node
