# Source from a strict Bash launcher with both setup paths already resolved.
# ROS setup hooks may read unset variables. Restore nounset before launching.
set +u
source "$IIR_ROS_SETUP"
source "$IIR_ROS_WS_SETUP"
set -u
