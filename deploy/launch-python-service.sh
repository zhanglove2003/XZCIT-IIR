# Sourced by the systemd launchers with a package, environment and original arguments.
# systemd 启动脚本传入包名、环境类型和原始参数后加载本文件。
iir_service_package=$1
iir_service_environment=$2
shift 2

: "${IIR_DEPLOY_DIR:?}" "${IIR_PYTHON:?}"
if [[ $iir_service_environment == ros ]]; then
    : "${IIR_ROS_SETUP:?}" "${IIR_ROS_WS_SETUP:?}"
    launcher_dir=$(cd "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
fi
root=$(cd "$IIR_DEPLOY_DIR/.." && pwd)
cd "$root/Master/$iir_service_package"
if [[ $iir_service_environment == ros ]]; then
    source "$launcher_dir/ros-environment.sh"
fi

# Prepend the shared package after ROS has established its Python paths.
# ROS 初始化完成后，再加上可导入共享包的路径。
export PYTHONPATH="$root/Master:${PYTHONPATH:-}"
exec "$IIR_PYTHON" -m "$iir_service_package.app"
