#!/usr/bin/env bash
# Control a single mapping session without starting navigation or the chassis.
set -euo pipefail

runtime_dir="${XDG_RUNTIME_DIR:?}"
exec 8>"$runtime_dir/iir-mapping-control.lock"
flock -x 8
unit=iir-mapping.service

case "${1:-}" in
    status)
        service_state=$(systemctl --user show "$unit" --property=ActiveState --value)
        case "$service_state" in
            active) printf 'recording\n' ;;
            inactive) printf 'idle\n' ;;
            failed) printf 'failed\n' ;;
            activating|deactivating) printf 'busy\n' ;;
            *) printf '无法读取地图录入服务状态：%s\n' "$service_state" >&2; exit 1 ;;
        esac
        ;;
    start)
        if systemctl --user is-active --quiet iir-nav.service; then
            printf '导航服务正在运行，无法开始地图录入\n' >&2
            exit 1
        fi
        if systemctl --user is-active --quiet "$unit"; then
            printf '地图录入已经开始\n' >&2
            exit 1
        fi
        systemctl --user start "$unit" >&2
        printf 'recording\n'
        ;;
    stop)
        if ! systemctl --user is-active --quiet "$unit"; then
            printf '地图录入未运行\n' >&2
            exit 1
        fi
        : "${IIR_ROS_SETUP:?}" "${IIR_ROS_WS_SETUP:?}"
        set +u
        source "$IIR_ROS_SETUP"
        source "$IIR_ROS_WS_SETUP"
        set -u
        mkdir -p "$HOME/maps"
        map_dir=$(mktemp -d "$HOME/maps/recording-$(date +%Y%m%d-%H%M%S)-XXXXXX")
        ros2 run nav2_map_server map_saver_cli -f "$map_dir/map" >&2
        if [[ ! -s "$map_dir/map.yaml" || ! -s "$map_dir/map.pgm" ]]; then
            printf '地图保存不完整：%s\n' "$map_dir" >&2
            exit 1
        fi
        systemctl --user stop "$unit" >&2
        printf '%s\n' "$map_dir/map.yaml"
        ;;
    *)
        printf '用法：%s {status|start|stop}\n' "$0" >&2
        exit 2
        ;;
esac
