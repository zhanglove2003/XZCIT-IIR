#!/usr/bin/env bash
set -euo pipefail
: "${IIR_DEPLOY_DIR:?}" "${IIR_PYTHON:?}" "${IIR_MEDIAMTX_BIN:?}" "${IIR_KWS_KEYWORDS:?}"
root=$(cd "$IIR_DEPLOY_DIR/.." && pwd)
# Ensure the shared iir_common package ships with the deployed tree; both Gateway
# and OTA import it via PYTHONPATH=$root/Master. Fail fast if the release bundle
# omitted it, to avoid a runtime ModuleNotFoundError on the board.
# 确认共享 iir_common 随部署树一并发布；Gateway 与 OTA 经 PYTHONPATH=$root/Master
# 导入它。若发布包遗漏则立即失败，避免板端运行期 ModuleNotFoundError。
if [ ! -d "$root/Master/iir_common" ]; then
    printf 'Error: %s/Master/iir_common is missing from the deployment tree\n' "$root" >&2
    exit 1
fi
target_user="${USER:-$(id -un)}"
iir_root="${IIR_OTA_ROOT:-/opt/iir}"
# Verify write permission on /opt/iir (or IIR_OTA_ROOT) so OTA release/model symlinks can switch atomically.
# 校验 /opt/iir（或 IIR_OTA_ROOT）目录写权限，确保 OTA 发布与模型软链可原子切换。
if [ ! -d "$iir_root" ] || [ ! -w "$iir_root" ]; then
    printf 'Error: %s does not exist or is not writable by %s. Run: sudo mkdir -p %s && sudo chown -R %s:%s %s\n' \
        "$iir_root" "$target_user" "$iir_root" "$target_user" "$target_user" "$iir_root" >&2
    exit 1
fi
# Verify current user belongs to the dialout group for /dev/iir_chassis serial access.
# 校验当前用户是否属于 dialout 组，以保证具备 /dev/iir_chassis 底盘串口访问权限。
if ! id -nG "$target_user" | tr ' ' '\n' | grep -qx 'dialout'; then
    printf 'Error: user %s is not in the dialout group. Run: sudo usermod -aG dialout %s (then re-login)\n' \
        "$target_user" "$target_user" >&2
    exit 1
fi
unit_dir="$HOME/.config/systemd/user"
if [ "${IIR_STRICT_FRESH_INSTALL:-0}" = "1" ]; then
    for unit in "$IIR_DEPLOY_DIR"/systemd/*; do
        # Skip the sudo-only system unit; it is not installed into the user dir.
        # 跳过仅需 sudo 安装的系统级单元；它不会装进用户单元目录。
        if [ "$(basename "$unit")" = "iir-rknpu-dbgperm.service" ]; then
            continue
        fi
        test ! -e "$unit_dir/$(basename "$unit")" || {
            printf 'Unit exists: %s\n' "$unit" >&2
            printf 'Repair Python dependencies without reinstalling units: %s\n' \
                "$IIR_DEPLOY_DIR/install-python-deps.sh" >&2
            exit 1
        }
    done
fi
test "$($IIR_MEDIAMTX_BIN --version)" = v1.11.3
# The OTA agent runs as the login user and cannot create /var/lib/iir-ota; pre-create
# its state dirs in a user-writable location so iir-ota-agent can start (port 8090).
# OTA agent 以登录用户运行，无法创建 /var/lib/iir-ota；预建用户可写的状态目录，保证 agent(8090) 能启动。
mkdir -p "$HOME/.cache/iir-ota/packages" "$HOME/.cache/iir-ota/work"
venv_dir=$(dirname "$(dirname "$IIR_PYTHON")")
if [ ! -x "$IIR_PYTHON" ]; then
    python3 -m venv "$venv_dir"
else
    printf 'Reusing existing virtual environment: %s\n' "$venv_dir" >&2
fi
bash "$IIR_DEPLOY_DIR/install-python-deps.sh"
# Compile-check the BLE provisioning package so a syntax error fails deployment
# instead of only surfacing when iir-ble-prov.service starts.
# 对 BLE 配网包做编译检查，使语法错误在部署阶段失败，而不是等到
# iir-ble-prov.service 启动时才暴露。
python3 -m compileall -q "$root/Master/BLE"
"$IIR_PYTHON" -m pip install --index-url "${IIR_PIP_INDEX_URL:-https://pypi.tuna.tsinghua.edu.cn/simple}" aiohttp numpy sherpa-onnx piper-tts "$root/Master/ROS/ros2_ws/src/iir_interaction"
# piper-tts' console script has gone missing from the venv while the package
# stayed installed (seen on the board); the audio service spawns `piper` by name,
# so guarantee the wrapper exists next to the interpreter.
# 板端出现过 piper-tts 包在、入口脚本却丢失的情况；音频服务按名字调用 piper，
# 因此在此确保解释器旁一定有该包装脚本。
install -D -m 0755 "$IIR_DEPLOY_DIR/piper.sh" "$(dirname "$IIR_PYTHON")/piper"
: "${IIR_ROS_SETUP:?}"
set +u
source "$IIR_ROS_SETUP"
set -u
colcon build --base-paths "$root/Master/ROS/ros2_ws/src" --packages-select iir_interfaces c50c_odom c50c_uart3 opi_robot iir_vision_rknn iir_interaction iir_navigation --build-base "$root/Master/ROS/ros2_ws/build" --install-base "$root/Master/ROS/ros2_ws/install"
prebuilt_web="$root/Master/Web-Next/target/aarch64-unknown-linux-musl/release/web_next"
if command -v cargo >/dev/null 2>&1; then
    cargo build --offline --release --manifest-path "$root/Master/Web-Next/Cargo.toml"
elif [ -x "$prebuilt_web" ] || { [ -n "${IIR_WEB_BIN:-}" ] && [ -x "${IIR_WEB_BIN}" ]; }; then
    printf 'cargo not installed on target; using prebuilt web_next binary\n' >&2
else
    printf 'Error: neither cargo nor a prebuilt web_next binary is available\n' >&2
    exit 1
fi
bash "$IIR_DEPLOY_DIR/install-keywords.sh" "$IIR_DEPLOY_DIR/kws/keywords.txt" "$IIR_KWS_KEYWORDS"
# Install the libpulse client policy that keeps autospawn off; without it any
# client can bring back a competing PulseAudio daemon and break iir-pulse again.
# 安装 libpulse 客户端策略以禁用 autospawn；否则任何客户端都可能重新拉起竞争实例，再次破坏 iir-pulse。
install -D -m 0644 "$IIR_DEPLOY_DIR/pulse-client.conf" "$HOME/.config/pulse/client.conf"
mkdir -p "$unit_dir"
for unit in "$IIR_DEPLOY_DIR"/systemd/*; do
    # iir-rknpu-dbgperm.service is a system-level unit (needs sudo; see its header);
    # do not copy it into the user unit directory.
    # iir-rknpu-dbgperm.service 是系统级单元（需 sudo，见其文件头），不复制到用户单元目录。
    if [ "$(basename "$unit")" = "iir-rknpu-dbgperm.service" ]; then
        continue
    fi
    cp -n "$unit" "$unit_dir/"
done
systemctl --user daemon-reload
# The stock user-level PulseAudio (pulseaudio.socket/service) autospawns on the
# shared runtime socket and makes iir-pulse exit 1; disable it so the private
# daemon is the single owner of the runtime socket.
# 发行版用户级 PulseAudio（pulseaudio.socket/service）会在共享运行时 socket 上自动拉起，
# 导致 iir-pulse 以 1 退出；禁用它，让私有守护独占运行时 socket。
systemctl --user disable --now pulseaudio.socket pulseaudio.service 2>/dev/null || true
# Disable conflicting legacy single-stack units so iir-* services keep exclusive hardware and ROS node ownership.
# 禁用冲突的旧版单机服务，防止与 iir-* 栈抢占串口/雷达并造成重复节点与 CPU/TF 异常。
for legacy_unit in \
    c50c-chassis.service \
    c50c-ekf.service \
    c50c-localization.service \
    c50c-nav2.service \
    c50c-web-bridge.service \
    c50c-web-next.service \
    c50c-bootguard.service \
    opi-robot.service \
    dds-watchdog.service \
    iir-stage4-nav-state.service; do
    systemctl --user disable --now "$legacy_unit" 2>/dev/null || true
done
systemctl --user disable --now c50c-monitor.timer 2>/dev/null || true
# Enable iir-ota-agent.service independently so it remains reachable outside iir.target.
# 独立启用并启动 iir-ota-agent.service，确保其完全独立于 iir.target 保持在线。
systemctl --user enable --now iir-ota-agent.service
# Enable the core resident services so a fresh install starts the web/media stack
# without waiting for an explicit iir.target activation; enable only (no --now) and
# tolerate per-unit failure so missing peripherals never abort the install.
# 显式启用核心常驻服务，使首装无需等待 iir.target 激活即可启动 Web/媒体栈；
# 仅 enable（不 --now）且单条失败容错，避免外设缺失中断安装。
systemctl --user enable iir-gateway.service iir-web.service iir-web-bridge.service iir-https.service iir-mediamtx.service || true
for wav in "$IIR_DEPLOY_DIR"/sounds/*.wav; do
    install -D -m 0644 "$wav" "$HOME/.local/share/iir/$(basename "$wav")"
done
install -D -m 0755 "$IIR_DEPLOY_DIR/boot-selfcheck.sh" "$HOME/.local/bin/iir-boot-selfcheck.sh"
systemctl --user enable iir-boot-greeting.service
# Check systemd --user linger for cold-boot startup without interactive login; try enabling or print sudo hint.
# 检查 systemd --user linger 状态以确保无登录冷启动；未开启时尝试开启或输出 sudo 开启提示。
linger_state=$(loginctl show-user "$target_user" -p Linger 2>/dev/null | awk -F= '/^Linger=/{print $2}' || true)
if [ "$linger_state" != "yes" ]; then
    if ! loginctl enable-linger "$target_user" 2>/dev/null; then
        printf 'Warning: systemd --user linger is not enabled for %s; run: sudo loginctl enable-linger %s\n' \
            "$target_user" "$target_user" >&2
    fi
fi
# Enable mDNS (avahi) so <hostname>.local resolves even after DHCP/IP changes;
# tolerate failure (missing hostname or no systemd) without aborting install.
# 启用 mDNS（avahi），使 <hostname>.local 在 DHCP/IP 变化后仍可解析；
# 失败容错（hostname 未设或无 systemd），不中断安装。
systemctl enable --now avahi-daemon 2>/dev/null || sudo systemctl enable --now avahi-daemon 2>/dev/null || true
printf '%s\n' 'iir-ota-agent.service enabled independently. Review wp5.env and enable iir.target explicitly.'
