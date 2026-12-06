#!/usr/bin/env bash
set -euo pipefail
: "${IIR_ASR_SOURCE:?}" "${IIR_AUDIO_SINK:?}" "${PULSE_SERVER:?}"
pactl=${IIR_PACTL:-pactl}
systemctl=${IIR_SYSTEMCTL:-systemctl}
umask 077

has_source() {
    "$pactl" list short sources | awk -v name="$1" '$2 == name {found=1} END {exit !found}'
}

has_sink() {
    "$pactl" list short sinks | awk -v name="$1" '$2 == name {found=1} END {exit !found}'
}

# Echo cancellation runs inside the microphone module: the FY-SP702 dual-mic board
# has its ACE+/ACE- reference wired to the speaker amplifier, so the USB stream is
# already echo-cancelled before PulseAudio sees it. A software echo canceler must
# not be stacked on top: on this board the PulseAudio WebRTC module measured 0 dB
# of suppression and its AGC added ~10 dB of makeup gain, which made the far end
# hear its own voice louder instead of quieter.
# 回声消除在麦克风模块内部完成：FY-SP702 双麦板的 ACE± 参考已接到喇叭功放，
# PulseAudio 拿到的 USB 流本身已经消过回声。不能再叠软件回声消除：板端实测
# PulseAudio 的 WebRTC 模块 0 dB 抑制，AGC 还多出约 10 dB 提升，让对端更响地听见自己。
#
# The speaker is wired to the codec's headphone output on this board (the speaker
# path is silent even with Speaker/OUT switches on), and PulseAudio persists a
# muted sink across restarts, so playback must be made audible explicitly.
# 这块板子上的喇叭接在编解码器的耳机输出（音箱通路即使打开 Speaker/OUT 也不响），
# 且 PulseAudio 会把静音状态跨重启保留，因此必须显式把播放端恢复成可出声。
prepare() {
    has_source "$IIR_ASR_SOURCE" || return 1
    has_sink "$IIR_AUDIO_SINK" || return 1
    "$pactl" set-sink-mute "$IIR_AUDIO_SINK" 0 || return 1
    if [ -n "${IIR_AUDIO_PORT:-}" ]; then
        "$pactl" set-sink-port "$IIR_AUDIO_SINK" "$IIR_AUDIO_PORT" || return 1
    fi
}

# The sources the recorder streams are actually attached to. A running parec
# stream does not fail when its source disappears: PulseAudio moves it to the
# default source, so ASR keeps transcribing from a device the deployment no
# longer controls. parec is a symlink to pacat, so PulseAudio reports the client
# as "pacat".
# 录制流实际挂在哪些源上。源消失时正在运行的 parec 不会报错，PulseAudio 会把流挪到
# 默认源上，识别继续但用的已经不是部署所管理的设备。parec 是 pacat 的符号链接，
# PulseAudio 里客户端名报的是 pacat。
recorder_sources() {
    local clients
    clients=$("$pactl" list short clients 2>/dev/null |
              awk '$3 == "pacat" || $3 == "parec" {print $1}' || true)
    [ -n "$clients" ] || return 1
    "$pactl" list short source-outputs 2>/dev/null |
        awk -v clients=" $clients " 'index(clients, " " $3 " ") {print $2}' || true
}

check() {
    local want current
    check_reason=
    if ! has_source "$IIR_ASR_SOURCE"; then
        check_reason="microphone source $IIR_ASR_SOURCE is missing"
        echo "aec: $check_reason" >&2
        return 0
    fi
    want=$("$pactl" list short sources | awk -v name="$IIR_ASR_SOURCE" '$2 == name {print $1; exit}')
    current=$(recorder_sources || true)
    if [ -z "$current" ]; then
        check_reason="no recorder is attached to $IIR_ASR_SOURCE"
    elif printf '%s\n' "$current" | awk -v want="$want" '$1 != want {found=1} END {exit !found}'; then
        check_reason="recorder is on source $(printf '%s' "$current" | tr '\n' ' ')instead of $IIR_ASR_SOURCE ($want)"
    fi
    [ -z "$check_reason" ] || echo "aec: $check_reason" >&2
}

# Runs continuously; the optional round count bounds the loop so tests leave no
# stray process behind. A restart is only issued on the second consecutive bad
# round: PulseAudio reports transient gaps while a stream is being moved, and
# reacting to those would restart ASR every check interval.
# 常驻运行；可选的轮数参数用于限制循环次数，便于测试时不留下残留进程。
# 只在连续两轮都异常时才重启：PulseAudio 在挪流的过程中会短暂报出空洞，若据此动作
# 就会每个检查周期都重启一次 ASR。
watch() {
    local rounds=${1:-0} round=0 strikes=0 reason=
    while :; do
        round=$((round + 1))
        check
        if [ -n "$check_reason" ]; then
            if [ "$check_reason" = "$reason" ]; then
                strikes=$((strikes + 1))
            else
                strikes=1
                reason=$check_reason
            fi
            if [ "$strikes" -ge 2 ]; then
                echo "aec: $reason, restarting asr to reattach parec" >&2
                "$systemctl" --user restart iir-asr.service || true
                strikes=0
                reason=
            fi
        else
            strikes=0
            reason=
        fi
        if [ "$rounds" -ne 0 ] && [ "$round" -ge "$rounds" ]; then
            break
        fi
        sleep "${IIR_AEC_CHECK_SECONDS:-15}"
    done
}

case "${1:?}" in
  init) prepare; "$pactl" set-source-mute "$IIR_ASR_SOURCE" 0 ;;
  start) prepare ;;
  watch) watch "${2:-0}" ;;
  stop) exit 0 ;;
  *) exit 2 ;;
esac
