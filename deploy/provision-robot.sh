#!/usr/bin/env bash
# First-boot provisioning wizard for a new robot board, driven by the USB offline
# bundle produced by deploy/export-usb-bundle.sh.
# 新车整机首装向导：读取母机导出的 U 盘离线包，完成 6 步安装。
#
# Six fixed steps: precheck -> hostname -> network -> secrets_tls ->
# peripherals_firmware -> install_health.
# 六步固定顺序：预检 -> 主机名 -> 网络 -> 密钥与 TLS -> 外设与固件 -> 安装与健康检查。
set -euo pipefail

readonly PROG=${0##*/}
readonly STEP_ORDER=(precheck hostname network secrets_tls peripherals_firmware install_health)
readonly PRECHECK_ITEMS=(bundle dialout disk usb_serial usb_lidar usb_camera usb_audio)
readonly CONFIG_KEYS=(hostname wifi_ssid wifi_password wifi_band ip_mode static_ip gateway dns admin_password asr_source flash_firmware)

BUNDLE_DIR=""
NON_INTERACTIVE=0
DRY_RUN=0
CONFIG_FILE=""
ROOT="${IIR_OTA_ROOT:-/opt/iir}"
STATE_DIR=""
CONFIG_DIR=""
SKIP_SYSTEMD=0
SKIP_FLASH=0

MANIFEST_PATH=""
REL_VER=""
RELEASE_TREE=""
VENV_REL=""
WHEELHOUSE_REL=""
MEDIAMTX_REL=""
CADDY_REL=""
MODELS_REL=""
FIRMWARE_REL=""

declare -A CFG=()

HOSTNAME_VAL=""
WIFI_SSID=""
WIFI_PASSWORD=""
WIFI_BAND="auto"
IP_MODE="dhcp"
STATIC_IP=""
GATEWAY=""
DNS=""
ADMIN_PASSWORD=""
ASR_SOURCE=""
FLASH_FIRMWARE="no"

ADMIN_HASH=""
ADMIN_TOKEN=""
INTERACTION_TOKEN=""
MEDIA_AUTH_SECRET=""
BRIDGE_TOKEN=""
TLS_CERT=""
TLS_KEY=""

# Peripheral probe results captured by step_precheck and consumed by install_health
# to decide whether a failing health gate is fatal (hardware wired) or degradable.
# 预检记录的外设探测结果，供 install_health 判断健康门控失败是致命还是可降级。
PB_SERIAL_OK=0
PB_LIDAR_OK=0

log() { printf '[%s] %s\n' "$PROG" "$*"; }
warn() { printf '[%s] WARN: %s\n' "$PROG" "$*" >&2; }
err() { printf '[%s] ERROR: %s\n' "$PROG" "$*" >&2; }

die() {
    local code=$1
    shift
    err "$*"
    exit "$code"
}

usage() {
    cat <<EOF
Usage: $PROG [--bundle-dir DIR] [--non-interactive] [--dry-run]
              [--config FILE] [--root DIR] [--state-dir DIR]
              [--config-dir DIR] [--skip-systemd] [--skip-flash] [--help]

  --bundle-dir DIR       USB bundle root containing manifest.json (required).
  --non-interactive      Never call whiptail; read all values from --config or
                         IIR_PROVISION_<KEY> environment variables.
  --dry-run              Read-only prechecks, print the plan and a redacted
                         wp5.env preview. No system-changing command is run.
  --config FILE          key=value file (UTF-8). Supported keys:
                         hostname, wifi_ssid, wifi_password, wifi_band,
                         ip_mode, static_ip, gateway, dns, admin_password,
                         asr_source, flash_firmware.
  --root DIR             Install root (default: \${IIR_OTA_ROOT:-/opt/iir}).
  --state-dir DIR        Shared state dir (default: <root>/shared/state).
  --config-dir DIR       Config dir (default: \${XDG_CONFIG_HOME:-\$HOME/.config}/iir).
  --skip-systemd         Skip install.sh/health.sh (systemd units); bundle tree,
                         venv, models and current symlink are still prepared.
  --skip-flash           Never flash firmware, regardless of flash_firmware.
  --help                 Show this help.

Exit codes: 0 success; 1 bundle/manifest missing or invalid (any mode);
            2 invalid arguments or missing/invalid --config value.
EOF
}

parse_args() {
    while [ $# -gt 0 ]; do
        case "$1" in
            --bundle-dir|--bundle-dir=*)
                if [ "$1" = "--bundle-dir" ]; then
                    [ $# -ge 2 ] || die 2 "--bundle-dir requires a value"
                    BUNDLE_DIR=$2
                    shift 2
                else
                    BUNDLE_DIR=${1#*=}
                    shift
                fi
                ;;
            --non-interactive)
                NON_INTERACTIVE=1
                shift
                ;;
            --dry-run)
                DRY_RUN=1
                shift
                ;;
            --config|--config=*)
                if [ "$1" = "--config" ]; then
                    [ $# -ge 2 ] || die 2 "--config requires a value"
                    CONFIG_FILE=$2
                    shift 2
                else
                    CONFIG_FILE=${1#*=}
                    shift
                fi
                ;;
            --root|--root=*)
                if [ "$1" = "--root" ]; then
                    [ $# -ge 2 ] || die 2 "--root requires a value"
                    ROOT=$2
                    shift 2
                else
                    ROOT=${1#*=}
                    shift
                fi
                ;;
            --state-dir|--state-dir=*)
                if [ "$1" = "--state-dir" ]; then
                    [ $# -ge 2 ] || die 2 "--state-dir requires a value"
                    STATE_DIR=$2
                    shift 2
                else
                    STATE_DIR=${1#*=}
                    shift
                fi
                ;;
            --config-dir|--config-dir=*)
                if [ "$1" = "--config-dir" ]; then
                    [ $# -ge 2 ] || die 2 "--config-dir requires a value"
                    CONFIG_DIR=$2
                    shift 2
                else
                    CONFIG_DIR=${1#*=}
                    shift
                fi
                ;;
            --skip-systemd)
                SKIP_SYSTEMD=1
                shift
                ;;
            --skip-flash)
                SKIP_FLASH=1
                shift
                ;;
            --help|-h)
                usage
                exit 0
                ;;
            *)
                die 2 "unknown argument: $1 (see --help)"
                ;;
        esac
    done

    [ -n "$ROOT" ] || die 2 "--root must not be empty"
    [ -n "$STATE_DIR" ] || STATE_DIR="$ROOT/shared/state"
    if [ -z "$CONFIG_DIR" ]; then
        CONFIG_DIR="${XDG_CONFIG_HOME:-${HOME:-/root}/.config}/iir"
    fi
}

config_key_is_supported() {
    local key=$1 candidate
    for candidate in "${CONFIG_KEYS[@]}"; do
        [ "$candidate" = "$key" ] && return 0
    done
    return 1
}

load_config() {
    [ -n "$CONFIG_FILE" ] || return 0
    [ -f "$CONFIG_FILE" ] || die 2 "config file not found: $CONFIG_FILE"

    local line_no=0 key value
    while IFS= read -r line || [ -n "$line" ]; do
        line_no=$((line_no + 1))
        line=${line%$'\r'}
        case "$line" in
            ''|'#'*) continue ;;
        esac
        case "$line" in
            *=*) ;;
            *) die 2 "config line $line_no is not key=value" ;;
        esac
        key=${line%%=*}
        value=${line#*=}
        key=${key//[[:space:]]/}
        [ -n "$key" ] || die 2 "config line $line_no has an empty key"
        config_key_is_supported "$key" || die 2 "unsupported config key: $key"
        CFG["$key"]=$value
    done < "$CONFIG_FILE"
}

# Resolution order: --config value, then IIR_PROVISION_<KEY>, then default.
# 取值顺序：--config 值，其次 IIR_PROVISION_<KEY> 环境变量，最后默认值。
cfg() {
    local key=$1 default=$2 env_name
    if [ -n "${CFG[$key]+set}" ]; then
        printf '%s' "${CFG[$key]}"
        return 0
    fi
    env_name="IIR_PROVISION_${key^^}"
    if [ -n "${!env_name-}" ]; then
        printf '%s' "${!env_name}"
        return 0
    fi
    printf '%s' "$default"
}

validate_config() {
    case "$(cfg wifi_band auto)" in
        auto|2.4|5) ;;
        *) die 2 "wifi_band must be one of: 2.4, 5, auto" ;;
    esac
    case "$(cfg ip_mode dhcp)" in
        dhcp|static) ;;
        *) die 2 "ip_mode must be one of: dhcp, static" ;;
    esac
    case "$(cfg flash_firmware no)" in
        yes|no) ;;
        *) die 2 "flash_firmware must be one of: yes, no" ;;
    esac
}

resolve_values() {
    HOSTNAME_VAL=$(cfg hostname "")
    WIFI_SSID=$(cfg wifi_ssid "")
    WIFI_PASSWORD=$(cfg wifi_password "")
    WIFI_BAND=$(cfg wifi_band auto)
    IP_MODE=$(cfg ip_mode dhcp)
    STATIC_IP=$(cfg static_ip "")
    GATEWAY=$(cfg gateway "")
    DNS=$(cfg dns "")
    ADMIN_PASSWORD=$(cfg admin_password "")
    ASR_SOURCE=$(cfg asr_source "")
    FLASH_FIRMWARE=$(cfg flash_firmware no)
    if [ "$SKIP_FLASH" -eq 1 ]; then
        FLASH_FIRMWARE=no
    fi
    [ -n "$ASR_SOURCE" ] || ASR_SOURCE=$(detect_asr_source || true)
}

require_values() {
    [ -n "$HOSTNAME_VAL" ] || die 2 "missing required config value: hostname"
    [ -n "$ADMIN_PASSWORD" ] || die 2 "missing required config value: admin_password"
    if [ "$IP_MODE" = "static" ]; then
        [ -n "$STATIC_IP" ] || die 2 "missing required config value: static_ip"
    fi
}

# --- bundle -----------------------------------------------------------------

validate_bundle() {
    [ -n "$BUNDLE_DIR" ] || die 1 "no bundle directory given (--bundle-dir)"

    if ! BUNDLE_DIR=$(cd "$BUNDLE_DIR" 2>/dev/null && pwd); then
        die 1 "bundle directory is not accessible: $BUNDLE_DIR"
    fi
    MANIFEST_PATH="$BUNDLE_DIR/manifest.json"
    [ -f "$MANIFEST_PATH" ] || die 1 "bundle manifest missing: $MANIFEST_PATH"

    local fields
    if ! fields=$(python3 - "$MANIFEST_PATH" <<'PY'
import json
import sys

try:
    with open(sys.argv[1], encoding="utf-8") as fh:
        doc = json.load(fh)
except (OSError, ValueError) as exc:
    raise SystemExit(f"unreadable manifest: {exc}")

if not isinstance(doc, dict):
    raise SystemExit("manifest root must be an object")
if doc.get("schema_version") != 1 or doc.get("bundle_format") != "iir-usb-bundle":
    raise SystemExit("manifest schema_version/bundle_format mismatch")

version = doc.get("release_version")
if not isinstance(version, str) or not version:
    raise SystemExit("manifest release_version missing")

entries = doc.get("entries", {})
if not isinstance(entries, dict):
    raise SystemExit("manifest entries must be an object")
required = ("release_tree", "mediamtx_bin", "caddy_bin", "voice_models", "firmware")
out = {}
for key in required:
    value = entries.get(key)
    if not isinstance(value, str) or not value:
        raise SystemExit(f"manifest entries.{key} missing")
    out[key] = value
for key in ("venv", "wheelhouse"):
    value = entries.get(key, "")
    if not isinstance(value, str):
        raise SystemExit(f"manifest entries.{key} is not a string")
    out[key] = value
for value in out.values():
    if value.startswith("/") or ".." in value.split("/"):
        raise SystemExit("manifest entry path escapes the bundle root")
fields = [version] + [out[k] for k in
           ("release_tree", "venv", "wheelhouse", "mediamtx_bin", "caddy_bin",
            "voice_models", "firmware")]
for value in fields:
    if "|" in value:
        raise SystemExit("manifest entry contains an unsupported '|' character")
print("|".join(fields))
PY
); then
        die 1 "invalid bundle manifest: $MANIFEST_PATH"
    fi
    IFS='|' read -r REL_VER RELEASE_TREE VENV_REL WHEELHOUSE_REL \
        MEDIAMTX_REL CADDY_REL MODELS_REL FIRMWARE_REL <<<"$fields"

    [ -d "$BUNDLE_DIR/$RELEASE_TREE" ] || die 1 "bundle entry missing: $RELEASE_TREE"
    [ -f "$BUNDLE_DIR/$MEDIAMTX_REL" ] || die 1 "bundle entry missing: $MEDIAMTX_REL"
    [ -f "$BUNDLE_DIR/$CADDY_REL" ] || die 1 "bundle entry missing: $CADDY_REL"
    [ -d "$BUNDLE_DIR/$MODELS_REL" ] || die 1 "bundle entry missing: $MODELS_REL"
    [ -f "$BUNDLE_DIR/$FIRMWARE_REL" ] || die 1 "bundle entry missing: $FIRMWARE_REL"

    # venv wins; wheelhouse is the only fallback (C-BUNDLE@1).
    # venv 优先；仅当其缺失时才要求 wheelhouse（C-BUNDLE@1）。
    if [ -n "$VENV_REL" ] && [ -d "$BUNDLE_DIR/$VENV_REL" ]; then
        :
    elif [ -n "$WHEELHOUSE_REL" ] && [ -d "$BUNDLE_DIR/$WHEELHOUSE_REL" ]; then
        VENV_REL=""
    else
        die 1 "bundle provides neither a venv directory nor a wheelhouse"
    fi
}

# --- prechecks --------------------------------------------------------------

first_glob() {
    local pattern match
    for pattern in "$@"; do
        match=$(compgen -G "$pattern" | sort | head -n 1 || true)
        if [ -n "$match" ]; then
            printf '%s' "$match"
            return 0
        fi
    done
    return 1
}

detect_asr_source() {
    local source
    source=$(pactl list short sources 2>/dev/null |
        awk '$2 ~ /usb-/ && $2 !~ /monitor/ {print $2; exit}') || true
    if [ -z "$source" ]; then
        source=$(pactl list short sources 2>/dev/null |
            awk '$2 !~ /monitor/ {print $2; exit}') || true
    fi
    printf '%s' "$source"
}

report_precheck() {
    local status=$1 item=$2 detail=$3
    printf '%-4s %-11s %s\n' "$status" "$item" "$detail"
}

run_prechecks() {
    report_precheck PASS bundle "valid ($MANIFEST_PATH, release $REL_VER)"

    local user_name=${USER:-$(id -un)}
    if id -nG "$user_name" 2>/dev/null | tr ' ' '\n' | grep -qx dialout; then
        report_precheck PASS dialout "user $user_name is in dialout"
    else
        report_precheck WARN dialout "user $user_name is not in dialout (sudo usermod -aG dialout $user_name)"
    fi

    local probe_dir=$ROOT
    while [ ! -d "$probe_dir" ] && [ "$probe_dir" != "/" ]; do
        probe_dir=$(dirname "$probe_dir")
    done
    local free_kb
    free_kb=$(df -Pk "$probe_dir" 2>/dev/null | awk 'NR==2{print $4}')
    if [ -n "$free_kb" ] && [ "$free_kb" -ge 2097152 ] 2>/dev/null; then
        report_precheck PASS disk "$((free_kb / 1024)) MiB free on $probe_dir"
    else
        report_precheck WARN disk "less than 2 GiB free on $probe_dir"
    fi

    local dev
    if dev=$(first_glob '/dev/iir_chassis' '/dev/ttyUSB*' '/dev/ttyACM*'); then
        PB_SERIAL_OK=1
        report_precheck PASS usb_serial "$dev"
    else
        PB_SERIAL_OK=0
        report_precheck WARN usb_serial "no serial adapter detected"
    fi

    if dev=$(first_glob '/dev/iir_lidar'); then
        PB_LIDAR_OK=1
        report_precheck PASS usb_lidar "$dev"
    elif command -v lsusb >/dev/null 2>&1 &&
        lsusb 2>/dev/null | grep -qiE 'cp210|ch34|ftdi|uart'; then
        PB_LIDAR_OK=1
        report_precheck PASS usb_lidar "USB-UART lidar adapter present"
    else
        PB_LIDAR_OK=0
        report_precheck WARN usb_lidar "no lidar adapter detected"
    fi

    if dev=$(first_glob '/dev/iir_camera' '/dev/video*'); then
        report_precheck PASS usb_camera "$dev"
    else
        report_precheck WARN usb_camera "no camera device detected"
    fi

    if [ -e /dev/snd ] || { command -v pactl >/dev/null 2>&1 &&
        pactl list short sources 2>/dev/null | grep -qi 'usb'; }; then
        report_precheck PASS usb_audio "audio capture device present"
    else
        report_precheck WARN usb_audio "no USB audio capture device detected"
    fi
}

# --- helpers ----------------------------------------------------------------

generate_token() {
    if command -v openssl >/dev/null 2>&1; then
        openssl rand -hex 32
    elif command -v python3 >/dev/null 2>&1; then
        python3 -c 'import secrets; print(secrets.token_hex(32))'
    else
        die 2 "neither openssl nor python3 is available for token generation"
    fi
}

hash_password() {
    local password=$1
    if command -v sha256sum >/dev/null 2>&1; then
        printf '%s' "$password" | sha256sum | awk '{print $1}'
    elif command -v shasum >/dev/null 2>&1; then
        printf '%s' "$password" | shasum -a 256 | awk '{print $1}'
    elif command -v python3 >/dev/null 2>&1; then
        printf '%s' "$password" |
            python3 -c 'import hashlib, sys; print(hashlib.sha256(sys.stdin.buffer.read()).hexdigest())'
    else
        die 2 "no sha256 tool available (sha256sum, shasum or python3)"
    fi
}

emit_wp5_env() {
    local redact=${1:-plain}
    local admin_token=$ADMIN_TOKEN interaction_token=$INTERACTION_TOKEN
    local media_secret=$MEDIA_AUTH_SECRET bridge_token=$BRIDGE_TOKEN
    local admin_hash=${ADMIN_HASH:-<unset>}

    if [ "$redact" = "redacted" ]; then
        admin_token='<redacted>'
        interaction_token='<redacted>'
        media_secret='<redacted>'
        bridge_token='<redacted>'
        # Show that a hash would be computed, never the plaintext password.
        # 仅表明将会计算哈希，绝不输出明文密码。
        if [ -n "$ADMIN_PASSWORD" ]; then
            admin_hash='<sha256-computed>'
        fi
    fi

    printf '%s\n' \
        "IIR_DEPLOY_DIR=$ROOT/current/deploy" \
        "IIR_PYTHON=$ROOT/current/venv/bin/python" \
        "IIR_MEDIAMTX_BIN=$ROOT/current/third_party/mediamtx/mediamtx" \
        "IIR_MEDIAMTX_CONFIG=$CONFIG_DIR/mediamtx.json" \
        "IIR_CAMERA_UPSTREAM=${IIR_CAMERA_UPSTREAM:-}" \
        "IIR_RTSP_BASE=${IIR_RTSP_BASE:-rtsp://127.0.0.1:8554}" \
        "IIR_MEDIAMTX_HTTP_BASE=${IIR_MEDIAMTX_HTTP_BASE:-http://127.0.0.1:8889}" \
        "IIR_WEB_BIN=$ROOT/current/Master/Web-Next/target/aarch64-unknown-linux-musl/release/web_next" \
        "IIR_WEB_BRIDGE=${IIR_WEB_BRIDGE:-}" \
        "IIR_LAN_DOMAIN=${IIR_LAN_DOMAIN:-${HOSTNAME_VAL}}" \
        "IIR_WEB_ORIGIN=${IIR_WEB_ORIGIN:-https://${HOSTNAME_VAL}:8443}" \
        "IIR_CADDY_BIN=$ROOT/current/third_party/caddy/caddy" \
        "IIR_KWS_KEYWORDS=$CONFIG_DIR/kws/keywords.txt" \
        "IIR_ROS_SETUP=${IIR_ROS_SETUP:-/opt/ros/humble/setup.bash}" \
        "IIR_ROS_WS_SETUP=${IIR_ROS_WS_SETUP:-$ROOT/current/Master/ROS/ros2_ws/install/setup.bash}" \
        "IIR_OTA_ROOT=$ROOT" \
        "IIR_OTA_PACKAGE_DIR=$HOME/.cache/iir-ota/packages" \
        "IIR_OTA_WORK_DIR=$HOME/.cache/iir-ota/work" \
        "IIR_ASR_SOURCE=$ASR_SOURCE" \
        "IIR_TLS_CERT=$TLS_CERT" \
        "IIR_TLS_KEY=$TLS_KEY" \
        "IIR_ADMIN_TOKEN=$admin_token" \
        "IIR_INTERACTION_TOKEN=$interaction_token" \
        "IIR_MEDIA_AUTH_SECRET=$media_secret" \
        "OPI_WEB_PASSWORD_SHA256=$admin_hash" \
        "OPI_BRIDGE_TOKEN=$bridge_token"
}

write_wp5_env() {
    mkdir -p "$CONFIG_DIR" || die 1 "cannot create config dir: $CONFIG_DIR"
    local target="$CONFIG_DIR/wp5.env"
    local stamp tmp
    stamp=$(date -u +%Y%m%dT%H%M%SZ)
    if [ -e "$target" ]; then
        cp -p "$target" "$target.bak.$stamp" || die 1 "cannot back up $target"
        log "backed up existing wp5.env to $target.bak.$stamp"
    fi

    tmp="$target.tmp"
    (umask 077 && : >"$tmp") || die 1 "cannot create $tmp"
    chmod 0600 "$tmp" || die 1 "cannot chmod 0600 $tmp"
    emit_wp5_env plain >"$tmp" || die 1 "cannot write $tmp"
    chmod 0600 "$tmp" || die 1 "cannot chmod 0600 $tmp"
    mv -f "$tmp" "$target" || die 1 "cannot atomically replace $target"
    log "wrote $target (0600)"
}

detect_device() {
    local name=$1
    shift
    first_glob "/dev/iir_$name" "$@"
}

# --- steps ------------------------------------------------------------------

step_precheck() {
    log "step 1/6 precheck"
    run_prechecks
}

step_hostname() {
    log "step 2/6 hostname -> $HOSTNAME_VAL"
    if [ "$DRY_RUN" -eq 1 ]; then
        printf '  would run: sudo hostnamectl set-hostname %s\n' "$HOSTNAME_VAL"
        return 0
    fi
    if command -v hostnamectl >/dev/null 2>&1; then
        if ! sudo hostnamectl set-hostname "$HOSTNAME_VAL"; then
            warn "hostnamectl failed; set the hostname manually (sudo hostnamectl set-hostname $HOSTNAME_VAL)"
        fi
    else
        warn "hostnamectl not found; hostname not changed"
    fi
}

step_network() {
    log "step 3/6 network (ip_mode=$IP_MODE)"
    if [ -n "$WIFI_SSID" ]; then
        local band_args=()
        case "$WIFI_BAND" in
            2.4) band_args=(band bg) ;;
            5) band_args=(band a) ;;
        esac
        log "wifi target: ssid=$WIFI_SSID band=$WIFI_BAND password=<redacted>"
        if ! command -v nmcli >/dev/null 2>&1; then
            warn "nmcli not found; configure wifi manually"
        else
            local wifi_args=(nmcli --wait 30 device wifi connect "$WIFI_SSID")
            if [ -n "$WIFI_PASSWORD" ]; then
                wifi_args+=(password "$WIFI_PASSWORD")
            fi
            if [ ${#band_args[@]} -gt 0 ]; then
                wifi_args+=("${band_args[@]}")
            fi
            if ! "${wifi_args[@]}" >/dev/null; then
                warn "wifi connection to $WIFI_SSID failed"
            fi
        fi
    else
        log "no wifi_ssid configured; keeping the existing ethernet link"
    fi

    if [ "$IP_MODE" = "static" ]; then
        log "static ip: $STATIC_IP gateway=${GATEWAY:-none} dns=${DNS:-none}"
        if ! command -v nmcli >/dev/null 2>&1; then
            warn "nmcli not found; configure the static address manually"
        else
            local con
            con=$(nmcli -t -f NAME,TYPE connection show --active 2>/dev/null |
                awk -F: '$2 != "loopback" {print $1; exit}') || true
            if [ -z "$con" ]; then
                warn "no active NetworkManager connection for the static address"
            else
                local mod_args=(nmcli connection modify "$con" ipv4.method manual
                    ipv4.addresses "$STATIC_IP")
                if [ -n "$GATEWAY" ]; then
                    mod_args+=(ipv4.gateway "$GATEWAY")
                fi
                if [ -n "$DNS" ]; then
                    mod_args+=(ipv4.dns "$DNS")
                fi
                if ! "${mod_args[@]}" || ! nmcli connection up "$con"; then
                    warn "applying the static address on $con failed"
                fi
            fi
        fi
    fi
}

step_secrets_tls() {
    log "step 4/6 secrets_tls"
    ADMIN_HASH=$(hash_password "$ADMIN_PASSWORD")

    ADMIN_TOKEN=$(generate_token)
    INTERACTION_TOKEN=$(generate_token)
    MEDIA_AUTH_SECRET=$(generate_token)
    BRIDGE_TOKEN=$(generate_token)

    TLS_CERT="$CONFIG_DIR/tls/iir.crt"
    TLS_KEY="$CONFIG_DIR/tls/iir.key"
    mkdir -p "$CONFIG_DIR/tls" || die 1 "cannot create $CONFIG_DIR/tls"
    if [ -f "$TLS_CERT" ] && [ -f "$TLS_KEY" ]; then
        log "reusing existing TLS certificate $TLS_CERT"
    elif command -v openssl >/dev/null 2>&1; then
        # SAN keeps the certificate valid for the bare hostname, its mDNS name
        # and the current primary IP; the IP entry is skipped when unavailable.
        # SAN 覆盖裸主机名、mDNS 名与当前主 IP；取不到 IP 时仅保留 DNS 项。
        local san="DNS:${HOSTNAME_VAL},DNS:${HOSTNAME_VAL}.local"
        local primary_ip
        primary_ip=$(hostname -I 2>/dev/null | awk '{print $1}') || primary_ip=""
        if [ -n "$primary_ip" ]; then
            san="$san,IP:${primary_ip}"
        fi
        if ! openssl req -x509 -newkey rsa:2048 -nodes -days 825 -sha256 \
            -keyout "$TLS_KEY" -out "$TLS_CERT" -subj "/CN=$HOSTNAME_VAL" \
            -addext "subjectAltName=$san" >/dev/null 2>&1; then
            warn "self-signed certificate generation failed; TLS vars stay empty"
            TLS_CERT=""
            TLS_KEY=""
        else
            chmod 0600 "$TLS_KEY"
            log "generated self-signed TLS certificate $TLS_CERT"
        fi
    else
        warn "openssl not found; TLS vars stay empty"
    fi

    write_wp5_env
}

step_peripherals_firmware() {
    log "step 5/6 peripherals_firmware"
    local chassis lidar camera
    chassis=$(detect_device chassis '/dev/ttyUSB*' '/dev/ttyACM*' || true)
    lidar=$(detect_device lidar '/dev/ttyUSB*' '/dev/ttyACM*' || true)
    camera=$(detect_device camera '/dev/video*' || true)
    log "detected chassis=${chassis:-none} lidar=${lidar:-none} camera=${camera:-none}"

    if [ -n "$chassis" ] && [ -n "$lidar" ] && [ -n "$camera" ]; then
        local udev_script="$BUNDLE_DIR/$RELEASE_TREE/deploy/generate-udev.py"
        local rules_dir="$CONFIG_DIR/udev"
        mkdir -p "$rules_dir"
        if [ ! -f "$udev_script" ]; then
            warn "generate-udev.py not found in the bundle release tree"
        elif python3 "$udev_script" --chassis "$chassis" --lidar "$lidar" \
            --camera "$camera" >"$rules_dir/60-iir.rules"; then
            log "wrote $rules_dir/60-iir.rules"
            if ! sudo -n install -D -m 0644 "$rules_dir/60-iir.rules" \
                /etc/udev/rules.d/60-iir.rules 2>/dev/null; then
                warn "could not install udev rules (run: sudo install -m 0644 $rules_dir/60-iir.rules /etc/udev/rules.d/)"
            fi
        else
            warn "generate-udev.py failed; udev rules not written"
        fi
    else
        warn "not all peripherals detected; skipping udev rule generation"
    fi

    if [ "$FLASH_FIRMWARE" = "yes" ]; then
        local flash_dev=${STM32FLASH_DEVICE:-${chassis:-/dev/iir_chassis}}
        if ! command -v stm32flash >/dev/null 2>&1; then
            warn "stm32flash not found; flash firmware later"
        elif stm32flash -b 115200 -w "$BUNDLE_DIR/$FIRMWARE_REL" -v -g 0x08000000 "$flash_dev"; then
            log "firmware flashed and verified on $flash_dev"
        else
            warn "stm32flash failed on $flash_dev"
        fi
    else
        log "firmware flash skipped (flash_firmware=$FLASH_FIRMWARE)"
    fi
}

step_install_health() {
    log "step 6/6 install_health (root=$ROOT)"

    local release_dir="$ROOT/releases/$REL_VER"
    mkdir -p "$release_dir" "$ROOT/models" "$STATE_DIR" ||
        die 1 "cannot create install directories under $ROOT"

    cp -a "$BUNDLE_DIR/$RELEASE_TREE/." "$release_dir/" ||
        die 1 "cannot copy the release tree into $release_dir"

    if [ -n "$VENV_REL" ]; then
        rm -rf "$release_dir/venv"
        cp -a "$BUNDLE_DIR/$VENV_REL" "$release_dir/venv" ||
            die 1 "cannot copy the prebuilt venv"
    else
        local wheel_dir="$BUNDLE_DIR/$WHEELHOUSE_REL"
        python3 -m venv "$release_dir/venv" ||
            die 1 "cannot create the venv at $release_dir/venv"
        local wheels=("$wheel_dir"/*.whl)
        if [ -e "${wheels[0]:-}" ]; then
            "$release_dir/venv/bin/pip" install --no-index --find-links "$wheel_dir" \
                "${wheels[@]}" || die 1 "cannot install wheels from $wheel_dir"
        else
            warn "wheelhouse has no *.whl files; the venv stays empty"
        fi
    fi

    install -D -m 0755 "$BUNDLE_DIR/$MEDIAMTX_REL" \
        "$release_dir/third_party/mediamtx/mediamtx" || die 1 "cannot install mediamtx"
    install -D -m 0755 "$BUNDLE_DIR/$CADDY_REL" \
        "$release_dir/third_party/caddy/caddy" || die 1 "cannot install caddy"

    mkdir -p "$ROOT/models/$REL_VER" || die 1 "cannot create $ROOT/models/$REL_VER"
    cp -a "$BUNDLE_DIR/$MODELS_REL/." "$ROOT/models/$REL_VER/" ||
        die 1 "cannot copy voice models"
    ln -sfn "$REL_VER" "$ROOT/models/current" ||
        die 1 "cannot update $ROOT/models/current"
    ln -sfn "releases/$REL_VER" "$ROOT/current" ||
        die 1 "cannot update $ROOT/current"
    log "release $REL_VER is now $ROOT/current"

    if [ "$SKIP_SYSTEMD" -eq 1 ]; then
        warn "systemd installation skipped (--skip-systemd); run install.sh and health.sh manually"
        return 0
    fi

    local deploy_dir="$ROOT/current/deploy"
    if ! IIR_DEPLOY_DIR="$deploy_dir" \
        IIR_PYTHON="$ROOT/current/venv/bin/python" \
        IIR_MEDIAMTX_BIN="$ROOT/current/third_party/mediamtx/mediamtx" \
        IIR_KWS_KEYWORDS="$CONFIG_DIR/kws/keywords.txt" \
        IIR_OTA_ROOT="$ROOT" \
        IIR_ROS_SETUP="${IIR_ROS_SETUP:-/opt/ros/humble/setup.bash}" \
        bash "$deploy_dir/install.sh"; then
        die 1 "install.sh failed; inspect its output above"
    fi

    if ! IIR_DEPLOY_DIR="$deploy_dir" bash "$deploy_dir/health.sh"; then
        # A missing peripheral means a fresh board with nothing wired yet; keep the
        # OTA rollback gate strict only when hardware is present, else degrade to WARN.
        # 外设缺失说明是尚未接好外设的新车；仅在外设齐全时保持 OTA 回滚门控的严格语义，
        # 否则降级为 WARN 并提示接好外设后复验。
        if [ "$PB_SERIAL_OK" -eq 0 ] || [ "$PB_LIDAR_OK" -eq 0 ]; then
            warn "peripherals not attached; skipping full health gate; run deploy/health.sh after wiring"
            return 0
        fi
        die 1 "health check failed; services are not all active"
    fi
    log "installation and health check completed"
}

# --- modes ------------------------------------------------------------------

print_plan() {
    printf 'plan: 1/6 %s\n' "${STEP_ORDER[0]}"
    printf 'plan: 2/6 hostname -> %s\n' "${HOSTNAME_VAL:-<unset>}"
    if [ -n "$WIFI_SSID" ]; then
        printf 'plan: 3/6 network -> wifi %s (band %s) + ip_mode %s\n' \
            "$WIFI_SSID" "$WIFI_BAND" "$IP_MODE"
    else
        printf 'plan: 3/6 network -> ethernet + ip_mode %s\n' "$IP_MODE"
    fi
    printf 'plan: 4/6 secrets_tls -> %s/wp5.env (0600)\n' "$CONFIG_DIR"
    printf 'plan: 5/6 peripherals_firmware -> udev rules, flash_firmware=%s\n' "$FLASH_FIRMWARE"
    if [ "$SKIP_SYSTEMD" -eq 1 ]; then
        printf 'plan: 6/6 install_health -> %s/current (systemd skipped)\n' "$ROOT"
    else
        printf 'plan: 6/6 install_health -> %s/current + install.sh + health.sh\n' "$ROOT"
    fi
    printf 'steps: %s\n' "${STEP_ORDER[*]}"
}

dry_run_report() {
    step_precheck
    print_plan
    printf '\nwp5.env (redacted preview, not written):\n'
    emit_wp5_env redacted
}

non_interactive_run() {
    step_precheck
    step_hostname
    step_network
    step_secrets_tls
    step_peripherals_firmware
    step_install_health
}

# --- interactive mode -------------------------------------------------------

require_whiptail() {
    command -v whiptail >/dev/null 2>&1 ||
        die 2 "whiptail not found; install it or use --non-interactive"
}

ui_input() {
    local title=$1 prompt=$2 default=$3 value
    value=$(whiptail --title "$title" --inputbox "$prompt" 12 70 "$default" \
        3>&1 1>&2 2>&3) || exit 2
    printf '%s' "$value"
}

ui_password() {
    local title=$1 prompt=$2 value
    value=$(whiptail --title "$title" --passwordbox "$prompt" 12 70 \
        3>&1 1>&2 2>&3) || exit 2
    printf '%s' "$value"
}

ui_menu() {
    local title=$1 prompt=$2 default=$3 value
    shift 3
    value=$(whiptail --title "$title" --default-item "$default" --menu "$prompt" \
        15 70 6 "$@" 3>&1 1>&2 2>&3) || exit 2
    printf '%s' "$value"
}

ui_yesno() {
    whiptail --title "$1" --yesno "$2" 12 70
}

ui_msg() {
    whiptail --title "$1" --scrolltext --msgbox "$2" 22 78
}

interactive_run() {
    require_whiptail

    local prechecks
    prechecks=$(step_precheck)
    printf '%s\n' "$prechecks"
    ui_msg "Step 1/6 precheck (bundle is fatal, others warn)" "$prechecks"

    while [ -z "$HOSTNAME_VAL" ]; do
        HOSTNAME_VAL=$(ui_input "Step 2/6 hostname" "Robot hostname:" "${HOSTNAME_VAL:-iir-robot}")
    done
    step_hostname

    if ui_yesno "Step 3/6 network" "Configure a Wi-Fi network?"; then
        WIFI_SSID=$(ui_input "Wi-Fi" "Wi-Fi SSID:" "$WIFI_SSID")
        WIFI_PASSWORD=$(ui_password "Wi-Fi" "Wi-Fi password (not logged):")
        WIFI_BAND=$(ui_menu "Wi-Fi" "Wi-Fi band:" "$WIFI_BAND" \
            2.4 "2.4 GHz" 5 "5 GHz" auto "Automatic")
    fi
    IP_MODE=$(ui_menu "Network" "IPv4 mode:" "$IP_MODE" \
        dhcp "DHCP" static "Static")
    if [ "$IP_MODE" = "static" ]; then
        while [ -z "$STATIC_IP" ]; do
            STATIC_IP=$(ui_input "Network" "Static IPv4 address (e.g. 10.0.0.21/24):" "$STATIC_IP")
        done
        GATEWAY=$(ui_input "Network" "Gateway:" "$GATEWAY")
        DNS=$(ui_input "Network" "DNS servers (comma separated):" "$DNS")
    fi
    step_network

    while [ -z "$ADMIN_PASSWORD" ]; do
        ADMIN_PASSWORD=$(ui_password "Step 4/6 secrets" "Admin password (hashed into wp5.env):")
    done
    ASR_SOURCE=$(ui_input "Secrets" "ASR audio source:" "$ASR_SOURCE")
    step_secrets_tls

    if ui_yesno "Step 5/6 peripherals" "Flash the STM32 firmware now?"; then
        FLASH_FIRMWARE=yes
    else
        FLASH_FIRMWARE=no
    fi
    step_peripherals_firmware

    if ui_yesno "Step 6/6 install" "Install release $REL_VER into $ROOT and run the health check?"; then
        step_install_health
    else
        die 2 "installation aborted by the operator"
    fi
}

# --- main -------------------------------------------------------------------

main() {
    parse_args "$@"
    load_config
    validate_config

    if [ -z "$BUNDLE_DIR" ] && [ "$NON_INTERACTIVE" -eq 0 ] && [ "$DRY_RUN" -eq 0 ]; then
        require_whiptail
        BUNDLE_DIR=$(ui_input "USB bundle" "USB bundle directory (contains manifest.json):" "/media/$USER/IIR-BUNDLE")
    fi
    validate_bundle

    resolve_values
    if [ "$DRY_RUN" -eq 1 ]; then
        if [ "$NON_INTERACTIVE" -eq 1 ]; then
            require_values
        fi
        dry_run_report
        exit 0
    fi

    # Only the non-interactive path needs pre-validated values; the interactive
    # wizard collects hostname/admin_password itself via whiptail before running.
    # 仅非交互模式需要预先校验取值；交互向导会通过 whiptail 自行采集主机名/密码后再执行。
    if [ "$NON_INTERACTIVE" -eq 1 ]; then
        require_values
        non_interactive_run
    else
        interactive_run
    fi
}

main "$@"
