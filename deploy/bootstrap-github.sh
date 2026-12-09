#!/usr/bin/env bash
# Online first-install / upgrade bootstrap driven purely by GitHub Releases.
# Resolves a release through the GitHub API, downloads SHA-256 verified assets,
# then either assembles a provision-robot.sh compatible bundle or drives the
# local iir-ota-agent HTTP API.
# 纯 GitHub Releases 在线首装/升级引导脚本：经 GitHub API 解析版本、下载并按
# SHA-256 强校验资产，随后组装 provision-robot.sh 兼容 bundle，或调用本机
# iir-ota-agent HTTP 接口完成升级。
set -euo pipefail

readonly PROG=${0##*/}
readonly IIR_RELEASE_REPO="zhanglove2003/dev-xzcit-iir"
readonly DEFAULT_DOWNLOAD_BASE="https://github.com/${IIR_RELEASE_REPO}/releases/download"
readonly LATEST_API="https://api.github.com/repos/${IIR_RELEASE_REPO}/releases/latest"
readonly ASSETS_TAG="assets-v1"
readonly ASSETS_NAME="xzcit-iir-assets-v1.tar.gz"
readonly OTA_BASE="http://127.0.0.1:8090"

# Public CLI defaults (C-BOOTSTRAP-CLI@1).
# 公共命令行默认值（C-BOOTSTRAP-CLI@1）。
VERSION="latest"
MODE="auto"
MIRROR=""
PROXY=""
DRY_RUN=0
NON_INTERACTIVE=0

# Host paths are overridable through the environment so hermetic tests can point
# them at a temp sandbox instead of the real /opt/iir and /tmp.
# 宿主路径可经环境变量覆盖，便于 hermetic 测试重定向到临时沙箱。
ROOT="${IIR_OTA_ROOT:-/opt/iir}"
BUNDLE_DIR="${IIR_BOOTSTRAP_BUNDLE_DIR:-/tmp/iir-github-bundle}"
WORK_DIR="${IIR_BOOTSTRAP_WORK_DIR:-/tmp/iir-github-bootstrap-work}"
CURL_BIN="${IIR_BOOTSTRAP_CURL:-curl}"
SKIP_DEPS="${IIR_BOOTSTRAP_SKIP_DEPS:-0}"
SKIP_PLATFORM_CHECK="${IIR_BOOTSTRAP_SKIP_PLATFORM_CHECK:-0}"

VER=""
TAG=""
DOWNLOAD_BASE=""
EFFECTIVE_MODE=""
PROXY_ARGS=()

if [ -n "$PROXY" ]; then
    PROXY_ARGS=(-x "$PROXY")
fi

log() { printf '[%s] %s\n' "$PROG" "$*" >&2; }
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
Usage: $PROG [--version latest|vX.Y.Z] [--mode auto|install|upgrade]
              [--mirror URL_PREFIX] [--proxy PROXY_URL] [--dry-run]
              [--non-interactive] [--help]

  --version latest|vX.Y.Z  Release to deploy (default: latest).
  --mode auto|install|upgrade
                           Operation mode; auto picks install when
                           ${ROOT}/current is absent (default: auto).
  --mirror URL_PREFIX      Override the release download base URL; every asset
                           becomes <PREFIX>/<tag>/<asset>.
  --proxy PROXY_URL        Pass -x <PROXY_URL> to curl.
  --dry-run                Print the resolved plan and URLs; make no changes.
  --non-interactive        Forward --non-interactive to provision-robot.sh.
  --help                   Show this help.

Exit codes: 0 success; 2 invalid arguments; 3 unsupported platform;
            1 download/verify/install/apply failure.
EOF
}

parse_args() {
    while [ $# -gt 0 ]; do
        case "$1" in
            --version|--version=*)
                if [ "$1" = "--version" ]; then
                    [ $# -ge 2 ] || die 2 "--version requires a value"
                    VERSION=$2
                    shift 2
                else
                    VERSION=${1#*=}
                    shift
                fi
                ;;
            --mode|--mode=*)
                if [ "$1" = "--mode" ]; then
                    [ $# -ge 2 ] || die 2 "--mode requires a value"
                    MODE=$2
                    shift 2
                else
                    MODE=${1#*=}
                    shift
                fi
                ;;
            --mirror|--mirror=*)
                if [ "$1" = "--mirror" ]; then
                    [ $# -ge 2 ] || die 2 "--mirror requires a value"
                    MIRROR=$2
                    shift 2
                else
                    MIRROR=${1#*=}
                    shift
                fi
                ;;
            --proxy|--proxy=*)
                if [ "$1" = "--proxy" ]; then
                    [ $# -ge 2 ] || die 2 "--proxy requires a value"
                    PROXY=$2
                    shift 2
                else
                    PROXY=${1#*=}
                    shift
                fi
                ;;
            --dry-run)
                DRY_RUN=1
                shift
                ;;
            --non-interactive)
                NON_INTERACTIVE=1
                shift
                ;;
            --help|-h)
                usage
                exit 0
                ;;
            --)
                shift
                break
                ;;
            -*)
                die 2 "unknown option: $1"
                ;;
            *)
                die 2 "unexpected argument: $1"
                ;;
        esac
    done

    case "$MODE" in
        auto|install|upgrade) ;;
        *) die 2 "invalid --mode: $MODE (expected auto|install|upgrade)" ;;
    esac
    if [ "$VERSION" != "latest" ] && ! [[ "$VERSION" =~ ^v?[0-9]+\.[0-9]+\.[0-9]+$ ]]; then
        die 2 "invalid --version: $VERSION (expected latest or vX.Y.Z)"
    fi

    # Rebuild proxy args after parsing so --proxy on the CLI is honoured.
    # 解析后再构建代理参数，确保命令行 --proxy 生效。
    PROXY_ARGS=()
    if [ -n "$PROXY" ]; then
        PROXY_ARGS=(-x "$PROXY")
    fi
    if [ -n "$MIRROR" ]; then
        MIRROR="${MIRROR%/}"
    fi
}

resolve_version() {
    if [ "$VERSION" = "latest" ]; then
        local body tag
        if ! body=$("$CURL_BIN" -fsSL "${PROXY_ARGS[@]}" "$LATEST_API"); then
            die 1 "failed to query GitHub latest release API"
        fi
        tag=$(printf '%s' "$body" | python3 -c 'import json,sys; print(json.load(sys.stdin).get("tag_name",""))' 2>/dev/null || true)
        [ -n "$tag" ] || die 1 "could not parse tag_name from GitHub API response"
        VER="${tag#v}"
    else
        VER="${VERSION#v}"
    fi
    [ -n "$VER" ] || die 1 "resolved an empty release version"
    TAG="v$VER"
}

compute_download_base() {
    if [ -n "$MIRROR" ]; then
        DOWNLOAD_BASE="$MIRROR"
    else
        DOWNLOAD_BASE="$DEFAULT_DOWNLOAD_BASE"
    fi
}

resolve_mode() {
    if [ "$MODE" = "auto" ]; then
        if [ -e "$ROOT/current" ]; then
            EFFECTIVE_MODE="upgrade"
        else
            EFFECTIVE_MODE="install"
        fi
    else
        EFFECTIVE_MODE="$MODE"
    fi
}

asset_url() {
    printf '%s/%s/%s' "$DOWNLOAD_BASE" "$1" "$2"
}

sha256_file() {
    local path=$1
    if command -v sha256sum >/dev/null 2>&1; then
        sha256sum < "$path" | cut -d' ' -f1
    elif command -v shasum >/dev/null 2>&1; then
        shasum -a 256 < "$path" | cut -d' ' -f1
    else
        python3 -c 'import hashlib,sys; print(hashlib.sha256(open(sys.argv[1],"rb").read()).hexdigest())' "$path"
    fi
}

sha_from_sums() {
    local sums=$1 name=$2
    awk -v n="$name" '$2 == n {print $1; exit}' "$sums"
}

sha_from_first_field() {
    cut -d' ' -f1 "$1" 2>/dev/null | head -n1
}

download_raw() {
    local url=$1 dest=$2
    mkdir -p "$(dirname "$dest")"
    log "download $url"
    # Small manifests (SHA256SUMS/.sha256) change per release; always refetch fresh
    # instead of resuming a stale partial (avoids HTTP 416 on shrunk/changed content).
    # 小清单（SHA256SUMS/.sha256）随版本变化，每次全量重下而非续传旧残留（避免内容变化导致 416）。
    rm -f "$dest" "$dest.part"
    "$CURL_BIN" -fSL --retry 5 "${PROXY_ARGS[@]}" -o "$dest" "$url" \
        || die 1 "download failed: $url"
}

download_verified() {
    local url=$1 dest=$2 expected=$3
    local part="${dest}.part"
    mkdir -p "$(dirname "$dest")"
    # Reuse an already-complete download (e.g. assets reused across reinstalls/versions).
    # 已存在且校验一致的目标直接复用（如跨重装/跨版本复用 assets 大包），避免重复下载与 -C - 416。
    if [ -f "$dest" ] && [ "$(sha256_file "$dest")" = "$expected" ]; then
        log "reuse existing verified $(basename "$dest")"
        return 0
    fi
    log "download $url"
    "$CURL_BIN" -fSL -C - --retry 5 "${PROXY_ARGS[@]}" -o "$part" "$url" \
        || die 1 "download failed: $url"
    local actual
    actual=$(sha256_file "$part")
    if [ "$actual" != "$expected" ]; then
        rm -f "$part"
        die 1 "SHA-256 mismatch for $(basename "$dest"): expected $expected got $actual"
    fi
    mv -f "$part" "$dest"
    log "verified $(basename "$dest")"
}

check_platform() {
    if [ "$DRY_RUN" = "1" ] || [ "$SKIP_PLATFORM_CHECK" = "1" ]; then
        return 0
    fi
    local ver_id arch
    ver_id=$(grep -E '^VERSION_ID=' /etc/os-release 2>/dev/null | head -n1 | cut -d= -f2- | tr -d '"' || true)
    arch=$(uname -m)
    [ "$ver_id" = "22.04" ] || die 3 "unsupported OS: Ubuntu ${ver_id:-unknown} (need 22.04)"
    [ "$arch" = "aarch64" ] || die 3 "unsupported architecture: ${arch:-unknown} (need aarch64)"
}

# Ensure a tuna ROS 2 apt source and keyring exist when ros-humble-ros-base is
# not yet installable. Idempotent: probe first, and only write deb822 + key when
# the package candidate is missing. Paths are env-overridable for hermetic tests.
# 当 ros-humble-ros-base 尚不可安装时，确保 tuna ROS 2 源与 keyring 就绪。
# 幂等：先探测，仅在候选缺失时写 deb822 源与 key；路径可经环境变量覆盖便于测试。
ensure_ros_apt_source() {
    local keyring="${IIR_ROS_KEYRING:-/etc/apt/keyrings/ros-archive-keyring.gpg}"
    local keyring_dir="${IIR_ROS_KEYRING_DIR:-/etc/apt/keyrings}"
    local sources_file="${IIR_ROS_SOURCES:-/etc/apt/sources.list.d/ros2.sources}"

    if apt-cache policy ros-humble-ros-base 2>/dev/null | grep -q 'Candidate: [0-9]'; then
        log "ros-humble-ros-base already installable from an existing apt source; skipping"
        return 0
    fi

    log "configuring tuna ROS 2 apt source (deb822)"
    sudo mkdir -p "$keyring_dir"
    if [ ! -s "$keyring" ]; then
        "$CURL_BIN" -fSL --retry 5 "${PROXY_ARGS[@]}" \
            "https://ghproxy.net/https://raw.githubusercontent.com/ros/rosdistro/master/ros.key" \
            | sudo tee "$keyring" >/dev/null \
            || die 1 "failed to fetch ROS apt keyring"
    fi
    sudo tee "$sources_file" >/dev/null <<EOF
Types: deb
URIs: https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu
Suites: jammy
Components: main
Architectures: arm64
Signed-By: $keyring
EOF
    sudo apt-get update
}

install_deps() {
    if [ "$DRY_RUN" = "1" ] || [ "$SKIP_DEPS" = "1" ]; then
        return 0
    fi
    local packages=(
        python3-colcon-common-extensions python3-venv stm32flash whiptail
        pulseaudio openssl avahi-daemon avahi-utils
        # PyYAML: run-nav.sh reads the Nav2 params files to resolve asset paths.
        # PyYAML：run-nav.sh 读取 Nav2 params 文件以解析资产路径。
        python3-yaml
        ros-humble-ros-base ros-humble-nav2-core ros-humble-nav2-costmap-2d
        ros-humble-nav2-util ros-humble-nav2-regulated-pure-pursuit-controller
        ros-humble-pluginlib ros-humble-angles ros-humble-tf2
        ros-humble-tf2-ros ros-humble-lifecycle-msgs ros-humble-diagnostic-msgs
        ros-humble-nav-msgs ros-humble-geometry-msgs
        ros-humble-visualization-msgs ros-humble-sensor-msgs-py
        # EKF fusion and the full Nav2 launch chain used by run-nav.sh.
        # run-nav.sh 使用的 EKF 融合与 Nav2 全链路启动依赖。
        ros-humble-robot-localization
        ros-humble-nav2-common ros-humble-nav2-map-server ros-humble-nav2-amcl
        ros-humble-nav2-controller ros-humble-nav2-smoother
        ros-humble-nav2-planner ros-humble-nav2-behaviors
        ros-humble-nav2-bt-navigator ros-humble-nav2-waypoint-follower
        ros-humble-nav2-velocity-smoother ros-humble-nav2-lifecycle-manager
    )
    local missing=() pkg
    for pkg in "${packages[@]}"; do
        if ! dpkg -s "$pkg" >/dev/null 2>&1; then
            missing+=("$pkg")
        fi
    done
    if [ ${#missing[@]} -eq 0 ]; then
        log "all runtime dependencies already installed"
        return 0
    fi
    log "installing missing packages: ${missing[*]}"
    ensure_ros_apt_source
    sudo apt-get update
    sudo apt-get install -y "${missing[@]}"
}

assemble_bundle() {
    local ota=$1 assets=$2
    local tmp_ota tmp_assets
    tmp_ota=$(mktemp -d)
    tmp_assets=$(mktemp -d)
    rm -rf "$BUNDLE_DIR"
    mkdir -p "$BUNDLE_DIR/releases/$VER" "$BUNDLE_DIR/firmware" \
        "$BUNDLE_DIR/wheelhouse" "$BUNDLE_DIR/third_party/mediamtx" \
        "$BUNDLE_DIR/third_party/caddy"

    # Inner release tree: extract master/xzcit_iir_master.tar.gz (yields deploy/ + Master/).
    # 内层发布树：解包 master/xzcit_iir_master.tar.gz（得到 deploy/ 与 Master/）。
    tar -xzf - -C "$tmp_ota" master/xzcit_iir_master.tar.gz < "$ota" \
        || die 1 "OTA package missing master/xzcit_iir_master.tar.gz"
    tar -xzf - -C "$BUNDLE_DIR/releases/$VER" < "$tmp_ota/master/xzcit_iir_master.tar.gz" \
        || die 1 "inner master bundle is corrupt"

    tar -xzf - -C "$tmp_ota" firmware/xzcit_iir_diff.bin < "$ota" \
        || die 1 "OTA package missing firmware/xzcit_iir_diff.bin"
    cp -f "$tmp_ota/firmware/xzcit_iir_diff.bin" "$BUNDLE_DIR/firmware/xzcit_iir_diff.bin"

    tar -xzf - -C "$tmp_assets" < "$assets" \
        || die 1 "assets package is corrupt"
    cp -f "$tmp_assets/third_party/mediamtx/mediamtx" "$BUNDLE_DIR/third_party/mediamtx/mediamtx"
    cp -f "$tmp_assets/third_party/caddy/caddy" "$BUNDLE_DIR/third_party/caddy/caddy"
    chmod 0755 "$BUNDLE_DIR/third_party/mediamtx/mediamtx" \
        "$BUNDLE_DIR/third_party/caddy/caddy"
    rm -rf "$BUNDLE_DIR/models"
    cp -a "$tmp_assets/models" "$BUNDLE_DIR/models"

    local created_at
    created_at=$(date -u +%Y-%m-%dT%H:%M:%SZ)
    cat > "$BUNDLE_DIR/manifest.json" <<EOF
{"schema_version":1,"bundle_format":"iir-usb-bundle","release_version":"$VER","created_at":"$created_at","entries":{"release_tree":"releases/$VER","venv":"","wheelhouse":"wheelhouse","mediamtx_bin":"third_party/mediamtx/mediamtx","caddy_bin":"third_party/caddy/caddy","voice_models":"models","firmware":"firmware/xzcit_iir_diff.bin"}}
EOF
    rm -rf "$tmp_ota" "$tmp_assets"
    log "assembled bundle at $BUNDLE_DIR"
}

launch_install() {
    local provision="$BUNDLE_DIR/releases/$VER/deploy/provision-robot.sh"
    [ -f "$provision" ] || die 1 "provision-robot.sh missing from assembled bundle"
    local args=(--bundle-dir "$BUNDLE_DIR")
    if [ "$NON_INTERACTIVE" = "1" ]; then
        args+=(--non-interactive)
    fi
    log "launching provisioning wizard"
    exec bash "$provision" "${args[@]}"
}

read_token() {
    local env_file="${XDG_CONFIG_HOME:-$HOME/.config}/iir/wp5.env"
    [ -f "$env_file" ] || die 1 "wp5.env missing: $env_file"
    local token
    token=$(grep -E '^IIR_ADMIN_TOKEN=' "$env_file" | head -n1 | cut -d= -f2- || true)
    token=${token%\"}
    token=${token#\"}
    token=${token%\'}
    token=${token#\'}
    [ -n "$token" ] || die 1 "IIR_ADMIN_TOKEN is empty in $env_file"
    printf '%s' "$token"
}

ota_status() {
    local token=$1
    if ! "$CURL_BIN" -fsS "${PROXY_ARGS[@]}" -H "Authorization: Bearer $token" \
        -o /dev/null "$OTA_BASE/api/ota/status"; then
        die 1 "iir-ota-agent health check failed; verify iir-ota-agent.service is running"
    fi
}

ota_upload() {
    local token=$1 pkg=$2
    local resp pid
    if ! resp=$("$CURL_BIN" -fsS "${PROXY_ARGS[@]}" -X POST \
        -H "Authorization: Bearer $token" \
        -F "file=@${pkg};filename=$(basename "$pkg")" \
        "$OTA_BASE/api/ota/upload"); then
        die 1 "OTA upload request failed"
    fi
    pid=$(printf '%s' "$resp" | python3 -c 'import json,sys; print(json.load(sys.stdin).get("package_id",""))' 2>/dev/null || true)
    [ -n "$pid" ] || die 1 "OTA upload did not return package_id"
    printf '%s' "$pid"
}

ota_apply() {
    local token=$1 pid=$2
    if ! "$CURL_BIN" -fsS "${PROXY_ARGS[@]}" -X POST \
        -H "Authorization: Bearer $token" -H "Content-Type: application/json" \
        -d "{\"scope\":\"host\",\"package_id\":\"$pid\"}" \
        -o /dev/null "$OTA_BASE/api/ota/apply"; then
        die 1 "OTA apply request failed"
    fi
}

fetch_ota_checksum() {
    local ota_name=$1
    local sums="$WORK_DIR/SHA256SUMS"
    download_raw "$(asset_url "$TAG" "SHA256SUMS")" "$sums"
    local ota_sha
    ota_sha=$(sha_from_sums "$sums" "$ota_name")
    [ -n "$ota_sha" ] || die 1 "OTA package checksum not listed in SHA256SUMS"
    printf '%s' "$ota_sha"
}

run_install() {
    check_platform
    install_deps
    local ota_name="xzcit-iir-ota-${VER}.tar.gz"
    local assets_sha_file="$WORK_DIR/${ASSETS_NAME}.sha256"

    local ota_sha
    ota_sha=$(fetch_ota_checksum "$ota_name")

    download_raw "$(asset_url "$ASSETS_TAG" "${ASSETS_NAME}.sha256")" "$assets_sha_file"
    local assets_sha
    assets_sha=$(sha_from_first_field "$assets_sha_file")
    [ -n "$assets_sha" ] || die 1 "assets checksum file is empty"

    download_verified "$(asset_url "$TAG" "$ota_name")" "$WORK_DIR/$ota_name" "$ota_sha"
    download_verified "$(asset_url "$ASSETS_TAG" "$ASSETS_NAME")" "$WORK_DIR/$ASSETS_NAME" "$assets_sha"

    assemble_bundle "$WORK_DIR/$ota_name" "$WORK_DIR/$ASSETS_NAME"
    launch_install
}

run_upgrade() {
    [ -e "$ROOT/current" ] || die 1 "upgrade requested but $ROOT/current is missing"
    local token
    token=$(read_token)
    log "checking iir-ota-agent health at $OTA_BASE"
    ota_status "$token"

    local ota_name="xzcit-iir-ota-${VER}.tar.gz"
    local ota_sha
    ota_sha=$(fetch_ota_checksum "$ota_name")
    local pkg="$WORK_DIR/$ota_name"
    download_verified "$(asset_url "$TAG" "$ota_name")" "$pkg" "$ota_sha"

    local pid
    pid=$(ota_upload "$token" "$pkg")
    log "uploaded OTA package, package_id=$pid"
    ota_apply "$token" "$pid"
    log "OTA apply submitted (scope=host)"
}

print_dry_run() {
    log "DRY RUN - no downloads, no apt-get, no writes"
    printf 'version: %s\n' "$VER"
    printf 'tag: %s\n' "$TAG"
    printf 'mode: %s\n' "$EFFECTIVE_MODE"
    printf 'download_base: %s\n' "$DOWNLOAD_BASE"
    printf 'download_package: %s\n' "$(asset_url "$TAG" "xzcit-iir-ota-${VER}.tar.gz")"
    printf 'download_firmware: %s\n' "$(asset_url "$TAG" "xzcit_iir_diff.bin")"
    printf 'download_sums: %s\n' "$(asset_url "$TAG" "SHA256SUMS")"
    printf 'download_latest_json: %s\n' "$(asset_url "$TAG" "latest.json")"
    printf 'download_assets: %s\n' "$(asset_url "$ASSETS_TAG" "$ASSETS_NAME")"
    printf 'download_assets_sha256: %s\n' "$(asset_url "$ASSETS_TAG" "${ASSETS_NAME}.sha256")"
    local bundle_hint="${BUNDLE_DIR}"
    if [ "$EFFECTIVE_MODE" = "install" ]; then
        printf 'plan: verify Ubuntu 22.04/aarch64 -> install deps -> download+verify -> assemble %s -> exec provision-robot.sh\n' \
            "$bundle_hint"
    else
        printf 'plan: read IIR_ADMIN_TOKEN=<redacted> -> GET %s/api/ota/status -> download+verify OTA -> POST /api/ota/upload -> POST /api/ota/apply (scope=host)\n' \
            "$OTA_BASE"
    fi
}

main() {
    parse_args "$@"
    resolve_version
    compute_download_base
    resolve_mode
    if [ "$DRY_RUN" = "1" ]; then
        print_dry_run
        exit 0
    fi
    case "$EFFECTIVE_MODE" in
        install) run_install ;;
        upgrade) run_upgrade ;;
        *) die 2 "unresolved mode: $EFFECTIVE_MODE" ;;
    esac
}

main "$@"
