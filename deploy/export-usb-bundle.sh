#!/usr/bin/env bash
# Build a sanitized USB offline provisioning bundle from a master release tree.
# Only whitelisted payloads are copied (never a whole runtime tree), so wp5.env,
# logs, captures, caches, history and private keys never reach the USB stick.
# 从母机发布树生成脱敏的 U 盘离线首装包；仅按白名单复制，绝不整树搬运运行态目录，
# 从而保证 wp5.env、日志、抓拍、缓存、历史记录与私钥不会落入 U 盘。
set -euo pipefail

PROG=$(basename "$0")

usage() {
    cat <<'EOF'
Usage: export-usb-bundle.sh --usb-dir DIR [options]

Options:
  --usb-dir DIR        Target mount point of the USB stick (required).
  --source-root DIR    Release tree to package. Default: /opt/iir/current
                       (override with IIR_BUNDLE_SOURCE_ROOT).
  --firmware FILE      STM32 firmware image, shipped as firmware/xzcit_iir_diff.bin.
                       Default: $IIR_BUNDLE_FIRMWARE.
  --dry-run            Print the bundle plan without copying anything.
  --help               Show this help.

Optional source overrides (env, IIR_* only):
  IIR_BUNDLE_MEDIAMTX_BIN / IIR_BUNDLE_CADDY_BIN
  IIR_BUNDLE_MODELS_DIR / IIR_BUNDLE_VENV_DIR / IIR_BUNDLE_WHEELHOUSE_DIR
  IIR_RELEASE_VERSION  Release version written to manifest.json (semver).

Exit codes: 0 success, 2 invalid arguments, 1 missing/invalid source payload.
EOF
}

die() {
    printf '%s: error: %s\n' "$PROG" "$*" >&2
    exit 1
}

usage_error() {
    printf '%s: %s\n' "$PROG" "$*" >&2
    printf "Try '%s --help'.\n" "$PROG" >&2
    exit 2
}

USB_DIR=""
SOURCE_ROOT="${IIR_BUNDLE_SOURCE_ROOT:-/opt/iir/current}"
FIRMWARE="${IIR_BUNDLE_FIRMWARE:-}"
DRY_RUN=0

while [ $# -gt 0 ]; do
    case "$1" in
        --usb-dir)       [ $# -ge 2 ] || usage_error "--usb-dir needs a value"; USB_DIR=$2; shift 2 ;;
        --usb-dir=*)     USB_DIR=${1#*=}; shift ;;
        --source-root)   [ $# -ge 2 ] || usage_error "--source-root needs a value"; SOURCE_ROOT=$2; shift 2 ;;
        --source-root=*) SOURCE_ROOT=${1#*=}; shift ;;
        --firmware)      [ $# -ge 2 ] || usage_error "--firmware needs a value"; FIRMWARE=$2; shift 2 ;;
        --firmware=*)    FIRMWARE=${1#*=}; shift ;;
        --dry-run)       DRY_RUN=1; shift ;;
        --help|-h)       usage; exit 0 ;;
        *)               usage_error "unknown argument: $1" ;;
    esac
done

[ -n "$USB_DIR" ] || usage_error "--usb-dir is required"
[ -n "$SOURCE_ROOT" ] || usage_error "--source-root must not be empty"
[ -d "$SOURCE_ROOT" ] || die "source root not found: $SOURCE_ROOT"
[ -n "$FIRMWARE" ] || usage_error "--firmware is required (or set IIR_BUNDLE_FIRMWARE)"
[ -f "$FIRMWARE" ] || die "firmware image not found: $FIRMWARE"

# Resolve first existing candidate of a payload path, allowing env overrides.
resolve_payload() {
    local kind=$1; shift
    local candidate
    for candidate in "$@"; do
        [ -e "$candidate" ] && { printf '%s\n' "$candidate"; return 0; }
    done
    die "$kind not found; tried: $*"
}

MEDIAMTX_BIN=${IIR_BUNDLE_MEDIAMTX_BIN:-}
if [ -z "$MEDIAMTX_BIN" ]; then
    MEDIAMTX_BIN=$(resolve_payload "MediaMTX binary" \
        "$SOURCE_ROOT/third_party/mediamtx/mediamtx" \
        "$SOURCE_ROOT/bin/mediamtx")
fi
[ -f "$MEDIAMTX_BIN" ] || die "MediaMTX binary not found: $MEDIAMTX_BIN"

CADDY_BIN=${IIR_BUNDLE_CADDY_BIN:-}
if [ -z "$CADDY_BIN" ]; then
    CADDY_BIN=$(resolve_payload "Caddy binary" \
        "$SOURCE_ROOT/third_party/caddy/caddy" \
        "$SOURCE_ROOT/bin/caddy")
fi
[ -f "$CADDY_BIN" ] || die "Caddy binary not found: $CADDY_BIN"

MODELS_DIR=${IIR_BUNDLE_MODELS_DIR:-}
if [ -z "$MODELS_DIR" ]; then
    MODELS_DIR=$(resolve_payload "voice models directory" \
        "$SOURCE_ROOT/models" \
        "$SOURCE_ROOT/voice-models")
fi
[ -d "$MODELS_DIR" ] || die "voice models directory not found: $MODELS_DIR"

VENV_DIR=${IIR_BUNDLE_VENV_DIR:-$SOURCE_ROOT/venv}
WHEELHOUSE_DIR=${IIR_BUNDLE_WHEELHOUSE_DIR:-$SOURCE_ROOT/wheelhouse}
# Runtime selection is fixed: ship the prebuilt venv, else the wheelhouse.
# 运行时选择固定：有 venv 就打包 venv，否则打包 wheelhouse。
if [ -d "$VENV_DIR" ]; then
    RUNTIME_KIND=venv
elif [ -d "$WHEELHOUSE_DIR" ]; then
    RUNTIME_KIND=wheelhouse
else
    die "neither venv ($VENV_DIR) nor wheelhouse ($WHEELHOUSE_DIR) exists"
fi

RELEASE_VERSION=${IIR_RELEASE_VERSION:-}
if [ -z "$RELEASE_VERSION" ] && [ -f "$SOURCE_ROOT/VERSION" ]; then
    RELEASE_VERSION=$(head -n 1 "$SOURCE_ROOT/VERSION" | tr -d '[:space:]')
fi
if [ -z "$RELEASE_VERSION" ] && git -C "$SOURCE_ROOT" rev-parse --git-dir >/dev/null 2>&1; then
    RELEASE_VERSION=$(git -C "$SOURCE_ROOT" describe --tags --always --dirty 2>/dev/null || true)
    RELEASE_VERSION=${RELEASE_VERSION#v}
fi
[ -n "$RELEASE_VERSION" ] || RELEASE_VERSION=0.0.0
if ! printf '%s' "$RELEASE_VERSION" | grep -Eq '^[A-Za-z0-9][A-Za-z0-9._+-]*$'; then
    die "release version is not a valid semver-ish token: $RELEASE_VERSION"
fi

DEST_RELEASE="releases/$RELEASE_VERSION"

plan_line() {
    printf '  %-14s %s -> %s\n' "$1" "$2" "$3"
}

print_plan() {
    printf 'Bundle plan (%s):\n' "$USB_DIR"
    plan_line "release_tree" "$SOURCE_ROOT" "$USB_DIR/$DEST_RELEASE"
    if [ "$RUNTIME_KIND" = venv ]; then
        plan_line "venv" "$VENV_DIR" "$USB_DIR/venv"
    else
        plan_line "wheelhouse" "$WHEELHOUSE_DIR" "$USB_DIR/wheelhouse"
    fi
    plan_line "mediamtx_bin" "$MEDIAMTX_BIN" "$USB_DIR/third_party/mediamtx/mediamtx"
    plan_line "caddy_bin" "$CADDY_BIN" "$USB_DIR/third_party/caddy/caddy"
    plan_line "voice_models" "$MODELS_DIR" "$USB_DIR/models"
    plan_line "firmware" "$FIRMWARE" "$USB_DIR/firmware/xzcit_iir_diff.bin"
    plan_line "manifest" "-" "$USB_DIR/manifest.json"
    printf 'release_version: %s\n' "$RELEASE_VERSION"
}

if [ "$DRY_RUN" -eq 1 ]; then
    print_plan
    exit 0
fi

mkdir -p "$USB_DIR"

canonical() {
    (cd "$1" && pwd -P)
}

USB_DIR_CANON=$(canonical "$USB_DIR")
SOURCE_ROOT_CANON=$(canonical "$SOURCE_ROOT")
case "$SOURCE_ROOT_CANON" in
    "$USB_DIR_CANON"|"$USB_DIR_CANON"/*)
        die "source root must not be inside the bundle directory: $SOURCE_ROOT" ;;
esac

# Exclusions defend against secrets and runtime state leaking even if the payload
# contains them; patterns cover both "./name" and nested "dir/name" members.
# 排除规则防止密钥与运行态泄漏；同时覆盖根级与嵌套路径两种成员名。
TAR_EXCLUDES=(
    --exclude='wp5.env'
    --exclude='*/wp5.env'
    --exclude='./wp5.env'
    --exclude='wp5.env.*'
    --exclude='*/wp5.env.*'
    --exclude='logs'
    --exclude='*/logs'
    --exclude='./logs'
    --exclude='captures'
    --exclude='*/captures'
    --exclude='./captures'
    --exclude='cache'
    --exclude='*/cache'
    --exclude='./cache'
    --exclude='history.jsonl'
    --exclude='*/history.jsonl'
    --exclude='./history.jsonl'
    --exclude='*.key'
    --exclude='*.pem'
)

copy_tree() {
    local src=$1 dest=$2
    rm -rf "$dest"
    mkdir -p "$dest"
    tar -C "$src" -cf - "${TAR_EXCLUDES[@]}" . | tar -C "$dest" -xf -
}

copy_bin() {
    local src=$1 dest=$2
    mkdir -p "$(dirname "$dest")"
    install -m 0755 "$src" "$dest"
}

# Drop any stale manifest first: a failed rebuild must never leave a manifest that
# claims payloads which are no longer consistent.
# 先删除旧 manifest：重建失败时不能留下与内容不一致的清单。
rm -f "$USB_DIR/manifest.json"

copy_tree "$SOURCE_ROOT" "$USB_DIR/$DEST_RELEASE"
if [ "$RUNTIME_KIND" = venv ]; then
    copy_tree "$VENV_DIR" "$USB_DIR/venv"
    rm -rf "$USB_DIR/wheelhouse"
else
    copy_tree "$WHEELHOUSE_DIR" "$USB_DIR/wheelhouse"
    rm -rf "$USB_DIR/venv"
fi
copy_bin "$MEDIAMTX_BIN" "$USB_DIR/third_party/mediamtx/mediamtx"
copy_bin "$CADDY_BIN" "$USB_DIR/third_party/caddy/caddy"
copy_tree "$MODELS_DIR" "$USB_DIR/models"
mkdir -p "$USB_DIR/firmware"
install -m 0644 "$FIRMWARE" "$USB_DIR/firmware/xzcit_iir_diff.bin"

MANIFEST_TMP=$(mktemp "$USB_DIR/.manifest.json.XXXXXX")
{
    printf '{\n'
    printf '  "schema_version": 1,\n'
    printf '  "bundle_format": "iir-usb-bundle",\n'
    printf '  "release_version": "%s",\n' "$RELEASE_VERSION"
    printf '  "created_at": "%s",\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)"
    printf '  "entries": {\n'
    printf '    "release_tree": "%s",\n' "$DEST_RELEASE"
    if [ "$RUNTIME_KIND" = venv ]; then
        printf '    "venv": "venv",\n'
    else
        printf '    "wheelhouse": "wheelhouse",\n'
    fi
    printf '    "mediamtx_bin": "third_party/mediamtx/mediamtx",\n'
    printf '    "caddy_bin": "third_party/caddy/caddy",\n'
    printf '    "voice_models": "models",\n'
    printf '    "firmware": "firmware/xzcit_iir_diff.bin"\n'
    printf '  }\n'
    printf '}\n'
} > "$MANIFEST_TMP"
mv -f "$MANIFEST_TMP" "$USB_DIR/manifest.json"

printf 'Bundle written: %s (release %s)\n' "$USB_DIR" "$RELEASE_VERSION"