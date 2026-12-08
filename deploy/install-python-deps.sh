#!/usr/bin/env bash
# Install or repair Gateway/OTA Python runtime dependencies in an existing venv.
# 在既有虚拟环境中安装或修复 Gateway/OTA 的 Python 运行时依赖。
#
# Why this script exists: install.sh refuses to overwrite an existing deployment,
# but a venv that predates the FastAPI requirements leaves Gateway and the OTA
# agent unable to start. This targeted, idempotent repair path installs only the
# declared runtime requirements and verifies the imports with the exact
# interpreter named by IIR_PYTHON.
# 存在原因：install.sh 不覆盖既有部署，但早于 FastAPI 依赖创建的 venv 会让
# Gateway 与 OTA 代理无法启动。本脚本只安装声明的运行时依赖，并用 IIR_PYTHON
# 指定的解释器校验导入，可重复执行且不重建虚拟环境。
set -euo pipefail
: "${IIR_DEPLOY_DIR:?}" "${IIR_PYTHON:?}"
root=$(cd "$IIR_DEPLOY_DIR/.." && pwd)
venv_dir=$(dirname "$(dirname "$IIR_PYTHON")")
test -x "$IIR_PYTHON" || {
    printf 'IIR_PYTHON is not executable: %s\n' "$IIR_PYTHON" >&2
    exit 1
}
test -f "$venv_dir/pyvenv.cfg" || {
    printf 'IIR_PYTHON is not inside a virtual environment: %s\n' "$venv_dir" >&2
    exit 1
}
# A venv created by some bootstrap tools has no pip; bootstrap it explicitly.
# 某些工具创建的 venv 不带 pip；这里显式引导。
if ! "$IIR_PYTHON" -m pip --version >/dev/null 2>&1; then
    "$IIR_PYTHON" -m ensurepip --upgrade
fi
pip_index_url="${IIR_PIP_INDEX_URL:-https://pypi.tuna.tsinghua.edu.cn/simple}"
"$IIR_PYTHON" -m pip install --index-url "$pip_index_url" --upgrade pip
"$IIR_PYTHON" -m pip install --index-url "$pip_index_url" \
    -r "$root/Master/Gateway/requirements.txt" \
    -r "$root/Master/OTA/requirements.txt" \
    -r "$root/Master/BLE/requirements.txt"
"$IIR_PYTHON" - <<'PY'
import fastapi
import uvicorn

try:
    import python_multipart  # noqa: F401
except ModuleNotFoundError:
    import multipart  # noqa: F401  # python-multipart compatibility module

print(f'Python runtime dependencies OK: fastapi={fastapi.__version__} uvicorn={uvicorn.__version__}')
PY