"""Behavior contract of deploy/ensure-site-env.sh (idempotent site-env guard).

守护脚本的行为契约：补缺失项、保留已有值、幂等、--check 校验、不回显文件内容。
"""

import os
import stat
import subprocess
from pathlib import Path

SCRIPT = Path(__file__).resolve().parent.parent / "ensure-site-env.sh"

REQUIRED = ("ROS_LOCALHOST_ONLY=1", "IIR_CAMERA_DEVICE=/dev/iir_camera")


def run(args, env_file, mode="apply"):
    """Run the guard script against an isolated env file path.

    以隔离的环境文件路径运行守护脚本。
    """
    env = dict(os.environ, IIR_SITE_ENV_FILE=str(env_file))
    return subprocess.run(
        ["bash", str(SCRIPT), *args],
        env=env,
        capture_output=True,
        text=True,
        timeout=30,
    )


def test_appends_missing_keys_and_sets_permissions(tmp_path):
    """Fresh file gets both keys and 0600 permissions.

    全新文件补齐两个键并落到 0600 权限。
    """
    env_file = tmp_path / "wp5.env"
    result = run([], env_file)
    assert result.returncode == 0
    text = env_file.read_text(encoding="utf-8")
    for required in REQUIRED:
        assert required in text.splitlines()
    assert stat.S_IMODE(env_file.stat().st_mode) == 0o600


def test_idempotent_and_preserves_existing_values(tmp_path):
    """Existing values and unrelated keys survive; reruns add nothing.

    已有值与无关键保持原样；重复运行不重复追加。
    """
    env_file = tmp_path / "wp5.env"
    env_file.write_text(
        "IIR_ADMIN_TOKEN=keep-me-secret\nIIR_CAMERA_DEVICE=/dev/video0\n",
        encoding="utf-8",
    )
    first = run([], env_file)
    second = run([], env_file)
    assert first.returncode == second.returncode == 0
    lines = env_file.read_text(encoding="utf-8").splitlines()
    assert lines.count("ROS_LOCALHOST_ONLY=1") == 1
    assert "IIR_CAMERA_DEVICE=/dev/video0" in lines
    assert "IIR_ADMIN_TOKEN=keep-me-secret" in lines
    assert "keep-me-secret" not in first.stdout + first.stderr
    assert "keep-me-secret" not in second.stdout + second.stderr


def test_check_mode_fails_on_missing_key(tmp_path):
    """--check reports missing keys and exits 1 without writing.

    --check 只报告缺失并返回 1，不写文件。
    """
    env_file = tmp_path / "wp5.env"
    env_file.write_text("ROS_LOCALHOST_ONLY=1\n", encoding="utf-8")
    before = env_file.read_text(encoding="utf-8")
    result = run(["--check"], env_file)
    assert result.returncode == 1
    assert "missing: IIR_CAMERA_DEVICE" in result.stderr
    assert env_file.read_text(encoding="utf-8") == before


def test_check_mode_passes_when_complete(tmp_path):
    """--check exits 0 once both keys exist with any value.

    两个键均存在（值不限）时 --check 返回 0。
    """
    env_file = tmp_path / "wp5.env"
    env_file.write_text(
        "ROS_LOCALHOST_ONLY=0\nIIR_CAMERA_DEVICE=/dev/video5\n",
        encoding="utf-8",
    )
    assert run(["--check"], env_file).returncode == 0


def test_check_mode_fails_when_file_missing(tmp_path):
    """--check on a missing env file fails without creating it.

    环境文件缺失时 --check 失败且不创建文件。
    """
    env_file = tmp_path / "missing" / "wp5.env"
    result = run(["--check"], env_file)
    assert result.returncode == 1
    assert not env_file.exists()