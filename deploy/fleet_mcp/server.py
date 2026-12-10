"""Local MCP server for preparing and deploying the IIR control stack."""

from __future__ import annotations

import json
import re
import shlex
import shutil
import subprocess
import tempfile
import textwrap
from datetime import datetime, timezone
from pathlib import Path
from uuid import uuid4

from mcp.server.fastmcp import FastMCP


REPO = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
mcp = FastMCP("iir-fleet-deploy")


def _run(args: list[str], *, cwd: Path | None = None, input: str | None = None) -> str:
    result = subprocess.run(args, cwd=cwd, input=input, text=True, capture_output=True)
    if result.returncode:
        raise RuntimeError(f"{args[0]} 退出码 {result.returncode}：{result.stderr.strip()}\n{result.stdout.strip()}")
    return result.stdout


def _ssh(host: str, user: str, identity_file: str) -> list[str]:
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9.-]*", host):
        raise ValueError("主机地址必须是 IPv4 地址或主机名")
    if not re.fullmatch(r"[a-z_][a-z0-9_-]*", user):
        raise ValueError("SSH 用户名格式无效")
    args = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=7",
            "-o", "StrictHostKeyChecking=accept-new"]
    if identity_file:
        key = Path(identity_file).expanduser().resolve(strict=True)
        args.extend(["-i", str(key)])
    return [*args, f"{user}@{host}"]


INSPECT = textwrap.dedent(r"""
    import glob, json, os, platform, shutil, socket, subprocess
    from pathlib import Path

    home = Path.home()
    env = home / '.config/iir/wp5.env'
    isolation = None
    if env.is_file():
        for line in env.read_text().splitlines():
            if line.startswith('ROS_LOCALHOST_ONLY='):
                isolation = line.split('=', 1)[1]
    services = {}
    for name in ('iir-web', 'iir-web-bridge', 'iir-chassis', 'iir-nav',
                 'iir-camera', 'iir-camera-bridge', 'iir-mapping', 'iir-audio'):
        result = subprocess.run(['systemctl', '--user', 'is-active', name + '.service'],
                                text=True, capture_output=True)
        services[name] = result.stdout.strip() or result.stderr.strip()
    manager = subprocess.run(['systemctl', '--user', 'show-environment'],
                             stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
    root = Path('/opt/iir')
    result = {
        'hostname': socket.gethostname(), 'architecture': platform.machine(),
        'user_manager': manager.returncode == 0,
        'wp5_env': env.is_file(), 'ros_localhost_only': isolation,
        'ros_setup': Path('/opt/ros/humble/setup.bash').is_file(),
        'ros_underlay': Path('/opt/iir/current/Master/ROS/ros2_ws/install/setup.bash').is_file(),
        'python': os.access('/opt/iir/current/venv/bin/python', os.X_OK),
        'caddy': os.access('/opt/iir/current/third_party/caddy/caddy', os.X_OK),
        'colcon': shutil.which('colcon') is not None,
        'root_writable': root.is_dir() and os.access(root, os.W_OK),
        'free_bytes': shutil.disk_usage(root).free if root.is_dir() else 0,
        'services': services,
        'devices': {'chassis': os.path.exists('/dev/iir_chassis'),
                    'lidar': os.path.exists('/dev/iir_lidar'),
                    'camera': sorted(glob.glob('/dev/v4l/by-id/*-video-index0')),
                    'mpp': os.path.exists('/dev/mpp_service')},
    }
    print(json.dumps(result, ensure_ascii=False))
""")

VERIFY_WEB = textwrap.dedent(r"""
    import http.client
    connection = http.client.HTTPConnection('127.0.0.1', 8080, timeout=5)
    connection.request('GET', '/')
    response = connection.getresponse()
    if response.status not in (200, 301, 302, 307, 308):
        raise SystemExit(f'Web HTTP 状态异常：{response.status}')
    print(f'Web HTTP 状态：{response.status}')
""")


@mcp.tool()
def inspect_robot(host: str, user: str, identity_file: str = "") -> dict:
    """只读检查单台小车的身份、ROS 环境、服务和设备。不会改变小车。"""
    result = _run([*_ssh(host, user, identity_file), "python3", "-"], input=INSPECT)
    return json.loads(result)


@mcp.tool()
def prepare_release(rockchip_runtime: str, output_dir: str) -> dict:
    """从当前 Git 提交制作部署包并离线编译 ARM64 Web 程序。

    rockchip_runtime 是已验证的 Rockchip GStreamer 运行库目录。
    output_dir 必须不存在。包不包含 wp5.env、证书私钥或 SSH 密钥。
    """
    runtime = Path(rockchip_runtime).expanduser().resolve(strict=True)
    for name in ("bin/gst-launch-1.0", "sysroot/usr/bin/gst-launch-1.0",
                 "sysroot/usr/bin/gst-inspect-1.0",
                 "prefix/lib/aarch64-linux-gnu/gstreamer-1.0/libgstrockchipmpp.so"):
        if not (runtime / name).is_file():
            raise ValueError(f"Rockchip 运行库缺少 {name}")
    output = Path(output_dir).expanduser().absolute()
    if output.exists():
        raise ValueError(f"部署包目录已存在：{output}")
    changed = _run(["git", "status", "--porcelain", "--untracked-files=all", "--",
                    "Master", "deploy"], cwd=REPO).strip()
    if changed:
        raise ValueError("部署源码有未提交修改；请先提交后再制作部署包：\n" + changed)
    sha = _run(["git", "rev-parse", "HEAD"], cwd=REPO).strip()
    _run(["cargo", "build", "--offline", "--locked", "--release", "--target",
          "aarch64-unknown-linux-musl"], cwd=REPO / "Master/Web-Next")
    binary = REPO / "Master/Web-Next/target/aarch64-unknown-linux-musl/release/web_next"
    output.mkdir(mode=0o700, parents=False)
    tree = output / "tree"
    tree.mkdir()
    with tempfile.TemporaryDirectory(prefix="iir-mcp-") as temp:
        archive = Path(temp) / "source.tar"
        _run(["git", "archive", "--format=tar", f"--output={archive}", "HEAD"], cwd=REPO)
        _run(["tar", "-xf", str(archive), "-C", str(tree)])
    destination = tree / "Master/Web-Next/target/aarch64-unknown-linux-musl/release/web_next"
    destination.parent.mkdir(parents=True)
    shutil.copy2(binary, destination)
    for name in ("bin", "prefix/lib", "sysroot"):
        target = output / "rockchip" / name
        target.mkdir(parents=True, exist_ok=True)
        _run(["rsync", "-a", str(runtime / name) + "/", str(target) + "/"])
    for name in ("stage.sh", "activate.sh"):
        shutil.copy2(tree / "deploy/fleet_mcp" / name, output / name)
    manifest = {"format": "iir-fleet-mcp-v1", "git_sha": sha,
                "created_utc": datetime.now(timezone.utc).isoformat()}
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    return {"bundle": str(output), **manifest}


@mcp.tool()
def deploy_robot(host: str, user: str, expected_hostname: str, bundle_dir: str,
                 identity_file: str = "") -> dict:
    """部署并启动单台已安装 IIR 基础环境的小车。

    会重启正在运行的控制相关服务。调用前确保小车停止且处于可维护状态。
    只接受明确指定的主机名；不修改网络、不刷写固件、不发送运动命令。
    """
    bundle = Path(bundle_dir).expanduser().resolve(strict=True)
    manifest = json.loads((bundle / "manifest.json").read_text())
    if not re.fullmatch(r"[0-9a-f]{40}", manifest.get("git_sha", "")):
        raise ValueError("部署包的 Git 提交号无效")
    report = inspect_robot(host, user, identity_file)
    if report["hostname"] != expected_hostname:
        raise ValueError(f"目标主机名是 {report['hostname']}，与指定的 {expected_hostname} 不同")
    if manifest.get("format") != "iir-fleet-mcp-v1":
        raise ValueError("部署包格式不受支持")
    if report["architecture"] != "aarch64":
        raise ValueError(f"目标架构不是 aarch64：{report['architecture']}")
    for name in ("user_manager", "wp5_env", "ros_setup", "ros_underlay", "python", "caddy", "colcon", "root_writable"):
        if not report[name]:
            raise ValueError(f"目标缺少部署前提：{name}。请先完成基础环境安装")
    if report["services"]["iir-mapping"] == "active":
        raise ValueError("目标正在建图，请先结束地图录入")
    if report["free_bytes"] < 2 * 1024**3:
        raise ValueError("目标 /opt/iir 所在分区剩余空间不足 2 GiB")
    if not report["devices"]["mpp"]:
        raise ValueError("目标未发现 Rockchip MPP 设备")
    ssh = _ssh(host, user, identity_file)
    release_entries = ("tree", "rockchip", "manifest.json", "stage.sh", "activate.sh")
    for entry in release_entries:
        if not (bundle / entry).exists():
            raise ValueError(f"部署包缺少 {entry}")
    release = "/opt/iir/web-releases/fleet-" + manifest["git_sha"][:12] + "-" + uuid4().hex[:8]
    _run([*ssh, "mkdir", "-p", "/opt/iir/web-releases"])
    _run([*ssh, "mkdir", "-m", "700", release])
    _run(["rsync", "-a", "-e", shlex.join(ssh[:-1]), str(bundle) + "/",
          f"{user}@{host}:{release}/"])
    stage_output = _run([*ssh, "bash", f"{release}/stage.sh", release, "--precheck"])
    if "TARGET_MISSING_ROS_PACKAGES" in stage_output:
        raise RuntimeError(stage_output.strip())
    build = _run([*ssh, "bash", f"{release}/stage.sh", release])
    try:
        activated = _run([*ssh, "bash", f"{release}/activate.sh", release])
    except RuntimeError as exc:
        raise RuntimeError(f"服务切换失败。备份目录：{release}/backup。{exc}") from exc
    after = inspect_robot(host, user, identity_file)
    for unit in ("iir-web", "iir-web-bridge"):
        if after["services"][unit] != "active":
            raise RuntimeError(f"部署后 {unit} 未运行。备份目录：{release}/backup")
    try:
        web_status = _run([*ssh, "python3", "-"], input=VERIFY_WEB).strip()
    except RuntimeError as exc:
        raise RuntimeError(f"Web 检查失败。备份目录：{release}/backup。{exc}") from exc
    return {"hostname": expected_hostname, "release": release,
            "git_sha": manifest["git_sha"], "build": build, "activation": activated,
            "web_status": web_status, "inspection_after": after}


if __name__ == "__main__":
    mcp.run(transport="stdio")
