# IIR 车队部署 MCP

这个 MCP 在部署电脑上运行，通过 SSH 管理一台指定的小车。它使用本地 Git 提交和本地 Rockchip GStreamer 运行库制作部署包。部署过程不需要从 GitHub 下载。

## 当前电脑

- MCP 名称：`iir-fleet-deploy`。
- Rockchip 运行库：`/mnt/data/project-ai/Embedded_Development/AiProject/.agent-codex/iir-deploy-assets/rockchip-gst`。
- Python 环境：`/mnt/data/project-ai/Embedded_Development/AiProject/.agent-codex/.venvs/iir-deploy-mcp`。
- 部署包需要使用 `prepare_release` 重新制作；运行库只需准备一次。

新开一个 Codex 会话后，可以说：“使用 iir-fleet-deploy 检查并部署 iir-2，地址是……，SSH 用户是……，密钥路径是……”。每辆车必须提供自己的地址和预期主机名。SSH 必须能够以密钥或现有 SSH agent 非交互登录；首次连接时会记录主机密钥。

## 工具

1. `inspect_robot`：只读检查主机名、CPU 架构、磁盘、ROS、服务、相机、雷达、底盘和 MPP。设备路径存在不代表数据正常。
2. `prepare_release`：从当前 Git 提交离线编译 ARM64 Web 程序，加入代码和 Rockchip 运行库，生成新的部署包。`Master` 或 `deploy` 有未提交修改时会停止。`output_dir` 必须不存在。
3. `deploy_robot`：再次检查主机名和环境，上传部署包，在目标机编译 ROS 包并验证 MPP 插件及 Caddy 配置，再切换配置。重启部署前处于运行状态的服务，并启动 Web、HTTPS 和 Web 桥。服务依赖可能由 systemd 启动。配置、已有单元和原运行服务列表保存在该发布目录的 `backup/`。

示例参数：

```json
{"rockchip_runtime":"/mnt/data/project-ai/Embedded_Development/AiProject/.agent-codex/iir-deploy-assets/rockchip-gst","output_dir":"/mnt/data/project-ai/Embedded_Development/AiProject/.agent-codex/iir-deploy-assets/release-新版本"}
```

```json
{"host":"小车IP","user":"SSH用户名","expected_hostname":"iir-2","bundle_dir":"/mnt/data/project-ai/Embedded_Development/AiProject/.agent-codex/iir-deploy-assets/release-新版本","identity_file":"SSH私钥路径"}
```

## 现场前提和限制

- 本流程用于已安装 IIR 基础环境的小车。需要 ARM64、ROS 2 Humble、已有 `/opt/iir/current` ROS 工作区、Python 虚拟环境、Caddy、colcon、可写 `/opt/iir` 和至少 2 GiB 空间。空白系统需要先安装基础环境。
- 目标车需要先配置网络、SSH、设备权限和本车 `wp5.env`。部署保留现有证书、密码、地图、网络和相机设置；没有相机设置时使用自动识别和 1280×720。
- 部署设置 `ROS_LOCALHOST_ONLY=1`。这不代替多车 DDS 隔离实测。
- 不选择雷达或底盘串口，不刷写固件，不发送运动命令。正在建图时拒绝部署。部署会中断正在运行的控制服务，应先停止小车。
- Rockchip 运行库来自 iir-1。同型号系统之外尚未验证。目标机必须存在 `/dev/mpp_service` 且能加载 `mpph264enc`。
- HTTPS 保留目标机已有证书。需要由车队 CA 为每辆车单独签发证书，并让客户电脑信任 CA。MCP 目前不签发证书。
- MCP 不校验物理运动、雷达帧、真实对讲或长期推流稳定性。这些项目需要现场验收。
- 如切换过程中服务启动失败，工具返回错误和备份目录。检查备份与服务日志后再恢复；不会自动报告部署成功。

## 在另一台部署电脑安装

安装 Python 3、`uv`、Git、Rust ARM64 musl 目标、`rsync` 和 SSH。在项目仓库根目录使用部署环境的 Python 执行 `python -m pip install -r deploy/fleet_mcp/requirements.txt`。使用 `codex mcp add iir-fleet-deploy -- <python路径> <本目录>/server.py` 注册，再在 `~/.codex/config.toml` 的 `[mcp_servers.iir-fleet-deploy]` 段设置 `tool_timeout_sec = 3600`。网络下载遵循该电脑的代理配置，本地部署无需访问 GitHub。
