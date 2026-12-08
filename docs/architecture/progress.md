# 架构治理进度

## 已完成

| 批次 | 验证和复审 |
|---|---|
| Git 检出换行 `c79a652` | 在新 Windows worktree 复现 500 个受管文件的 CRLF，先观察 Git 检出回归测试失败，修改后 25 项仓库门禁测试通过。独立复审逐字节比较 793 个基线对象，差异仅为预期 CI 修改。此前已被 Git 转成 CRLF 的工作树切换提交后可继续持有 CRLF。保全本地改动后，使用新建 worktree 获取规范字节。 |
| BLE 连接偏好 | 先以既有实现运行两种载荷契约样例，再迁移调用方和删除重复解析、测试。Windows 171 项 BLE 测试通过，独立复审检查了字段、顺序、默认值及旧值转换。 |

## 当前验证基线

- 导入点 `eef6402` 来自本地 T3 快照，原 `master` 无提交。相比原文件树，快照仅归一化了 40 个供应商文件的换行。
- Gateway 39 项通过，ROS-free 电量与导航心跳等 33 项通过，Node 34 项通过。Windows 本地的 Gateway 测试出现已有的 `httpx2` 缺失弃用提示。
- Windows 的 OTA 完整测试在收集时报缺 `termios`。`deploy/test/test_wifi_hotspot.py` 在 Git Bash 下的临时 `hostname` 命令替换未生效，交由 Linux 验证。宿主固件、完整 ROS、Rust 和 Android 起初没有本机对应工具链。

## 治理任务池

| 状态 | 项目 | 收敛路径 / 验证 |
|---|---|---|
| 下一批 | R5 环境变量清单 | 登记仍有调用方的遗留名，使门禁直接读取 `deploy/ENV_SCHEMA.md`，删除 Python 平行清单及无调用方条目。用正负例保护登记字段。 |
| 可实施 | Python 共享层依赖方向 | R4 的文本正则只识别部分 import，并遗漏 BLE。用 AST 覆盖服务名直接、别名、同一语句导入和相对导入。扩大前先确定允许的共享依赖范围。 |
| 可实施 | Nav2 资产选择 | `nav2_asset_paths.py` 已拥有优先级算法，两个 launch 和 `run-nav.sh` 仍重复配置键和默认文件名。在已有模块收敛选择参数，保留运行时优先级和板端唯一入口。 |
| 可实施 | ROS / 底盘文档漂移 | 更新 ROS 与 UART 文档中已退役的目录与过期帧说明。生产启动的 v3 和保守的独立 launch 默认值分别有真实调用方。 |
| 可实施 | 浏览器音频状态内聚 | Mic/speaker 的 UI 初始值、事件处理、WS 回执与过期快照判断横跨 `app-teleop.js`、`app-nav-map.js`、`app-status.js` 与 `app-audio.js`。迁移到 Audio 模块，在 Node 测试覆盖成功、发送失败和迟到状态。 |
| 可实施 | 浏览器主题解析 | `canvas-map.js`、`canvas-radar.js` 各自解析当前主题，`app.js` 还有一个主题解析器。先明确显式模式和系统回退，再让 canvas 消费同批迁移后的权威结果。 |
| 需宿主验证 | Rust 模拟模块反向依赖 | 真实 ROS 和视频端点使用 `fake.rs` 的媒体槽及部分公共构建器。将共享媒体状态放入中立所有者，覆盖最近帧、快照存活与两种模式初始化，运行 Cargo。 |
| 需 Linux 验证 | 三个 Python `app` 导入冲突 | 三组 `conftest.py` 和 CI 分进程掩盖冲突。三份服务启动器明示以 `python -m app` 启动，部署测试也固化该契约。先确定双入口迁移契约，再以同进程导入与 Linux 生产启动验证。 |
| 需 ROS 验证 | ROS 循环依赖与重复字节校验 | 在包级拆解 `c50c_uart3` motion guard → `opi_robot` 雷达几何与 `opi_robot.chassis_status` → `c50c_uart3` 的反向边。UART 字节校验有独立工具调用，要保留流式解析、坏帧统计和重连边界。 |
| 需 Android 验证 | Android 重复扫描生命周期与 WS 状态解码 | Home/Settings 共享扫描流程，Home/Control 重复解码同一帧。两类业务状态投影由对应页面所有。 |
| 待确认 | 现场安全、外部健康与默认兼容 | 固件执行门限、OTA 互锁的观测来源和跨语言电量标定需要实车证据。浏览器默认同源请求 `/healthz`，Caddy 当前未路由到 Gateway，需明确健康检查的目标。遗留 env 名保留既有读取行为。 |
