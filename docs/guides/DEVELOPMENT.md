# 本地开发与测试教程

本教程面向需要在本机修改代码、跑通单测并一次性通过 CI 的开发者，覆盖编码与架构门禁、6 大子系统构建测试命令以及分支协作约定。

## 1. 提交前必跑的两道仓库门禁

无论修改哪个子系统，提交前都建议先执行以下两条纯标准库静态检查（不联网，通常 3 秒内完成）：

```bash
# 编码门禁：强制 UTF-8（无 BOM）+ LF 换行符（拒绝 CRLF / GBK）
python3 scripts/check_encoding.py

# 架构门禁：机器强制执行 R1–R6 边界规则
python3 scripts/check_architecture.py
```

### R1–R6 架构门禁常见避坑清单

| 规则 | 核心要求 | 常见踩坑 |
|---|---|---|
| **R1** | 禁止复活已退役子系统 | 不要重新创建 `Master/Web/`、`iir_navigation_vision/` 等已退役目录 |
| **R2** | 测试卫生 | `deploy/test/` 仅放测试文件；测试代码中禁止写死宿主机绝对路径 |
| **R3** | 日志纪律 | Rust `Web-Next` 生产代码禁止裸 `println!`/`eprintln!`（测试与 `logging.rs` 除外）；Python `Gateway/OTA/BLE/ROS/iir_common` 禁止直接 `print()` |
| **R4** | 模块边界与体积棘轮 | Python 各服务互相独立，`iir_common` 不得反向导入业务服务，禁止顶层裸 `import app` 与静态导入环；`ros/*.rs`（非 `tests.rs`）和 `web/js/*.js` 单文件 **≤ 800 行** |
| **R5** | 环境变量命名 | 新增环境变量统一使用 `IIR_*` 前缀并在 `deploy/ENV_SCHEMA.md` 登记；禁止随意新增 `OPI_*` / `WEB_*` |
| **R6** | 独立服务边界 | `iir.target` 与 OTA 单元之间禁止直接生命周期耦合；`iir.target` 必须以 `Wants=` 引入 `iir-chassis.service` |

---

## 2. 分模块本地构建与测试

### 2.1 STM32 底盘固件（宿主单测 + ARM 交叉编译）

核心算法（`App/protocol/`、`safety/`、`kinematics/`、`control/`）与 HAL 解耦，**不需要 STM32 开发板**就能在本机跑完整 CTest 与 C/Python 协议互操作测试：

```bash
# 宿主单测（需要 CMake >= 3.22、Ninja、GCC、Python 3）
cmake --preset host-test
cmake --build --preset host-test
ctest --preset host-test --output-on-failure

# 交叉编译实车固件（需要 arm-none-eabi-gcc）
cmake --preset stm32-diff-release
cmake --build --preset stm32-diff-release
```

调试版固件可使用 `stm32-diff-debug` 预设，预设定义见根目录 `CMakePresets.json`。

### 2.2 Rust `Web-Next` 与浏览器控制台

```bash
cd Master/Web-Next

# 格式、静态检查与单元测试
cargo fmt --check
cargo clippy --all-targets
cargo test --locked -- --test-threads=1

# 前端 JS 单元测试与语法检查（原生 JS，无 npm 构建步骤）
node --test web/test/*.test.js 2>/dev/null || true
find web -name '*.js' -print0 | xargs -0 -n1 node --check
```

> 发布到 OrangePi 5 Pro 时使用 `aarch64-unknown-linux-musl` 交叉编译目标（与 `.github/workflows/ci.yml` 一致）。

### 2.3 Python 业务服务（Gateway / OTA / BLE）与部署测试

> **测试依赖提示**（见 `pytest.ini`）：Starlette 1.10 的 `TestClient` 优先使用 `httpx2`，本地搭建测试环境请安装 `httpx2` 而不是旧版 `httpx`。

```bash
# 1. 仓库级门禁与元数据测试
python3 -m pytest tests --ignore=tests/firmware_unit -q

# 2. Gateway / OTA / BLE 各自服务单元测试（在仓库根目录执行，使用限定包名）
python3 -m pytest Master/Gateway/tests Master/OTA/tests Master/BLE/tests -q

# 3. 部署与车队契约测试（部分用例依赖 Linux 路径/工具）
python3 -m pytest deploy/test deploy/fleet_mcp/test_server.py -q
```

> 说明：完整 OTA 刷写相关测试依赖 Linux TTY/PTY，建议在 Linux 或 WSL2 / 容器中运行。

### 2.4 ROS 2 Humble 工作区

需在 ROS 2 Humble 环境下（如 Ubuntu 22.04 或 `ros:humble-ros-base` 容器）执行：

```bash
source /opt/ros/humble/setup.bash
cd Master/ROS/ros2_ws
colcon build --symlink-install
colcon test
colcon test-result --verbose
```

部分纯 Python 算法测试（如雷达几何、电量估算、Nav2 心跳）可脱离 ROS 运行，详见 `.github/workflows/ci.yml` 中的 `gateway-and-deploy-test` 与 `ros2-build-and-test` 任务。

### 2.5 Android 伴生应用

仓库按设计不包含 Gradle Wrapper JAR（需本地已安装 JDK 17、Gradle 8.9 与 Android SDK 35）：

```bash
cd Master/Android
gradle testDebugUnitTest assembleDebug
```

### 2.6 Caddy 配置校验

修改 `deploy/Caddyfile` 后可用 Docker 镜像本地验证语法与路由：

```bash
docker run --rm -v "$PWD/deploy/Caddyfile:/etc/caddy/Caddyfile:ro" caddy:2-alpine caddy validate --config /etc/caddy/Caddyfile
```

---

## 3. 分支与协作规范

1. **分支策略**：日常开发与文档更新统一在 `dev` 或 `dev/*` 分支推进（推送即触发 CI）；合并至主干或特性分支前需确保 CI `ci-gate` 全部通过（CI 会校验 PR 源分支为 `dev` 或 `dev/*`）。
2. **多 Agent / 多分支并行**：如需同时在多个分支工作，请使用 `git worktree` 并在主仓库**同级目录**放置工具缓存，不要把 `.agent-*` 等缓存目录嵌套进源码树。
3. **提交前自检清单**：
   - 新增/修改的文本文件均为 **UTF-8（无 BOM）+ LF**；
   - 新增配置变量已同步更新 `deploy/ENV_SCHEMA.md` 与 `deploy/wp5.env.example`；
   - `python3 scripts/check_encoding.py` 与 `python3 scripts/check_architecture.py` 全部通过。
