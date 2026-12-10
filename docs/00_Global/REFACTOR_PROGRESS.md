# 重构进度跟踪（REFACTOR_PROGRESS）

> 状态图例：`已完成` ｜ `待执行` ｜ `进行中`
> 本文件记录“架构降熵重构”6 个波次的任务池与验收标准，作为后续各波唯一的进度事实源。

## 总览

| 波次 | 主题 | 状态 | 关键产物 |
| --- | --- | --- | --- |
| Wave 0 | 测试基线清零、实验脚本清理与架构决策建档 | 已完成 | 4 个 commit（含返工）、本文件、ADR-001；已合入 `main` `e5842fa` |
| Wave 1 | systemd 归一、单目导航退役与遗留 Web 退役 | 已完成 | 5 个 commit（4 个重构 + 1 个测试对齐）；已合入 `main` `fe35bb6` |
| Wave 2 | ROS 2 核心包深度模块治理 | 已完成 | 2 个重构 commit + 文档；双 arbiter 去重、节点纯逻辑拆分；已合入 `main` `79bcf7c` |
| Wave 3 | Master/Web-Next 深度模块拆解与基线修绿 | 已完成 | 5 个 commit（`b6bf2a8`…`39072ec`）；ros.rs 7 子模块、结构化日志、app.js 4 域拆分；已合入 `main` `39072ec` |
| Wave 4 | Gateway/OTA 边界收口、Bridge 去重与配置 SSOT | 已完成 | 4 个 commit（`ff40e95`…`b14b2bf`）；鉴权归一+浅封装清理、bridge QoS 去重、ENV_SCHEMA+ADR-002；已合入 `main` `b14b2bf` |
| Wave 5 | arch-check 机器强制架构门禁合闸 | 已完成 | 2 个 commit（`6b282ac`…`28e65a9`）；6 类门禁 R1–R6 + 23 例负向单测 + CI 接入；已合入 `main` `28e65a9` |
| Wave 6 | 清除不存在的物理外设死代码（D50A/物理急停/物理 SOS） | 已完成（待确认合入） | 3 个 commit；删 D50A/PE4/PE5 死代码，软件安全零降级，协议 reserved 兼容 |

## Wave 0 — 测试基线清零、实验脚本清理与架构决策建档（已完成）

**范围**：仅测试卫生、0 引用实验脚本、重复杂项清理与基线清零；不动生产功能代码与 `deploy/systemd/`。

**产出（分批独立 commit）**

- `969d63b chore(w0): remove unreferenced eval scripts, obsolete depth probes, and duplicate files`
- `5aab4a4 test(w0): eliminate dead external-path tests and burn down ros2 test baseline to zero`
- `f0be0e3 docs(w0): add refactor progress tracker and ADR-001 architectural decisions`
- `e5842fa test(w0): fix ros2 test pollution and remove external-firmware harness leaks`（docker 权威验证后的返工：删除硬编码宿主机路径 harness、修复 rclpy 隔离等）

**验收标准**

- [x] `deploy/test/eval_*.py`、`output/wp4-depth-static-20261128/`、重复 HANDOVER、重复 qos 脚本经 `rg` 确认 0 引用后删除
- [x] `.github/ros2-test-baseline.txt` 豁免条目 0 条
- [x] 类别 A 死测试删除、类别 B 断言对齐现役 50 字节协议与现役接线
- [x] `scripts/check_encoding.py` 全仓通过（UTF-8 无 BOM + LF）
- [x] `deploy/test`、`Master/Gateway/tests`、`Master/OTA/tests` 通过
- [x] docker（`c50c-humble` + `colcon`）验证 ROS 全包 0 失败
- [x] 已合入并推送 `main`（`origin/main` = `e5842fa`）

## Wave 1 — systemd 归一、单目导航退役与遗留 Web 退役（已完成）

**范围**：三套 systemd 归一与端口/路由 SSOT；退役单目视觉导航避障；退役双份遗留 Web 控制台。遵守 ADR-001 与实机红线。

**产出（分批独立 commit）**

- `827c253 refactor(w1): unify systemd units under deploy/ and enforce port map SSOT`
  - `iir-rknpu-dbgperm.service` 迁入 `deploy/systemd/`（系统级单元，`install.sh` 用户单元安装循环跳过它）
  - 删除 `Master/ROS/systemd/`（整目录）与 `Master/Web-Next/deploy/c50c-web-*.service`
  - 修复 `deploy/PORT_MAP.md`（断行、OTA `8090`、`/media/*`）；新增 Caddyfile / PORT_MAP / 各服务默认端口三方一致性契约测试
- `278156d refactor(w1): retire monocular vision navigation package and vision costmap layer`
  - 删除 `Master/ROS/ros2_ws/src/iir_navigation_vision/` 整包
  - 删除 `vision_obstacle_layer`（`.hpp/.cpp/vision_layer_probe.cpp/costmap_plugins.xml`）及 CMake 目标
  - 清理 `nav2_params_20261120.yaml`、`robot.launch.py`、`run-nav.sh`、`install.sh`、`ci.yml`、README 中 vision 引用
  - `test_costmap_sensors.py` 仅保留 lidar / ultrasonic 两条用例
- `71d7f71 refactor(w1): retire legacy Master/Web and opi_robot/web_node copies`
  - 删除 `Master/Web/` 与 `Master/ROS/ros2_ws/src/opi_robot/opi_robot/web_node/`
  - `inspection_capture.py` 迁至 `Master/Web-Next/deploy/`，`ros_bridge_shim.py` 改为同目录导入（保生产抓拍钩子）
  - `web_node.sensors` 纯逻辑剥离为现役 `opi_robot/sensors.py`，`real_ros_diag_check.py` 改用现役模块，并新增 `test_sensors.py`
  - 清理 `setup.py`、`robot.launch.py`、`run-nav.sh` 的 `web_debug` 入口/参数；清理 `params.yaml` `web_node` 段并删除 `wp3_charging.yaml`
  - 删除 ~20 个纯 Web 测试文件；裁剪 `test_qos / test_chassis_status / test_diagnostic_level / test_entrypoints / test_interface_contract / test_motion_gate / test_ros_isolation` 中的 Web 片段；删除 `c50c_uart3/test/test_chassis_diagnostics.py`（Web 专属）
- `5540c55 test(w1): align run-nav deployment test with vision retirement`
- `docs(w1): update refactor progress after Wave 1 completion`（本次文档提交）

**删减统计**（相对 Wave 0 `e5842fa`，不含本进度文档）：**105 files changed, +162 / −25739**。

**验收标准**

- [x] 旧 systemd 栈与旧 Web 单元删除；`deploy/systemd/` 成为单一单元目录
- [x] `PORT_MAP.md` / `Caddyfile` / 服务默认端口三方一致（新增契约单测通过）
- [x] `iir_navigation_vision` 与 `vision_obstacle_layer` 全仓代码/CI/部署引用清零
- [x] `Master/Web/` 与 `opi_robot/web_node/` 删除；现役 `lidar_node/fusion_node/cam_node/qos.py/chassis_status.py/diagnostic_level.py` 及其测试保留
- [x] 生产 `ros_bridge_shim.py` 的 `inspection_capture` 依赖已剥离，未被删除
- [x] docker `colcon build`：7 包成功；`colcon test-result`：**1469 tests, 0 errors, 0 failures, 4 skipped**
- [x] `compare_ros2_tests.py`：**1466 tests, skip 4, 基线内失败 0, 新增失败 0**
- [x] `scripts/check_encoding.py`：全仓通过（UTF-8 无 BOM + LF）
- [x] `deploy/test`：48 passed, 1 skipped；`Master/Gateway/tests`：39 passed；`Master/OTA/tests`：120 passed
- [x] `Master/Web-Next`：`node --check` 10 个 JS 全部通过
- [ ] 合并 `main` 前人工确认（本波次完成后暂停，等待确认）
- 备注：`Master/Web-Next` Rust `cargo test` 有 3 个既有失败（`test_api_auth_verify_enforces_token`、`ros::tests::test_nav_result_patrol_advance_and_fail_lock`、`ros::tests::test_patrol_status_ota_contract_and_nav_readiness`）；`Master/Web-Next/src` 相对 `e5842fa` 无改动，属既有问题，不在本波次范围。

## Wave 2 — ROS 2 核心包深度模块治理（已完成）

**范围**：消除 `c50c_uart3` 同包双 `arbiter.py`、清理生产 docstring 宿主机路径；将 `uart3_node.py` / `fusion_node.py` 的纯领域逻辑剥离为高内聚纯 Python 模块，节点只保留 ROS 生命周期与接线；清理生产裸 `print()`。

**产出（分批独立 commit）**

- `97ac9e0 refactor(w2): unify c50c_uart3 arbiter implementation and remove legacy duplicate`
  - 顶层 `c50c_uart3/arbiter.py`（600 行）经全仓 `rg` 确认 **0 引用**（现役调用方全部使用 `chassis_cmd.arbiter`，906 行的四路输入权威实现），按 Deletion Test 直接删除，不保留浅转发副本。
  - 清理 `chassis_cmd/__init__.py`、`session.py`、`arbiter.py` docstring 中残留的 `/home/snow/...` 宿主机路径（`c50c_uart3` 生产模块已清零）。
- `f77d2a0 refactor(w2): separate pure domain logic from ROS node shells in uart3_node and fusion_node`
  - 新增 `opi_robot/fusion_node/pure.py`：角度归一、帧龄解析、运动方向、航向 PI 修正、诊断 state 解析（均不依赖 rclpy）。
  - 新增 `c50c_uart3/uart3_payloads.py`：底盘诊断字段、安全状态推导、超声测距换算（纯组装，无 rclpy 类型）。
  - `fusion_node.py` 1310 → **1205** 行（−105）；`uart3_node.py` 1306 → **1281** 行（−25）；公开函数名经 `fusion_node` 重导出保持测试 API 不变。
  - 修复拆分中发现的类型等价问题：`DiagnosticStatus.level` 为单字节 `bytes`，纯函数按 `bytes([0/1/2])` 返回，保持与 `DiagnosticStatus.OK/WARN/ERROR` 完全一致。
- Commit 3（裸 `print()` 清理）：经扫描，`c50c_uart3/opi_robot/c50c_odom/iir_vision_rknn/iir_interaction` 非测试生产代码中，唯一 print 全部位于 **CLI 入口**（`opi_robot/scripts/*` 与 `iir_interaction/asr.py` 的 `interaction_asr` 入口），且 `asr.py` 的 stdout/stderr JSON 为测试与运维消费的结构化事件契约（`test_asr.py` 直接断言）。按“CLI 工具入口除外”规则，本波无合规替换目标，未产生代码改动。
- `docs(w2): update refactor progress after Wave 2 completion`（本次文档提交）

**合入**：`refactor/w2-ros2-core` 三提交（`97ac9e0` / `f77d2a0` / `79bcf7c`）经 `--ff-only` 快进合入 `main`，`origin/main` = **`79bcf7c`**；本地 `dev` 同步至 `79bcf7c`（未推送）；已清理 `../wt-refactor-w2` 工作树与本地 `refactor/w2-ros2-core` 分支。

**行数/删减**（相对 `fe35bb6`）：8 files changed, **+231 / −762**；删除 600 行旧 `arbiter.py`，新增 200 行纯逻辑模块，两个大节点净减 130 行。

**验收标准**

- [x] 双 `arbiter.py` 经 Deletion Test 裁决为旧/新两代重叠实现，0 引用的旧副本已删除；现役全部使用 `chassis_cmd.arbiter`
- [x] `c50c_uart3` 生产 docstring 无 `/home/snow` 残留
- [x] `uart3_node.py` / `fusion_node.py` 纯逻辑剥离至高内聚模块，公开接口与行为等价
- [x] 全包 docker `colcon build` 7 包成功；`colcon test-result` **1469 tests, 0 errors, 0 failures, 4 skipped**
- [x] `scripts/check_encoding.py` 全仓通过（UTF-8 无 BOM + LF）
- [ ] 合并 `main` 前人工确认（本波次完成后暂停，等待确认）

## Wave 3 — Master/Web-Next 深度模块拆解与基线修绿（已完成，待确认合入）

**范围**：先修绿 `Master/Web-Next` 既有 3 个 `cargo test` 失败建立 100% 绿灯基线；将 3556 行 `ros.rs` 拆为 7 个高内聚深子模块；统一 Rust 生产日志（消除 19 处裸 `eprintln!`）；按功能域拆分 1860 行前端 `app.js`。严守对外 HTTP/WS 路由、JSON 字段、REP-103 转向符号、手动接管 `nav_cancel`、单页认证流 100% 兼容；零 npm 构建（原生 IIFE）；UTF-8 无 BOM + LF；`asr.py` CLI JSON 事件契约保持原样不改。

> 波次编号对账：本文件旧 Wave 3 主题为「单一语言极简原则落地」，本轮实际执行为「Master/Web-Next 深度模块拆解与基线修绿」；旧「单一语言极简」并入后续收口议题保留，Wave 4/5 仍待执行，历史内容不删除。

**产出（分批独立 commit；基于最新 `main` 的隔离工作树 `../wt-refactor-w3`，分支 `refactor/w3-web-next`）**

- `b6bf2a8 fix(w3): repair three pre-existing Web-Next cargo test failures`
- `d6017b2 refactor(w3): split monolithic ros.rs into cohesive deep submodules`
- `f7a5df9 refactor(w3): replace raw eprintln calls with structured logging in Web-Next`
- `05247e0 refactor(w3): modularize Web-Next frontend app.js by feature domain`
- `docs(w3): update refactor progress after Wave 3 completion`（本次文档提交）

**3 个既有 cargo test 根因（Commit 1）**

本机以 CI 口径 `--test-threads=1` 实测稳定 63/63，但默认并行 `cargo test` 稳定复现 60/63（3 failed，失败集合随调度浮动，典型为 `test_nav_result_patrol_advance_and_fail_lock` / `test_patrol_status_ota_contract_and_nav_readiness` / `test_on_manual_takeover_cancels_active_nav_goal`）。根因为跨模块测试共享进程级 `OnceLock` 全局态（`safety::HUB.control`、`ros::RAW/QUEUE/INTENT/ACKS`），而 `TEST_LOCK` 仅存在于 `ros::tests`，`main::tests` / `ws_control::tests` 未共享同一把锁：并行时持锁期间 panic 使 Mutex 中毒（`PoisonError`）连锁污染；且测试间无全局重置，随机顺序残留状态使巡逻派发失效（`sending_rid` unwrap None）。加固：新增 `src/test_support.rs` 全局 `GLOBAL_TEST_LOCK` 统一串行、`ros::reset_globals_for_test()` + `safety::Hub::reset_for_test` 消除顺序依赖、async 测试跨 `await` 持锁处精确 `#[allow(clippy::await_holding_lock)]`。**未弱化任何断言**（无 assert 删除/放宽、无 `#[ignore]`）。

**拆分前后行数对比**

| 对象 | 前 | 后 |
| --- | --- | --- |
| `src/ros.rs` | 3556 | 拆为 `src/ros/` 7 文件：`mod.rs` 174 / `model.rs` 298 / `queue.rs` 248 / `inputs.rs` 464 / `patrol_nav.rs` 696 / `status.rs` 505 / `http.rs` 136（另 `tests.rs` 1104 测试独立）；合计约 3625 |
| `web/js/app.js` | 1860 | shell 605 + `app-teleop.js` 227 + `app-nav-map.js` 312 + `app-audio.js` 149 + `app-status.js` 711；合计约 2004 |
| `src/safety.rs` / `src/ws_control.rs` | 1616 / 1324 | 克制不拆（无清晰可独立单测的纯片段；对外符号零改动） |
| 新增 | — | `src/logging.rs`、`src/test_support.rs` |

**全量本地验证（`refactor/w3-web-next`，合入前）**

- `cargo fmt --check`：通过；`cargo clippy --all-targets`：warning 数 = 基线 55（无新增）
- `cargo test`：**65 passed / 0 failed**（并行与单线程；含新增 `logging` 2 项纯函数测试，原 63 项保持）
- `cargo build --release` 与 `aarch64-unknown-linux-musl` 交叉编译：均成功；`Cargo.toml`/`Cargo.lock` 零 diff
- 前端：14 个 `web/js/*.js` 全部 `node --check` 通过；`web/test/*.cjs` 16 项全通过（inspection 1 + interaction 10 + ota 5）；`include_str!` 14 = 文件数；`--fake` 服务冒烟 4 个新 JS 与 index 均 HTTP 200
- `python3 scripts/check_encoding.py`：全仓通过（UTF-8 无 BOM + LF）；`asr.py` 无改动

**验收标准**

- [x] 3 个既有 `cargo test` 失败修复，默认并行与单线程 `cargo test` 全绿
- [x] `ros.rs` 拆为 7 个深子模块，对外 `crate::ros::*` 与红线语义零变化（`nav_cancel` 27=27，`apply_*` 17=17）
- [x] 19 处裸 `eprintln!` 全部替换为结构化日志（`eprintln` 计数 0），零新增依赖
- [x] `app.js` 按 4 域拆分，零构建 IIFE + `C50C.App.*`，`node --check`/cjs 全通过
- [x] 红线 10 项（路由 / JSON / REP-103 / `nav_cancel` / 认证 / 零构建 / 编码 / 注释 / 依赖 / `asr.py`）逐项核对
- [ ] 合并 `main` 前人工确认（本波次完成后暂停，等待确认）
- 备注：本环境无 GUI，前端浏览器交互冒烟未执行，建议上机复核；`app.js` shell 605 行略高于 520 目标（保留跨域 util 与单页认证流，属合理保留）。

## Wave 4 — Gateway/OTA 边界收口、Bridge 去重与配置 SSOT（已完成）

**范围**：收口 `Master/Gateway` 与 `Master/OTA` 职责边界并统一管理员鉴权、按 Deletion Test 清理浅封装；消除 `ros_bridge_shim.py` 与 `opi_robot` 重复的 QoS 解析；建立环境变量权威清单（`deploy/ENV_SCHEMA.md`）与 ADR-002 Gateway 边界评估。严守对外路由/JSON 契约、systemd 解耦、`run-bridge.sh` 与 `/opt/iir/current` 路径、UTF-8 无 BOM+LF、注释先英后中。

**产出（基于 `main` `39072ec` 的隔离工作树 `../wt-refactor-w4`，分支 `refactor/w4-gateway-ota-bridge`）**

- `ff40e95 refactor(w4): tighten Gateway/OTA boundaries, unify auth logic, and remove shallow wrappers`
- `a7d8c9a refactor(w4): deduplicate ros_bridge_shim parsing and clarify bridge module boundaries`
- `074e984 docs(w4): add ENV_SCHEMA authority index and ADR-002 Gateway boundary assessment`
- `docs(w4): update refactor progress after Wave 4 completion`（本次文档提交）

**合入与推送**：`refactor/w4-gateway-ota-bridge` 四提交（`ff40e95`/`a7d8c9a`/`074e984`/`b14b2bf`）经 `--ff-only` 快进合入 `main` 并推送（`39072ec..b14b2bf`，`origin/main=b14b2bf`）；本地 `dev` 对齐；已清理 `../wt-refactor-w4` 与本地分支。

**改动摘要**

- Gateway `ota_state.py` 确认 OTA 只读遥测边界并补注释；删除 OTA `host_updater.py`/`model_updater.py` 两个 7 行浅封装（全仓 0 引用，真实实现在 `backends.py`）；新增 `Master/iir_common/{__init__,auth}.py` 统一管理员 Bearer 鉴权（`secrets.compare_digest` + fail-closed 401 + `WWW-Authenticate`），Gateway/OTA `authorize` 改为调用并保留各自 detail 文案与 OTA 启动期空令牌检查；两服务裸 `print()` 审计 0 目标。iir_common 部署/CI 集成：`run-gateway.sh`/`run-ota-agent.sh` 注入 `PYTHONPATH=$root/Master`，两 `tests/conftest.py` 注入 `Master` 路径，`ci.yml` compileall 增列 `Master/iir_common`，`install.sh` 增 iir_common 存在性 fail-fast 守卫。
- `ros_bridge_shim.py` 删除本地 QoS（`SENSOR_QOS_SPEC`/`STATUS_*`/`sensor_qos`/`status_qos`）改为 `from opi_robot.qos import ...` 复用单一真源；`map_qos()` 保留本地；诊断解析本地受控保留（订阅/发布端语义不等价）；测试补 `opi_robot` 路径与 `rclpy.qos` 桩。
- 新增 `deploy/ENV_SCHEMA.md`（环境变量 SSOT）与 `docs/00_Global/ADR-002_GATEWAY_BOUNDARY.md`（倾向保留 Python Gateway 独立服务，纠正归档为 JSONL 非 SQLite）。

**删减/新增统计**（相对 `39072ec`）：Commit 1 共 13 files `+123/−30`（删 2 浅封装、新增 iir_common 2 文件）；Commit 2 共 2 files `+35/−33`（QoS 去重）；Commit 3 新增 2 文档 `+209` 行。

**全量本地验证**

- pytest `Master/Gateway/tests` **39 passed**；`Master/OTA/tests` **120 passed**；`deploy/test` **48 passed, 1 skipped**
- `w0ros` Docker 权威复现：colcon build 7 包成功；colcon test **1469 tests, 0 errors, 0 failures, 4 skipped**；`compare_ros2_tests.py` **新增失败 0**
- `Master/Web-Next` `cargo test` **65 passed / 0 failed**；`node --check` 14 JS 全通过；`scripts/check_encoding.py` 全仓通过（0 违规）
- 红线：对外路由/JSON 未改；`iir-ota-agent` 独立、`iir-chassis` 无 `Wants=` 解耦；`run-bridge.sh` 与 `/opt/iir/current` 未改；UTF-8 无 BOM+LF；`asr.py`/硬件未动

**验收标准**

- [x] Gateway/OTA 边界清晰、OTA 为唯一 OTA 状态写入者
- [x] 浅封装按 Deletion Test 删除，调用方/测试同步、无断链
- [x] 管理员鉴权归一且有测试覆盖（401/`WWW-Authenticate`/fail-closed）
- [x] `ros_bridge_shim` QoS 去重、诊断解析受控保留、部署边界不断裂
- [x] `ENV_SCHEMA` 与 `ADR-002` 落地
- [x] 合并 `main` 前人工确认（已合入 `b14b2bf`）

## Wave 5 — arch-check 机器强制架构门禁合闸（已完成，arch-check 合闸；待合入 main）

**范围**：以可执行静态门禁把前四个波次确立的架构约束固化为 CI 红灯棘轮——退役体系禁止复活、测试卫生、日志纪律、模块边界与体量棘轮、环境变量前缀防扩散、独立服务边界；并完成收官文档收口。不改运行时业务行为。

**产出（基于 `main` `b14b2bf` 的隔离工作树 `../wt-refactor-w5`，分支 `refactor/w5-arch-gates`）**

- `6b282ac ci(w5): add enforceable architecture gate script, negative tests, and CI integration`
- `docs(w5): finalize refactor progress summary and sync README architecture map`（本次文档提交）

**6 类门禁（`scripts/check_architecture.py`，纯标准库、只读、<5s、退出码 0/1/2 + `--json`）**

| 规则 | 对象 | 判定/阈值 | 白名单/豁免 |
| --- | --- | --- | --- |
| R1 | 退役体系复活 | 6 条退役路径/glob 不得存在 | 以 `git ls-files` 为权威源；未跟踪 `__pycache__` 不误报；无 Git 回退文件树 |
| R2 | 测试卫生 | `deploy/test/` 仅 `test_*.py`/`conftest.py`；测试文件禁 `/home/`、`robot-task-worktrees`；`ros2-test-baseline.txt` 有效行=0 | `/opt/iir`、`tmp_path` 不判 |
| R3 | 日志纪律 | Rust 生产禁裸 `eprintln!`/`println!`；Python 生产禁裸 `print(` | 排除 `#[cfg(test)]`、`logging.rs`；`opi_robot/scripts/`、`asr.py` |
| R4 | 边界+体量棘轮 | `iir_common` 禁 import Gateway/OTA；`ros/*.rs`(不含 `tests.rs`) 与 `web/js/*.js` ≤800 行 | 当前最大 696/711，全部通过 |
| R5 | 环境变量前缀 | 新增 `OPI_*`/`WEB_*` 访问须入白名单，否则用 `IIR_*` | 封闭 21 项存量白名单（含 `TODO(converge-to-IIR)` 4 项） |
| R6 | 独立服务边界 | `iir.target` `Requires=` 不含 `iir-ota-agent.service`、`Wants=` 含 `iir-chassis.service` | 续行合并 + 注释剔除 |

**全量收官验证**

- `python3 scripts/check_architecture.py`：exit 0，R1–R6 hits 全 0，`source=git`（零误报）
- `pytest tests/test_check_architecture.py`：**23 passed**（22 例负向/反误报矩阵 + 干净骨架 + 真实仓库直跑），无 skip/xfail
- `scripts/check_encoding.py`：全仓通过（UTF-8 无 BOM + LF，472 文件）
- `pytest Master/Gateway/tests`（39）/ `Master/OTA/tests`（120）/ `deploy/test`（48 + 1 skip）
- `Master/Web-Next`：`cargo fmt --check` 通过、`cargo test` 65 passed/0 failed、`node --check` 14 JS 通过、`web/test/*.cjs` 3 套通过
- 红线：7 个 CI Job 名/`on`/`permissions`/`concurrency` 零改动，仅追加 3 步；变更面仅 5 文件（脚本/测试/CI/两文档）

**验收标准**

- [x] 6 类门禁真实仓库零误报（R1–R6 hits=0），注入违规精准拦截（exit≠0）
- [x] 负向单测 23 例全通过，无 xfail/skip
- [x] CI 追加到 `encoding-check`，既有 7 Job 零破坏
- [x] 文档收口（进度总表 + README 结构同步）
- [ ] 合并 `main` 前人工确认（本波完成后暂停，等待确认）

## Wave 6 — 清除不存在的物理外设死代码（D50A / 物理急停 / 物理 SOS）（已完成，待确认合入）

**范围**：删除实车不存在的物理外设死代码——D50A RS485 监控驱动与轮询、物理急停 GPIO（PE4）、物理 SOS 按键（PE5）；完整保留软件急停（Web/ROS SET_SOS）、USART3 通信超时保护、电池欠压（UV）门控、上位机锁停；保持 protocol_v3 50 字节线协议兼容（D50A/SOS 占位改 reserved 恒 0）。

**产出（基于 `main` `28e65a9` 的隔离工作树 `../wt-refactor-w6`，分支 `refactor/w6-retire-phantom-peripherals`）**

- `4ff8727 refactor(w6): remove non-existent D50A RS485 driver and dead polling code`
- `3f91572 refactor(w6): remove dead physical E-stop GPIO and physical SOS button logic`
- `ci(w6): guard retired D50A path in arch-check and update progress docs`（本次文档提交）

**改动摘要**：删除 `Drivers/BSP/{d50a_rs485,sos_button}` 两驱动目录；移除 D50A（USART2/PD5/PD6/`huart2_d50a`/`IIR_D50A_*`/`d50a_fault`）与 PE4（`IIR_EN`/`BSP_Motor_IsHwEnabled`/`hw_enable_pin_high`）、PE5（`IIR_SOS`/`EXTI9_5`/`BSP_Sos_*`/`physical_sos_*`）相关初始化/中断/去抖/安全输入/判定；`IIR_Safety_SetRemoteSos` 收敛为 `(state, active)`；上位机仅 `protocol_v3_ext.py` 文案改 reserved。`scripts/check_architecture.py` R1 新增 `Drivers/BSP/d50a_rs485` 退役路径 + 1 条负向单测。

**物理 vs 软件安全边界（结论）**：物理 PE4/PE5/D50A 均为实车不存在的死外设，已删除；软件急停（remote SOS→stop_flag bit1 / safety_flags bit0）、UART 500ms 超时（bit2）、UV（bit3）、HOST（bit5）**零降级完整保留**（`test_safety_and_wp2` 保留断言为证）。50B 主帧 stop_flag bit0(PE4)/bit4(D50A) 恒 0、bit1 SOS 由软件驱动；11B 扩展帧 byte[8] reserved 恒 0；字节偏移/BCC/帧尾零变化，`test_protocol_interop` 全绿。

**验收标准**

- [x] D50A/PE4/PE5 死代码删除，软件急停/超时/UV/HOST 零降级
- [x] 50 字节协议全栈兼容（偏移/BCC/帧尾零变化）
- [x] `motor_control.c`/`diff_kinematics.c`/`C50C_HAL.ioc` 零改动、未重生成 Core
- [x] host-test 全绿、STM32 交叉编译生成 .elf/.hex/.bin、arch/encoding 通过
- [ ] 合并 `main` 前人工确认（本波完成后暂停，等待确认）

## Wave 0–6 累计成果总表

| 波次 | 主题 | 提交区间 | 关键删减/新增 | 验收 |
| --- | --- | --- | --- | --- |
| Wave 0 | 测试基线清零/实验清理/ADR-001 | `e5842fa` | 存量测试失败清零、ADR-001 | 已完成 |
| Wave 1 | systemd 归一/单目导航退役/遗留 Web 退役 | `fe35bb6` | 5 commit，退役旧体系 | 已完成 |
| Wave 2 | ROS 2 核心包深度模块治理 | `79bcf7c` | 2 commit，双 arbiter 去重、节点纯逻辑拆分 | 已完成 |
| Wave 3 | Master/Web-Next 深度模块拆解与基线修绿 | `b6bf2a8`…`39072ec` | ros.rs→7 子模块、结构化日志、app.js→4 域 | 已完成 |
| Wave 4 | Gateway/OTA 边界收口/Bridge 去重/配置 SSOT | `ff40e95`…`b14b2bf` | 删 2 浅封装、新增 iir_common、ENV_SCHEMA、ADR-002 | 已完成 |
| Wave 5 | arch-check 机器强制架构门禁合闸 | `6b282ac`…（本次） | 6 类门禁 + 23 负向单测 + CI 合闸 | 已完成（待合入） |

## 收官结论

本轮 7 波次系统性架构降熵治理完成：从测试基线（Wave 0）、体系退役（Wave 1）、ROS 核心治理（Wave 2）、Web-Next 深拆（Wave 3）、服务边界与配置 SSOT（Wave 4）、以 `scripts/check_architecture.py` 把约束固化为 CI 红灯棘轮（Wave 5），到清除实车不存在的 D50A/物理急停/物理 SOS 死外设（Wave 6，软件安全零降级、50 字节协议 reserved 兼容）。架构约束自此由机器强制守护：退役体系不得复活、测试保持卫生、日志统一、模块边界与体量受控、环境变量前缀收敛、独立服务边界不被破坏，外设与软件安全边界清晰。**本轮治理收官。**