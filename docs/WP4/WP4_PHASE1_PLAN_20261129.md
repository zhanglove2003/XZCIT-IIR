# WP4 Phase 1 只读计划文档：巡逻抓拍闭环部署与验收（2026-11-29）

- **状态**：待批准。批准前不改任何代码、不部署、不建分支、不动车。
- **依据**：`/mnt/data/snow-data/下载/wp4.md`（WP4 指导交接任务书，2026-11-29）§3 Step 0、§4 阶段一。
- **工作区**：`/home/snow/.codex/worktrees/wp4-live-acceptance/inspection-robot`（detached HEAD `e00a435`，未提交改动 24 文件 + 6 未跟踪）。
- **前序报告**：`docs/WP4/WP4_LIVE_ACCEPTANCE_20261128.md`（§9：用户已取消人员识别与模型重转，目标为纯抓拍）。

---

## 1. Step 0 只读核对快照（2026-11-29 10:2x–10:5x，全部为本次新查询）

### 1.1 服务与进程（板端 opi，systemd --user）
- running：iir-chassis / iir-gateway / iir-https(Caddy) / iir-mediamtx / iir-nav / iir-ota-agent / iir-vision-rknn / iir-web-bridge / iir-web。
- **iir-pulse：failed**（已知预存音频故障，语音停用，控制台不受影响；web 重启时需按 §4.3 绕过弱依赖）。
- `pgrep -cx web_next` = 1，`pgrep -cx caddy` = 1，无孤儿进程。
- ROS 2 节点 36 个全部在位（amcl / controller_server / bt_navigator / nav_relay / c50c_uart3_node / camera_node / lidar_node / fusion_node / iir_vision_rknn / iir_gateway_capture_client / web_bridge_shim 等）。

### 1.2 运行参数（任务书 §3.2）
- `/local_costmap/local_costmap` 参数 **`vision_layer.enabled = False`**（ros2 param get 现查）✓
- `wp5.env` 无 `IIR_CAMERA_CALIB` / `IIR_GROUND_CALIB` / `IIR_NAV_VISION_*` 覆盖 → 候选标定未激活、导航视觉禁用 ✓
- 板端 `/fusion_node` 超声波阈值仍为 0.05/0.10 m（Phase 2 范围）

### 1.3 视频流与媒体路由（任务书 §3.3、§4.1.4）
- `/image_raw/compressed` 稳定 **29.8–30.3 Hz**（window 20，std ≈ 0.005s）。
- `https://192.168.1.106:8443/` HTTP 200。
- `/media/` 转发实测：既有抓拍原图 / 标注图 / JSON 经 8443 全部 **HTTP 200**（20261126T094204_472952Z-95378c.*）→ Caddyfile 热修复仍生效。

### 1.4 本地 vs 板端差异（指纹 + 逐行 diff；`+` = 本地工作Tree）

| 文件                                          | 板端现状                                         | 本地差异                                                                                    | 结论                                  |
| ------------------------------------------- | -------------------------------------------- | --------------------------------------------------------------------------------------- | ----------------------------------- |
| `deploy/Caddyfile`                          | md5 `936c10b3`                               | **完全一致**                                                                                | 无需动作                                |
| `deploy/run-nav.sh`                         | 实测 TF `camera_link` x=-0.20 z=0.35 pitch=3°  | 本地换成**候选 TF**（x=-0.165 z=0.70 pitch≈34.6°），仅此一处                                         | **不部署**（红线 §2.1.2），板端保持原样           |
| `deploy/run-vision.sh`                      | RKNN 模型模式（defect.rknn + allow_labels=person） | 本地固定 `backend:=passthrough` 纯抓拍                                                         | 需部署                                 |
| `Master/Web-Next/deploy/ros_bridge_shim.py` | 无 `inspection_capture` 分支（L1141 附近）          | 新增 `elif kind == 'inspection_capture'` → 调 `build_capture_hook(self)(cmd['index'], {})` | 需部署                                 |
| `Master/ROS/nav2/nav2_params_20261120.yaml` | 现网版                                          | 本地仅改 vision 层 `ground_obstacles`（persistence 0.5s 等），`enabled` 双方均 False                | **本次跳过**（弃用视觉避障；留给 Phase 3 超声波层一并改） |

### 1.5 Web-Next 接枝面（web_next 重建依据）
- release 树 = `/opt/iir/releases/v1.0.5`（`/opt/iir/current` 符号链接确认）。运行二进制 `Nov 29 08:33` 构建，**不含** `inspection_capture` 字符串（strings 计 0）→ 现网到点抓拍事件确实缺失。
- `src/ros.rs`：release 树 + 本地 = **恰好 5 个 hunk**：①巡逻到点 push `inspection_capture`（非重放）②`on_manual_takeover()` 定义 ③④⑤ 三个测试。其余逐行相同 → **本地 ros.rs 可整文件接枝**。
- `on_manual_takeover` 调用点在 `src/ws_control.rs:589`（本地未修改 = e00a435 原版）。release 树 `ws_control.rs` **无此调用**，但其 `handle_manual_start` 注释与 `safety.rs:562-563` 表明接管取消由 `hub.manual_start` 内联完成（与 2026-11-28 报告 §8 反汇编结论一致）→ **release 树保留 ws_control.rs 不动即保留已验收接管行为**（默认方案 A；是否改为显式调用见 §5 待决项）。
- `web/js/inspection.js`（5 hunk）+ `web/styles/inspection.css`（2 hunk）：纯"删人员检测 UI"（renderDefects/severityText/缺陷计数/标注图优先），保留 ins-image/ins-meta 适配 → 可整文件接枝。
- `web/index.html`（4 hunk 全在手动面板/地图区，巡检区无差异，无 ins-defects 标记）与 `web/styles/layout.css`（本地为旧版，**缺顶栏统一热修**）：**均不接枝**，保 release 树版本。
- 板端已安装 `opi_robot/web_node/inspection_capture.py`（shim import 可解析）✓；`/iir_gateway_capture_client` 在位 ✓。
- **板端 `iir_vision_rknn`（site-packages）无 `passthrough` 后端**（backends.py 仅 auto/rknn/mock）→ 视觉包三个文件必须随 run-vision.sh 一并部署，否则视觉节点起不来。

---

## 2. Phase 1 部署内容（改哪里 / 为什么 / 出处）

| # | 目标文件（板端） | 来源（本地工作区） | 动作 | 为什么 |
|---|---|---|---|---|
| 1 | `.../install/iir_vision_rknn/lib/python3.10/site-packages/iir_vision_rknn/backends.py` | `Master/ROS/ros2_ws/src/iir_vision_rknn/iir_vision_rknn/backends.py` | scp 单文件（先备份） | 板端无 passthrough 后端（§1.5） |
| 2 | 同上目录 `node.py` | 同源 `node.py` | 同上 | passthrough 节点逻辑 |
| 3 | `.../share/iir_vision_rknn/launch/inspection_vision.launch.py` | 同源 launch | 同上 | 接受 `backend:=passthrough`、`capture_dir` 参数 |
| 4 | `/opt/iir/current/deploy/run-vision.sh` | `deploy/run-vision.sh` | scp 单文件（先备份） | 固定纯抓拍启动（任务书 §4.1.1） |
| 5 | `/opt/iir/current/Master/Web-Next/deploy/ros_bridge_shim.py` | `Master/Web-Next/deploy/ros_bridge_shim.py` | scp 单文件（先备份） | 到点事件→抓拍钩子桥接（§4.1.2） |
| 6 | `/opt/iir/current/Master/Web-Next/target/aarch64-unknown-linux-musl/release/web_next` | 重建产物（见 §3） | scp 二进制（先备份旧二进制） | 前端资源 include_str! 内嵌，事件在 ros.rs——必须重编译（[[webnext-deploy-chain]]） |

**不部署清单**：`run-nav.sh`（候选 TF，红线）、`nav2_params_20261120.yaml`（视觉层参数，弃用）、`index.html` / `layout.css`（缺热修，§1.5）、Gateway 运行时代码（本地仅测试文件改动）、STM32/Master/Web/opi_robot 底层（红线 §2.2.1）。

## 3. web_next 重建流程（dev 机，全程不写板端源码树）

1. 拉板子 release 树 `Master/Web-Next/{src,Cargo.toml,Cargo.lock,build.rs,web/}` → `/tmp/wp4-build/webnext/`（scp 只读拉取）。
2. 接枝：本地 `src/ros.rs`、`web/js/inspection.js`、`web/styles/inspection.css` 整文件覆盖（diff 已证为精确接枝面，§1.5）；其余保持 release 树原样。
3. dev 机 `cargo test`（x86，含 ros.rs 新增 3 测试）→ 通过后 `cargo build --release --target aarch64-unknown-linux-musl`（依赖缓存命中约 16s；cargo 在 /mnt/data/apps/cargo/bin）。
4. 本地前端测试：`node --test Master/Web-Next/web/test/`（含新增 inspection.test.cjs）。
5. 产物校验：`strings web_next | grep -c inspection_capture` ≥ 1；SHA256 记录入 evidence。

## 4. 部署顺序与验证（板端）

### 4.1 视觉链（1–4 号文件）
- 备份 → scp → `XDG_RUNTIME_DIR=/run/user/1000 systemctl --user restart iir-vision-rknn`。
- 验证：服务 active；节点日志无模型加载、无 RKNN 初始化；`/iir_vision_rknn` 存活；gateway 健康 `backend.ready=true`；新抓拍落盘 `/home/orangepi/.cache/iir/captures/`（手动触发一次，验 JSON `defects=[]`、有原图无标注图）。

### 4.2 桥接链（5 号文件）
- 备份 → scp → `restart iir-web-bridge` → 日志无异常、`/ws` 心跳正常。

### 4.3 web_next（6 号文件）
- 备份旧二进制 → scp 新二进制 → 重启。**两条已知陷阱**：
  - restart 被打断会留孤儿占 8088：恢复走 `pgrep -x web_next` → `pkill -x web_next`（禁 `-f`）→ `reset-failed` → start，确认 `pgrep -cx web_next` == 1。
  - iir-web `Wants/After=iir-audio`，iir-pulse 现 failed：若 start 卡住，用 `systemctl --user start --job-mode=ignore-dependencies iir-web.service`。
- 验证：页面 200、视频画面、`wss://…/ws/inspection` 快照、`strings` 校验、`pgrep -cx web_next` == 1。

### 4.4 动车巡逻抓拍验收（任务书 §4.2，**先向用户确认现场净空**）
- 浏览器停在控制页；2–3 个真实航点巡逻；逐点记录 `capture_id`；核验磁盘原图+JSON；网页实时展示与历史回看；巡逻结束/手动干预稳停响应。
- 证据落 `docs/evidence/wp4-20261129/`（部署前后指纹、日志摘录、capture_id 清单、测试输出）。

## 5. 待决项（需要用户裁定）

1. **接管逻辑方案**（红线 §2.2.4 的落实方式）：
   - **方案 A（推荐）**：保留 release 树 `ws_control.rs`——接管取消行为由 `hub.manual_start` 内联维持（现状已验收），本地 `on_manual_takeover()` 随 ros.rs 接枝但生产路径不调用（仅测试覆盖）。零行为变更风险。
   - **方案 B**：在 release 树 `ws_control.rs:588` 补一行 `crate::ros::on_manual_takeover();`——显式化且带测试，但改动已验收的安全路径，存在与 `safety.rs` 内联取消叠加的状态簿记风险。
2. 是否需要我现在先把部署前完整备份清单落到 `docs/evidence/wp4-20261129/step0/`（只读快照，不触板端）。

## 6. 风险与回滚

- 每个被替换文件先备份到板端 `/tmp/wp4-backup-20261129/`；web_next 旧二进制另存 `/home/orangepi/web_next.bak-20261129-pre-wp4`。回滚 = scp 回原文件 + 重启对应单元。
- 视觉切 passthrough 后，检测类功能（若有人依赖 defect 报警）即刻消失——任务书 §9 已确认该取舍。
- 全程不执行 `git reset --hard` / `git clean`（红线 §2.2.5）；不动 `Master/Web/opi_robot` 驱动与相机节点（红线 §2.2.2）。
