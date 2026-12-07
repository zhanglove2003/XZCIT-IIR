# WP4 实机验收报告（2026-11-28）

结论：未通过全闭环验收。服务、静止抓拍归档、网关历史、公共图片访问和 WebSocket 推送已有真机证据。人员正样本、无人受控样本、浏览器历史回看和实际巡逻到点抓拍尚未验收。

## 1. 基线、范围与现场状态

- 用户给定 WP1–WP3 已通过，本次未重新验收，也未修改其验收结论。
- 初始本地工作区为 `main@db1aa91`，不是指令中的分支。
- 修复工作区为 `/home/snow/.codex/worktrees/wp4-live-acceptance/inspection-robot`，从 `dev/wp6-ota@e00a435` 创建，当前为 detached HEAD，改动未提交。
- 板端当前运行目录为 `/opt/iir/releases/v1.0.5`。
- 未下发移动、巡逻、回充或停止指令。未操作物理急停。
- 未修改 STM32 固件、电机方向、编码器极性、`C50C_HAL.ioc` 或 `Master/Web/opi_robot/`。
- 未删减、替换 `labels.txt`，未替换模型。
- 浏览器访问 `https://192.168.1.106:8443/` 返回 `ERR_CERT_AUTHORITY_INVALID`。未绕过浏览器安全拦截。直接访问 8088 被拒绝；该端口仅监听 loopback。

## 2. 服务、模型与标签预检

| 检查项 | 结果 |
|---|---|
| iir-chassis / iir-nav / iir-web / iir-web-bridge | 初始、结束检查均 active |
| iir-vision-rknn / iir-gateway | 初始 inactive；本次启动后 active |
| 实际模型 | `/opt/iir/models/v1.0.0-yolov8n-coco-fp16/defect.rknn`，8,289,078 字节 |
| labels.txt | `wc -l` 为 80，运行日志 `labels=80` |
| ROS backend 参数 | `rknn` |
| 实际启动日志 | `Inspection vision ready: backend=rknn, labels=80` |
| ROS allow_labels 参数 | `person` |
| 健康接口 | `status=ok`，`gateway=iir-inspection-gateway`，`backend.backend=ros`，`backend.ready=true` |
| 相机来源 | `/camera_node` 唯一发布 `/image_raw/compressed`；`/iir_vision_rknn` 订阅该话题，QoS BEST_EFFORT |

模型 SHA256：`d56adfab244b546c54083d03eb6d83db7de96372bfc631b8553511b08a426b28`。

标签 SHA256：`4c86b33cc1f547cf71ea188fdcf2b0d00c28a22717be77cdf38f5fcc9fe09933`。

RKNN runtime 版本为 2.3.0，driver 为 0.9.8，目标平台为 rk3588。静态模型的 dynamic-range 查询返回警告，随后后端完成初始化。

证据：`evidence/wp4-20261128/preflight.txt`。

## 3. 性能与过滤实测

### 3.1 共享相机

`ros2 topic hz /image_raw/compressed --window 30` 的稳定窗口为 27.36–28.24 Hz。最初发现提示之后已经收到连续消息。

### 3.2 连续 30 次真实网关抓拍

预先执行一次冷启动抓拍，`inference_ms=1373.93`。该值不计入下表。

30 次抓拍均返回 HTTP 200，`backend=rknn`。未重复使用一条抓拍响应。

| 计时范围 | 平均 ms | P95 ms | 最小 ms | 最大 ms | 等效 FPS |
|---|---:|---:|---:|---:|---:|
| 节点 inference_ms | 91.77 | 96.35 | 86.97 | 97.42 | 10.90 |
| HTTP 请求全程 | 103.38 | 107.86 | 98.80 | 111.78 | 9.67 |

P95 使用 nearest-rank，第 29 个升序样本。FPS 使用 `1000 / 平均耗时`。

现有 `node.py::_run_capture` 的 `inference_ms` 同时包含 JPEG 解码、后端推理、过滤绘图和原图/标注图的两次 JPEG 编码。它不是纯 NPU 计时。

证据：`evidence/wp4-20261128/captures.jsonl`、`capture_probe.py`。

### 3.3 纯 NPU 连续 30 帧

独立诊断进程使用同一生产 `RknnBackend`、同一模型、共享 ROS 相机输入。仅包裹 runtime.inference 计时。预热 1 帧，随后记录 30 帧。诊断进程不打开视频设备，不替换生产节点。

| 计时范围 | 平均 ms | P95 ms | 最大 ms | 等效 FPS |
|---|---:|---:|---:|---:|
| runtime.inference | 51.20 | 54.08 | 54.58 | 19.53 |
| 预处理 + runtime.inference | 57.79 | 61.12 | 61.47 | 17.31 |

该组 30 帧无非有限输出。纯 NPU 单帧耗时均小于 66.7 ms。完整抓拍流水线仍未达到 15 FPS。

该次短时测试的主机总 CPU 忙碌占比为 67.73%，按 8 核合计归一化到 100%。诊断进程 CPU 为单核的 69.00%。

SoC 温度为 49.923–50.846 °C，NPU 温度为 48.076–49.000 °C，大核最高 53.615 °C。采样期间 NPU 频率均为 1 GHz。该短窗口不能证明长期无过热降频。

诊断线程逐帧同步运行，收到相机回调的频率不是相机发布频率。其 `/scan` 回调数也不能用作雷达发布频率证明。独立后测 `/scan --window 30` 为 98.49–100.98 Hz。未测量推理负载下的底盘控制周期；不判为无干扰验收通过。

证据：`evidence/wp4-20261128/raw-npu.json`、`raw_npu_probe.py`、`scan-final.txt`。

### 3.4 标签过滤与准确率范围

第一组分段探针中，原始检测出现 `chair`、`couch`、`laptop`、`potted plant`、`tv`，经 `filter_detections(..., {'person'})` 后为空。生产抓拍 30 次均返回 `defects=[]`、`severity=none`。

当前画面有椅子、桌面物品和遮挡。未安排受控的人员正样本，也未由现场确认无人。因此只能证明本组输出未包含非 person 标签，不能据此认定认人准确率或无人误检率通过。

证据：`evidence/wp4-20261128/profile.log`、`captures.jsonl`。

### 3.5 未解决的模型输出失败

第一组分段探针完成 24 帧后，下一帧失败；第二组探针首帧再次失败。异常均为 `ValueError('YOLO output contains non-finite values')`。

保存输出的形状为 `[1,84,8400]`，dtype=float32。一个 anchor 的 bbox 为 `[45184,45280,inf,inf]`，class score 最大值为 `0.000457763671875`，共 2 个非有限值。现有后处理显式拒绝该输出。

本机 `/home/snow/yolo_rknn_convert/yolov8n_rk3588_fp16.rknn` 与板端模型哈希相同。转换脚本 `convert_yolo_to_rknn.py:94` 设置 mean=0、std=255、target=rk3588，未量化。模型内嵌输入为 float16/NHWC，输出为 float16/NCHW。缺少构建日志，暂不能证明偶发溢出的精确原因。

未跳过非有限值，未吞错，未添加重试，未修改输入归一化。该失败阻止“稳定认人”验收。

证据：`evidence/wp4-20261128/nonfinite-summary.json`。原始输出保留在本机 `/tmp/iir-wp4-20261128/nonfinite.npz`，板端 `/tmp/wp4-nonfinite.npz`；临时目录不是永久归档。

## 4. 抓拍、落盘、历史与推送

30 次静止性能抓拍均具备原图、标注图和 JSON，共 90 个非空文件。根目录为 `/home/orangepi/.cache/iir/captures`。

每条记录的文件为 `<capture_id>.jpg`、`<capture_id>.annotated.jpg`、`<capture_id>.json`。全部记录的文件路径、耗时与检测项见 `evidence/wp4-20261128/captures.jsonl`。

| capture_id | 点位名 | 检测项 | 类型 |
|---|---|---|---|
| `20261128T083418_237546Z-a6e93f` | `wp4-static-perf-01` | 0 | 静止手动抓拍 |
| `20261128T083421_267552Z-64c97d` | `wp4-static-perf-30` | 0 | 静止手动抓拍 |
| `20261128T084323_117545Z-65910e` | `wp4-ws-static` | 0 | 静止 WebSocket 验证 |
| `20261128T084719_443192Z-51e2ea` | `wp4-static-hook-1` | 0 | 静止调用旧钩子；不代表实际巡逻到点 |

- 30 次性能抓拍后，`GET /api/inspection/history?limit=20` 返回的 ID 集合与最新 20 条记录相等。
- 修复前，同一标注图在 8089 `/media/...` 为 200，在 8443 `/media/...` 为 404。
- 修复后，8443 的该图返回 200。
- 通过加载既有证书的 TLS 客户端连接 `wss://192.168.1.106:8443/ws/inspection`，收到 `inspection_snapshot`，随后收到真实抓拍的 `inspection_alert`，capture_id 与 POST 响应相同。
- 同一 TLS 客户端下载推送记录中的标注图成功，共 194,103 字节。
- 静止调用原有 `inspection_capture.py::build_capture_hook` 返回耗时为 3.718 ms，守护线程完成 Bearer 认证抓拍，并生成 `wp4-static-hook-1`。它不等于导航到点测试。
- 浏览器未成功进入控制页，因此没有浏览器实时显示或历史点击回看通过证据。

证据：`evidence/wp4-20261128/ws.json`、`hook.json`。

## 5. 最小修复与部署状态

| 文件 | 改动 | 部署状态 |
|---|---|---|
| `deploy/Caddyfile` | 增加 `/media/*` 至 8089 的转发 | 已备份板端原文件至 `/tmp/wp4-Caddyfile.before`；配置验证、热加载、图片 200 复测通过 |
| `deploy/test/test_integration_contract.py` | 验证实际 Caddy adapt 后的媒体路由 | 测试随修复交付 |
| `Master/Web-Next/src/ros.rs` | 巡逻成功到点且准备推进 index 时加入一次性 `inspection_capture` 事件 | 未部署 |
| `Master/Web-Next/deploy/ros_bridge_shim.py` | 调用已安装的 `inspection_capture.py::build_capture_hook` | 未部署 |
| `Master/Gateway/tests/test_ota_state.py` | 验证桥接派发抓拍事件 | 测试随修复交付 |

Rust 事件沿用现有不可重放队列。HTTP 由 Python 钩子的守护线程执行，不在导航状态锁内执行 HTTP。失败、取消、单点导航和同一 rid 的重复完成结果不产生抓拍事件。

板端与本地 `ros.rs` 存在差异：板端源码缺少本地 `on_manual_takeover` 及对应测试。板端运行二进制与源码的对应关系尚未确认。为避免影响已经验收的人工接管行为，本轮未替换 Web-Next 二进制或重启其服务。

现有队列在断线清除或溢出时可能丢失尚未投递的抓拍事件。本次未改队列协议、未加入重试或 ACK；不能宣称“每点必拍”在上述异常下已满足。

所有保留修复均需纳入下一次正式发版。板端 Caddy 热修复需纳入发布包，否则以后发布可能覆盖它。

## 6. 验证结果

- 新增 Caddy 路由测试先失败：路由数为 0；修改配置后通过。
- `IntegrationContractTest.test_capture_media_route_reaches_gateway` 在板端使用 `/opt/iir/bin/caddy adapt` 通过。
- `cargo test ... test_nav_result_patrol_advance_and_fail_lock`：1 passed。
- `cargo test ... test_inspection_capture_excludes_failed_cancelled_and_single_goal`：1 passed。
- `test_bridge_shim_preserves_ota_timestamp_and_reports_nav_ready`：1 passed；存在外部 Starlette 弃用警告。
- `test_patrol_inspection_hook.py`：2 passed。
- 部署集成测试文件整体运行：8 passed、1 skipped、1 error。错误为基线缺少 `deploy/PORT_MAP.md`；本次未补造该文件。本机没有 Caddy，所以路由测试在本机跳过，但已经在板端单独执行通过。
- `python3 scripts/check_encoding.py`：536 个文件通过；`git diff --check`：通过。Caddyfile 另行检查 UTF-8 无 BOM 和 LF，通过；编码脚本不匹配该无扩展名文件。

## 7. 验收缺口与下一步条件

1. 定位并消除模型偶发非有限输出，再重测受控人员正样本和无人样本。不得用删除标签或跳过非法输出掩盖失败。
2. 核对板端运行二进制与源码，按现有部署版本合入到点抓拍补丁，再进行发布构建和部署。
3. 由用户在浏览器处理当前证书信任问题。控制页必须能保持可见。
4. 由现场确认净空，并安排人员与非人物体进入受控画面。
5. 完成 2–3 个安全航点的真实巡逻、每点抓拍、人员框、浏览器实时展示、历史回看和网页停止测试。
6. 补测推理负载下 `/scan` 与底盘控制周期，并补充长时间 CPU/温度/频率记录。

本报告没有真实巡逻到点 capture_id，也没有将静止诊断记录当作实际巡逻记录。WP4 状态保持“未验收通过”。

## 8. 11 月 28 日后续检查：混合量化与视觉避障

本节更新前文的证书与程序核对状态。浏览器已信任现网证书。板端运行的 Web-Next 程序经反汇编确认调用人工接管取消逻辑，左转为正角速度、右转为负角速度；这不构成车轮物理方向测试。

### 8.1 模型候选

- RKNN Toolkit2 版本为 2.3.0，目标平台为 RK3588。使用 75 张校准图，其中明确含人的公开图像只有两张；校准集的现场代表性仍需补充。
- 首个全 INT8 候选的输出张量把像素坐标和类别概率共用约 2.499 的量化步长。两张公开人员图片的类别分数均为零，故未部署。
- 混合量化候选保留 `output0-rs` 和 `output0` 的 float16 精度，其余部分使用 INT8 量化。该候选在两张公开图片中检出人员，巡检过滤后仅保留 `person`。文件 SHA256 为 `787756ddff95306684141f81db6c9f03ee54b7f074cefb3c48a1e52689d7fd1f`。
- 静止时独立进程订阅 `/image_raw/compressed`，预热一帧后测试 100 个不同时间戳的相机帧。100 帧非有限值数均为 0。纯 `runtime.inference` 平均 27.80 ms，P95 33.79 ms，最大 40.79 ms，按平均耗时计算为 35.97 FPS。
- 这 100 帧来自一次静止场景，不能证明所有场景都不会溢出。候选仍含 float16 算子，原 FP16 溢出的精确算子尚未定位。混合量化候选没有切换到现网。
- 测试期间 JPEG 解码器多次提示 `Corrupt JPEG data: ... extraneous bytes before marker 0xd9`。这些帧仍被解码并进入推理；当前无法据此确定画面是否受损或定位来源。

转换日志、量化配置、候选人员图片测试输出、相机帧统计和探针脚本保存在 `evidence/wp4-20261128/hybrid-candidate/`。校准原图未纳入本仓库。

### 8.2 部署与新验收范围

- 当前工作树仍为 detached HEAD，基于 `dev/wp6-ota@e00a435`；原有 WP4 改动未提交、未合入分支。
- 当时的 Web-Next `aarch64-unknown-linux-musl` release 构建产物 SHA256 为 `0cc85acea7a9092b0685e21c2c956f46b6369f1adb2b103a1d9ab3536fc6bcc0`。后续源代码已变化，最新构建记录见第 9 节。
- 板端六项服务当前均为 `active`。`iir-vision-rknn` 和 `iir-gateway` 已启用自启动。
- 板端 `/fusion_node` 当前超声波停止和解除阈值分别为 0.05 m、0.10 m。源码记录这些数值用于减少 0.10–0.40 m 地面或台面回波引起的误锁存。任务指令示例为 0.25–0.30 m 停止、0.32–0.35 m 解除；尚未实测新阈值，也未修改现网参数。
- 本地视觉节点已有相机帧龄检查和地面单应投影，当前解码器只接受 YOLOv5 三头输出。视觉代价层当前关闭；相机安装参数、内参、地面单应矩阵、未知障碍提取和实车避障均未完成。

在现场确认相机杆固定、完成实测标定并验证视觉和超声波行为前，不应将本报告视为 WP4 或联合避障验收通过。真实巡逻记录、动态清障时间和并发热稳定数据仍缺失。

## 9. 最新范围：纯抓拍与地面避障

用户取消人员识别与 YOLO 模型重转。第 8 节的混合量化模型仅作为历史试验记录，未部署，也不再作为交付目标。

- 本地巡检节点增加 `passthrough` 后端。它不加载模型，不调用推理，保存共享相机 JPEG 原始字节和 JSON。现有响应保留空检测列表，标注图路径为空。
- 本地 `deploy/run-vision.sh` 固定启动纯抓拍，旧环境文件中的 RKNN 设置不改变该模式。前端展示实景图、点位和时间，不显示人员识别或检测结果。
- ROS 测试发布共享相机帧并调用真实抓拍服务；网关测试使用纯抓拍 ROS 响应，验证媒体、历史和 WebSocket。它们均为离线测试，不是真实巡逻证据。
- 本地视觉代价层配置改为保留观测 0.5 秒，停更不将图层标为过期。离线 Nav2 测试覆盖视觉点云停更后的清除，以及雷达图层继续标记障碍。板端 `vision_layer.enabled` 仍为 `false`，新配置尚未部署。
- 对旧现场画面进行的颜色分割试验将瓷砖缝连成大面积障碍。另一公开地面分割模型的离线试验将画面中央的蓝色物体判为地面。两者均不适合作为当前避障方案。模型的公开页面还未声明权重许可；本仓库未引入该模型。
- 板端当前超声波停止/解除阈值为 0.05/0.10 m；代码记载先前 0.10–0.40 m 回波会引起误锁存。尚未设置或验证本轮示例阈值。
- 相机固定、安装位置、棋盘格、地面实测点、投影误差、低矮障碍漏检率、移障清图与真实巡逻均缺少现场数据。视觉节点改造和实车验收未完成。

本地 Web-Next 串行测试 64 项通过，`aarch64-unknown-linux-musl` release 构建通过，产物 SHA256 为 `7512d0a1aa61170b02ac495c503244e086f792489acb876881b5cff8a532d7be`；巡检 ROS 测试 21 项、网关测试 7 项、前端测试 3 组及视觉代价层相关测试 4 项通过。网关测试报告一条 Starlette 弃用警告。改动仍未提交、合入或部署。
