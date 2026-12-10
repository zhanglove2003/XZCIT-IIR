# Session Handoff

## 1. Current Goal
- 在 C50C-V4.3（STM32F407VET6 `DIFF`）与 Orange Pi 5 Pro（RK3588S / ROS 2 Humble，`orangepi@192.168.1.106`）上完成 WP6 生产切换、WP3/WP4 上机准备。
- **当前最优先事项**：解决“网页按下方向键电机有使能声、但小车不动”的现场故障。WP3 建图/回充参数等全部暂停，等车能正常动起来再继续。

## 2. Verified Decisions
- **物理急停是整机断电，禁止反复按压测试**；只用网页急停/rearm + 手挡超声波/雷达验证 `/drive_safety`。
- **建图用网页控制**（不是遥控器）。
- **串口身份（关键）**：`/dev/iir_chassis -> ttyACM0` 是运行协议口，遥测和命令都走它；`/dev/iir_chassis_isp -> ttyACM1` 是 ISP 刷写口，运行时被占用，**不能拿来跑驱动桥**。
- **用户现场证据优先**：网页按下后电机有使能声，说明 ttyACM0 串口链路已通，不要再往“串口接错/换 ttyACM1”方向排查。
- **固件 1.0.3 协议为 v3**；可驱动桥必须用新版 `c50c_uart3`（`PYTHONPATH=/home/orangepi/iir-wp5/stage4-readonly-20261126`）+ `protocol=v3`，不能用旧 baseline 桥。
- **网页速度三档**：运动档 0.8 m/s、巡航档 0.4 m/s、空档 0。桥原始限速 `PLACEHOLDER_MAX_LINEAR_MPS = 0.4`，运动档必被 `NAV_INVALID` 拒绝；**当前已临时改为 0.8 用于测试**（备份 `__init__.py.bak-wp3-20261126`，测完必须改回 0.4）。**注：2026-11-27 权威限速已定为 1.0 m/s，见 `AI_EXECUTION_PLAN.md` §2.3；本条为 11-26 当日的阶段记录。**
- **`stop_flag` 位定义**：0x01=pe4_estop，0x02=sos_active，0x04=uart_timeout，0x08=undervoltage，0x10=d50a_fault，0x20=软件停止（FlagStop）。
  - 曾出现 `36 = 0x24`（uart_timeout + 软件停止）；
  - 现在为 `32 = 0x20`（纯软件停止，说明串口通信已恢复）。
- **桥日志 `STOP_REQUESTED` / `stop=True` 是当前拦点**：桥只发零速帧，PWM 保持 0。`/nav_stop` 无发布者，`/patrol_status` 当前 `gate=lock_stop / locked=true / rearm_state=rearm_pending / stop_cause=license_expired`，需要在网页重新点“恢复/rearm”解除。
- **安全门链路**：`/drive_safety` 由 `fusion_node` 发布；`raw_frame_timeout` 默认 0.5 s 太短，已用 `-p raw_frame_timeout:=3.0` 重启 fusion；`lidar_node` 的 `/scan_raw_evidence` 假死时需重启 `lidar_node`（重启后 `/scan` 100 Hz、证据恢复）。
- **ttyACM1 不要用**：曾误用 `/dev/iir_chassis_isp` 启动桥，报 `Device or resource busy` 且无遥测。

## 3. Exact File Paths (Active Scope)
- `/home/orangepi/start_chassis_wp3.sh`：当前可驱动桥启动脚本（`device=/dev/iir_chassis`，新版 PYTHONPATH，`drive_enable=true / drive_input_enable=true / drive_fd_authorised=true`），手动 `setsid nohup bash ...` 启动，**尚未纳入 systemd**。
- `/home/orangepi/iir-wp5/stage4-readonly-20261126/c50c_uart3/chassis_cmd/__init__.py`：`PLACEHOLDER_MAX_LINEAR_MPS` 已临时 0.4→0.8（备份 `.bak-wp3-20261126`）。
- `/home/orangepi/iir-wp5/stage4-readonly-20261126/c50c_uart3/uart3_node.py`：桥主节点；`stop_flag` 位发布在第 748-775 行。
- `/home/orangepi/iir-wp5/stage4-readonly-20261126/c50c_uart3/chassis_cmd/ros_input.py`：`on_cycle()` 来源门控；`STOP_REQUESTED`/`ALL_SOURCES_ZERO` 来自这里与 arbiter。
- `/tmp/chassis_wp3d.log`：当前桥日志（含 `drive probe` / `STOP_REQUESTED` / `NAV_INVALID`）。
- `/tmp/pwm_logger.py`：PWM/编码器/stop_flag 记录器（写 `/tmp/pwm_log.txt`）。
- `/opt/iir`：生产路径，`current -> releases/v1.0.1`，`previous -> releases/1.0.1-drill`；Gateway/OTA 已从生产路径运行。
- 仓库（inspection-robot/）：
  - `Master/ROS/systemd/scripts/start_web.sh`：TF 已按实测更新（雷达 0.105/0/0.25、超声 0.20/0/0.055、相机 −0.20/0/0.35 下俯 3°）。
  - `Master/ROS/nav2/nav2_params_20261120.yaml`：三图层（obstacle + ultrasonic + vision，vision `enabled: False` 待标定）。
  - `deploy/install.sh`、`deploy/systemd/iir-vision-rknn.service`、`deploy/run-vision.sh`、`deploy/wp5.env.example`：已修（补 iir_navigation、去 network-online、默认 backend=rknn）。
  - `docs/00_Global/STAGE4_WP6_OTA_ACCEPTANCE_20261126.md`：已追加第 6 节生产切换记录。
  - `docs/00_Global/STAGE4_WP3_WP4_READINESS_20261126.md`：WP3/WP4 上机准备与阻塞。
- 本交接文档：`inspection-robot/docs/00_Global/SESSION_HANDOFF_20261126.md`（模板源文件 `/mnt/data/snow-data/下载/gemini-code-1795666951000.md` 保持原样，不要改）。

## 4. Status & Blockers
- **Done**：
  - WP6 生产切换：`/opt/iir` 初始化、生产 venv、5 个 ROS 包构建；Gateway/OTA 从 `/opt/iir/current` 运行；`/internal/ota/state` 200、`/api/ota/status` 200（LOCK-1..3 绿）。
  - 生产 OTA 演练：`1.0.1-drill` 成功 SUCCESS；坏包 `1.0.2-drill-bad` 返回 `500 ROLLED_BACK`，current 回切、Gateway/OTA 恢复。
  - WP3/WP4 准备：3 包板端构建 + 37 项测试通过；nav2 三图层（ultrasonic enabled、vision 加载但 disabled）；雷达/超声/相机 TF 按实测更新并 tf2_echo 验证；只读桥补 `odom_enable` 恢复 EKF TF；相机 by-id 修复；rknnlite 2.3.0 安装（与 librknnrt 2.3.0 匹配）；mock 抓拍链路 HTTP 200 + 归档。
- **Open Issues（当前故障主线）**：
  1. 小车不动：PWM 四路全 0，`stop_flag=32`（软件停止），桥 `STOP_REQUESTED`、`sent_nonzero=0`。
  2. `STOP_REQUESTED` 对应 `/patrol_status` 的 `gate=lock_stop / locked=true / rearm_state=rearm_pending`；需在网页点“恢复/rearm”。`/nav_stop` 无发布者。
  3. 网页 `/manual_cmd_vel` 曾出现“右转 0.4 rad/s”命令（`cmd=(0,0,0.4)`），转向限速 0.3 被拒；先确认网页按的是前进还是转向，但不要在这上面纠缠，先打主线。
  4. 可驱动桥是手动进程，重启/掉线后需手动拉起；尚未写回 `c50c-chassis.service`。
  5. 限速临时 0.8，测试完必须改回 0.4（11-26 记录；2026-11-27 权威限速为 1.0 m/s，见 `AI_EXECUTION_PLAN.md` §2.3）。
  6. 生产 `v1.0.1` 的 `deploy/health.sh` 是最小探针（gateway+ota）；IIR 全栈未启用，完整 13 服务 health 待全栈切换。
  7. WP3/WP4 剩余现场依赖：相机内参/地面单应（用户自测）、`wp3_charging.yaml` 11 项（建图后填）、真实 `.rknn` 模型（挂起）。

## 5. Immediate Next Step
1. 让用户在网页点“恢复/rearm”，使 `/patrol_status` 从 `gate=lock_stop` 变为 `gate=ok / locked=false`，桥的 `STOP_REQUESTED` 才会消失。
2. 保持 ttyACM0 可驱动桥运行（`start_chassis_wp3.sh`），确认 `/chassis/version=1.0.3`、`/ultrasonic/front` 20 Hz、`/drive_safety allowed=true`。
3. 用户网页按 **运动档 0.8 + 前进**（限速已临时 0.8），用 `/tmp/pwm_logger.py` 抓按住时的 `pwm_ch1~4`、编码器、`stop_flag`：
   - PWM > 0 但轮子不转 → 摩擦力/电机/驱动接线；
   - PWM 仍 0 → `STOP_REQUESTED` 未解除或桥未发非零。
4. 车能前进后，立刻把 `PLACEHOLDER_MAX_LINEAR_MPS` 改回 0.4（11-26 记录；2026-11-27 权威值 1.0 m/s），并把可驱动桥写回 systemd unit（`c50c-chassis.service` 的 ExecStart 指向 `start_chassis_wp3.sh`）。
5. 之后才继续 WP3 建图（网页控制）→ 回充第①组参数。