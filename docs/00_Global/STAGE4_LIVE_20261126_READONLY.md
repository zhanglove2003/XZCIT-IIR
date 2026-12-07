# Stage 4 live read-only checks, 2026-11-26 CST
# 阶段四真机只读检查，2026-11-26 中国标准时间

## Execution and current state
## 执行与当前状态

- Target: orangepi@192.168.1.106 (orangepi5pro).
- 目标：orangepi@192.168.1.106（orangepi5pro）。
- Staged the current c50c_uart3 package at /home/orangepi/iir-wp5/stage4-readonly-20261126 without replacing existing deployments. Started user transient unit iir-stage4-readonly.service, with drive_enable=false, drive_input_enable=false, drive_fd_authorised=false, /dev/iir_chassis, 115200 baud.
- 将当前 c50c_uart3 包部署到独立测试目录，未替换原部署。启动用户级临时服务，三个控制参数均为 false，串口为 /dev/iir_chassis，波特率为 115200。
- Confirmed /proc/58825/fd/16 pointed to /dev/ttyACM0 with fdinfo flags 02404000. Its access-mode bits were O_RDONLY. The final service PID after testing was 60875, active/running. The service was left running and was not enabled at boot.
- 检查时串口文件描述符的访问模式为 O_RDONLY。测试结束时服务仍为 active/running，PID 为 60875。保留只读运行，未启用开机自启。
- No STM32 flash, ISP entry, velocity publication or autonomous charging request was issued by these checks.
- 本次检查未烧录 STM32、未进入 ISP、未发布速度、未请求自主回充。

## Verified observations
## 已验证观测

- Real firmware version frames reported 1.0.0, git_sha_u32=3429458301. Battery voltage was approximately 24.97–25.02 V; the configured linear voltage gauge reported 100 percent. This is not a measured state of charge.
- 真实版本帧上报 1.0.0，git_sha_u32=3429458301。电压约为 24.97–25.02 V；配置的线性电压估计上报 100%，不是直接测得的荷电状态。
- Five dedicated stop/start cycles were followed by independent O_RDONLY raw-frame collection with BCC validation. Before the cycles and after every cycle, two session frames were 7b7f0103bccb79b500bd7d, session ID 0xbccb79b5. Baseline raw capture contained 30 status frames; every post-cycle capture contained 38. No session change was observed.
- 五轮独立启停后均停止桥，再以 O_RDONLY 采集并校验原始帧。前后会话 ID 均为 0xbccb79b5，每次均取得两个一致会话帧。基线采集包含 30 个状态帧，每轮后包含 38 个状态帧。未观测到会话变化。
- Separate ROS restart observations saw diagnostics and version reports on all five restarts. First diagnostic receipt delays were 3.475, 1.202, 0.060, 1.875, 3.948 seconds. Those measurements include discovery, process startup and potentially queued messages. They do not establish recovery within two seconds or firmware reboot timing.
- 另一组 ROS 重启观测均收到诊断与版本。首诊断接收延迟依次为 3.475、1.202、0.060、1.875、3.948 秒。测量包含发现、启动及可能排队消息，不能证明两秒内恢复，也不能代替固件复位时序证据。
- Each live status/upload/apply/rollback endpoint returned 401 without credentials and 403 with the configured credential plus student role. Credentials were read only on the Orange Pi and were not printed. No authenticated upload/apply/rollback request was sent.
- 四个真实接口在无凭证时均返回 401，正确凭证配学生角色均返回 403。凭证仅在香橙派本地读取，未输出。未发送认证后的上传、应用或回滚请求。
- Final /battery_state and /chassis/version each had one publisher. /nav/heartbeat and /charging/status had zero publishers. Gateway /internal/ota/state remained HTTP 503.
- 最终电量与版本话题各有一个发布者；导航心跳与回充状态均无发布者。Gateway 状态接口仍返回 503。

## Aggregated limitations and safety observations
## 汇总限制与安全观测

- The running navigation relay is the old /home/orangepi/nav2_20261120/nav_relay.py; patrol_status is published by the existing web_bridge_shim and lacks the new validity/timestamp contract. An end-to-end valid real-state OTA precheck has not passed.
- 运行中的导航中继为旧版本；现有 web_bridge_shim 发布的巡逻状态缺少新有效标志与时间戳契约。真实状态 OTA 预检尚未通过。
- Battery publication resets the timestamp to publication time, extending the source-age window through two layers. The user accepted this as non-blocking for this round; it is not an end-to-end two-second freshness pass.
- 电量发布重置时间戳，两层缓存扩大源数据年龄窗口。用户允许本轮不因此阻塞；这不等于端到端两秒时效通过。
- All sampled PWM channels were zero, but some status frames reported nonzero velocity/encoder values. One sample reported vx=43 mm/s; another yaw_rate=-149 mrad/s. These observations do not prove physical motion or standstill. No commanded motion was issued by this test.
- 所采样 PWM 均为零，但部分帧速度和编码器非零：一帧 vx=43 mm/s，另一帧 yaw_rate=-149 mrad/s。这既不能证明实车运动，也不能证明静止。本次测试未下发运动。
- Dock telemetry reported charging=true, allow_recharge=false, dock_hw_present=true and charging_current_ma=840. Electrical charging truth and measurement calibration were not independently checked.
- 回充遥测报告充电为 true、允许回充为 false、硬件存在为 true、电流 840 mA。未独立验证实际充电与测量标定。
- Flash/rollback drills and full real-state interlock acceptance remain unexecuted. Do not mark the complete stage passed solely from these serial checks.
- 真刷、回滚演练和完整真实状态互锁验收尚未执行。不得仅凭串口检查将整个阶段标为通过。
