# Stage 4 state-chain deployment
# 阶段四状态链部署

- Target: orangepi@192.168.1.106. Staged nav_relay.py and opi_robot under /home/orangepi/iir-wp5/stage4-state-chain-20261126. Existing deployments were not overwritten.
- 目标为 orangepi@192.168.1.106。新版导航中继与 opi_robot 放在独立测试目录，未覆盖既有部署。
- Stopped the old standalone relay process PID 54395; kept its parent Nav2 launch running. Started transient user service iir-stage4-nav-state, PID 63801, without boot enablement. It uses the existing ROS UDP profile and existing speed limits, but publishes velocity only to /stage4/nav_cmd_vel. No old relay process remained during verification.
- 停止旧中继进程，保留父级 Nav2。启动用户级临时服务，未设开机自启。沿用既有 ROS UDP 配置和速度上限，速度仅输出到测试话题。核查时无旧中继进程残留。
- The new relay no longer accepts --ang-gain and uses REP-103 yaw directly; the old relay used -yaw/2.41. The test output is deliberately isolated; this deployment is not a validated driving configuration. /nav_cmd_vel no longer has the old relay output until a driving configuration is explicitly selected.
- 新版不接受旧角速度增益参数，直接采用 REP-103 角速度；旧版为负角速度除以 2.41。因此隔离测试输出。本次不是已验证的行驶配置；选择行驶配置前，原导航速度话题不再由旧中继输出。
- Observed six /nav/heartbeat samples in seven seconds after ROS discovery. The real relay reported IDLE. The readonly chassis bridge, Gateway, OTA and existing Web shim remained active.
- 七秒观测窗口内收到六条真实导航心跳，状态为 IDLE。底盘只读桥、Gateway、OTA 和既有 Web 桥均保持运行。
- The existing Rust Web-Next owns patrol state; its shim relays the Rust cache. No second web_debug state machine was started. The newly staged opi_robot package is not running.
- 巡逻状态权威为既有 Rust Web-Next，shim 转发其缓存。未启动第二套 web_debug 状态机。新部署的 opi_robot 尚未运行。
- /charging/status still has no publisher. Autonomous charging is disabled and all eleven field parameters remain NaN. No coordinates or charging thresholds were fabricated; charging was not enabled.
- 回充状态仍无发布者。自主回充处于禁用状态，十一项现场参数均未配置。未编造坐标或阈值，未启用回充。
- Rust patrol frames lack ota_valid, ota_timestamp and nav evidence; nav_view currently hardcodes client=true. Completing this contract requires source changes through the real Rust Hub/shim call chain, not only deployment. The shim must preserve the Hub snapshot timestamp and report actual ActionClient/server readiness.
- Rust 巡逻帧缺少有效标志、源时间戳和导航证据，现有导航视图硬编码客户端为 true。闭环需要修改真实 Hub/shim 调用链，不是单纯部署。shim 必须保留 Hub 快照源时间戳，并上报实际客户端和动作服务可用性。
- Gateway remained HTTP 503. Deployment is partial, not full OTA acceptance. No flash, movement request or autonomous charging request was performed.
- Gateway 仍返回 503。此次为部分部署，不是完整 OTA 验收。未烧录、未请求运动、未请求自主回充。
