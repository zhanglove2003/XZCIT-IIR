# OTA 状态接口

`GET /internal/ota/state` 只接受 loopback 连接。数据缺失或任一来源超过 2 秒时返回 503。

- `/diagnostics`：底盘速度和 SOS，使用消息头时间。
- `/battery_state`：`sensor_msgs/BatteryState.percentage`，范围 0–1，使用消息头时间。c50c_uart3 依据底盘状态帧的真实电压与 `battery_empty_v`~`battery_full_v` 区间换算后周期发布；电压缺失、非法或超过 2 秒未更新时不发布，接口返回 503，不使用模拟值。
- `/chassis/dock_status`：充电状态，使用发布时记录的 Unix 秒时间。当显式配置 `OPI_GATEWAY_REQUIRE_CHARGING_STATUS=false` 且现场未启用回充协调器时，必须包含合法的固件 `allow_recharge` 字段以判定回充活动状态（缺失或非法仍返回 503）。
- `/patrol_status`：巡逻及本项目导航客户端状态，要求巡逻运行器和导航客户端已初始化，使用发布时记录的 Unix 秒时间。
- `/charging/status`：回充流程状态，使用发布时记录的 Unix 秒时间。非 idle 均视为回充活动。默认必须存在且在 2 秒内新鲜（`OPI_GATEWAY_REQUIRE_CHARGING_STATUS=true`）；一旦系统内观测到该话题发布，即使处于可选模式也强制按必选来源校验。
- `/chassis/version`：真实版本帧解码值，使用串口桥收到帧时记录的 Unix 秒时间。
- `/nav/heartbeat`：nav_relay 发布的 1 Hz 任务状态心跳（`std_msgs/String` JSON：`state` ∈ `IDLE/NAVIGATING/PATROLLING/DOCKING/CHARGING`，`timestamp` 为 Unix 秒）。Gateway 每次心跳刷新 `nav_updated_at`：空闲且节点存活时持续续期；忙碌态会置 `nav_active=true` 拦截 OTA；节点挂掉超过 2 秒则接口返回 503。此来源是导航存活的必选证据。
- `/navigate_to_pose/_action/status` 和 `/navigate_through_poses/_action/status`：可选的 Nav2 动作服务端目标状态，仅当 2 秒内收到且存在活动目标时参与忙碌判定；缺失或过期不会单独造成 503。

接口的 `timestamp` 为所有必选来源时间的最小值，`nav_updated_at` 为心跳刷新时间。`fw_version_timestamp` 为版本帧接收时间。各节点的系统时钟必须同步为 Unix 时间。底盘速度和电压的实车标定仍需确认。
