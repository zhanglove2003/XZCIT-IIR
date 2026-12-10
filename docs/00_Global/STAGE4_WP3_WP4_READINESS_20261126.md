# Stage 4 / Order 3-4 (WP3/WP4) Readiness & Live Bring-up
# 阶段四 / 顺序 3-4（WP3/WP4）上机准备与真机接入记录

- Date / 日期: 2026-11-26
- Target Host / 目标机: Orange Pi 5 Pro (`orangepi@192.168.1.106`, RK3588S, aarch64)
- Chassis / 底盘: C50C-V4.3 STM32F407VET6 (`DIFF`), jacked up stationary, `drive_enable:=false` (read-only telemetry)
- Scope / 范围: WP3 navigation vision + ultrasonic costmap layers; WP4 RKNN runtime, inspection capture chain, deployment fixes. Real defect models, camera calibration, and ground-truth docking parameters are **not** delivered yet; this report does not claim WP3/WP4 acceptance.

## 1. Completed in This Round / 本轮完成项

### 1.1 WP3/WP4 ROS packages built and tested on the target / ROS 包板端构建与测试

- Staging workspace / 暂存工作区: `/home/orangepi/iir-wp5/stage-wp34-20261126`
- `colcon build`: **3 packages finished** (`iir_navigation`, `iir_navigation_vision`, `iir_vision_rknn`).
- `colcon test` (isolated `ROS_DOMAIN_ID=42` for costmap tests to avoid the live Nav2 graph):
  | Package | Tests | Result |
  |---|---|---|
  | `iir_navigation` (C++ costmap plugin, real `nav2_costmap_2d`) | 7 | **7 passed** |
  | `iir_navigation_vision` (ground projection / YOLOv5 decode) | 14 | **14 passed** |
  | `iir_vision_rknn` (pre/postprocess, archive, backends, result) | 16 | **16 passed** |
  | Total | 37 | **37 passed** |
- Production build / 生产构建: the same five packages (`iir_interfaces`, `iir_interaction`, `iir_navigation`, `iir_navigation_vision`, `iir_vision_rknn`) were built under `/opt/iir/current/Master/ROS/ros2_ws` (`5 packages finished`, 21.7 s).

### 1.2 RKNN Lite2 runtime installed / RKNN 运行时安装

- Installed `rknn-toolkit-lite2==2.3.0` into the `orangepi` user site-packages (`pip3 install --user --no-deps`), with `ruamel.yaml 0.19.1` added; `psutil 5.9.0` was already present.
- `librknnrt` on the board is **2.3.0** (`c949ad889d@2024-11-07`), so toolkit and runtime versions match. `from rknnlite.api import RKNNLite` and `RKNNLite()` succeed.
- NPU infrastructure is present: `/dev/dri/renderD129`, `/sys/class/devfreq/fdab0000.npu`. `init_runtime()` cannot be exercised without a model (`load_rknn` is required first); real inference is still blocked on the `.rknn` artifact.
- Note: `2.5.0` was downloaded first but rejected because the board runtime is 2.3.0; `2.3.0` is the compatible pin.

### 1.3 Nav2 three-layer costmap wired on the live graph / 真机 Nav2 三图层接入

- Backup / 备份: `/home/orangepi/nav2_20261120/nav2_params_20261120.yaml.bak-wp3-20261126`
- `/home/orangepi/nav2_20261120/nav2_params_20261120.yaml` `local_costmap.plugins` is now:
  `["obstacle_layer", "ultrasonic_layer", "vision_layer", "inflation_layer"]`.
- `ultrasonic_layer` (`nav2_costmap_2d::RangeSensorLayer`) is **enabled** on `/ultrasonic/front` (real 20 Hz data).
- `vision_layer` (`iir_navigation::VisionObstacleLayer`) is **loaded but disabled** until camera intrinsics, the image-to-ground homography, and the real RKNN model are delivered. This keeps the verified LiDAR/ultrasonic chain independent of a missing vision source (fail-closed without blocking the costmap).
- `c50c-nav2.service` ExecStart now sources the staging overlay
  `/home/orangepi/iir-wp5/stage-wp34-20261126/install/setup.bash` before launching Nav2
  (backup: `~/.config/systemd/user/c50c-nav2.service.bak-wp3-20261126`).
- Live evidence after restart:
  - `Initialized plugin "ultrasonic_layer"` and `RangeSensorLayer: subscribed to topic /ultrasonic/front`;
  - `Initialized plugin "vision_layer"` (pluginlib found `iir_navigation::VisionObstacleLayer`);
  - `lifecycle_manager_navigation/is_active -> success=True`;
  - `/local_costmap/costmap` published at ~1.67 Hz (publish_frequency 2.0), 80x80 cells at 0.05 m.
- Repository baseline updated to match the safe default: `Master/ROS/nav2/nav2_params_20261120.yaml` now has the same three layers with `vision_layer.enabled: False`.

### 1.4 Read-only bridge odometry restored / 只读遥测桥恢复候选里程计

- The live `/odom` had **0 publishers** after the Nav2 restart, so EKF emitted no `odom -> base_link` TF and local costmaps timed out (`TF has two or more unconnected trees`).
- Verified EKF consumes `/odom_candidate` (not `/odom`). `iir-stage4-readonly.service` was extended with `-p odom_enable:=true` (still `drive_enable:=false`, `drive_input_enable:=false`, `drive_fd_authorised:=false`; backup: `~/.config/systemd/user/iir-stage4-readonly.service.bak-odom-20261126`).
- Evidence: `/odom_candidate` 20.0 Hz, `/odometry/filtered` 19.97 Hz, `tf2_echo odom base_link` resolves, Nav2 local costmap resumes publication.

### 1.5 Camera device-index drift repaired / 相机设备号漂移修复

- At 17:35 the USB camera (`0c45:6341` HD 720P Webcam) re-enumerated from `/dev/video0` to `/dev/video1`; `camera_node` kept retrying the stale `/dev/video0` (`打开尝试=171`, state `down`).
- Restarted `camera_node` with the stable by-id path
  `/dev/v4l/by-id/usb-HD_720P_Webcam_HD_720P_Webcam_20130901-video-index0`
  (`640x480`, MJPG, 4 buffers). Evidence: `/image_raw/compressed` ~25–30 FPS, `/dev/video1` + `/dev/video2` present.
- The legacy `/home/orangepi/start_web.sh` still hardcodes the default device; production should pin a udev alias or pass the by-id path.

### 1.6 WP4 inspection capture chain exercised end-to-end (mock inference) / WP4 抓拍链路端到端验证（mock 推理）

- `iir_vision_rknn` was started from the staging install with `backend:=mock`, `capture_dir:=~/.cache/iir/captures`, subscribing to the real camera stream.
- `POST /api/inspection/capture` through the production Gateway returned **HTTP 200**:
  - `capture_id=20261126T094204_472952Z-95378c`, `backend=mock`, `defect_count=2`, `severity=high`, `inference_ms=399.54`;
  - archived files: original JPEG 68,359 B, annotated JPEG 72,496 B, JSON 871 B, `history.jsonl` 928 B;
  - `/api/inspection/history?limit=3` returned the same record.
- The node was stopped afterwards; Gateway now reports `/inspection/capture` not ready (correct fail-closed state without the node). **Mock inference is only a chain proof, not WP4 defect-recognition acceptance.**

### 1.7 Deployment safety fixes / 部署安全修复

- `deploy/install.sh`: added `iir_navigation` to the `colcon build --packages-select` list. Without it the C++ `VisionObstacleLayer` plugin was never installed in production.
- `deploy/systemd/iir-vision-rknn.service`: removed `After/Wants=network-online.target`; user units cannot depend on that system target (would fail to load). `systemd-analyze --user verify` returns 0 for the three production units tested.
- `deploy/run-vision.sh` and `deploy/wp5.env.example`: production default changed from `backend=auto` to `backend=rknn`, so a missing model fails closed instead of silently emitting mock defects. `mock` remains available only by explicit override for demos.
- `deploy/test`: **38 passed, 2 subtests passed**.

### 1.8 Measured vehicle geometry and static TF applied / 车体与传感器实测几何（已生效）

- `base_link` is the vehicle body centre: `+x` forward, `+y` left, `+z` up. Vehicle length 40 cm (front +0.20 / rear −0.20), body width 24 cm (half 0.12), overall width with wheels 33 cm (half 0.165).
- Measured and applied TF (2026-11-26, user measurements):
  | Frame | x (m) | y (m) | z (m) | Rotation |
  |---|---|---|---|---|
  | `laser` | +0.105 | 0 | 0.25 | yaw 0（雷达居中，距车头 9.5cm） |
  | `ultrasonic_front` | +0.20 | 0 | 0.055 | yaw 0（车头前缘，离地 5.5cm） |
  | `camera_link` | −0.20 | 0 | 0.35 | yaw 0（车尾朝前），pitch +3°（0.05236 rad，向下） |
  | `imu_link` | 0 | 0 | 0.05 | 不变 |
- Duplicate laser publishers were removed: exactly one owner per frame remains. Verified with `tf2_echo`:
  `base_link -> laser [0.105, 0, 0.25]`, `base_link -> ultrasonic_front [0.20, 0, 0.055]`,
  `base_link -> camera_link [−0.20, 0, 0.35]` with RPY `[0, 0.052, 0]`.
- After the TF change, Nav2 stayed active: `/local_costmap/costmap` 1.67 Hz, lifecycle `is_active=True`, no new TF errors.
- Updated both the live `/home/orangepi/start_web.sh` and the repository `Master/ROS/systemd/scripts/start_web.sh`
  (backups: `/home/orangepi/start_web.sh.bak-tf-20261126`, `.../static_tf.bak-tf-20261126`).
- The Nav2 `footprint` still uses the conservative 0.40 m width (`±0.20`); the measured overall width is 0.33 m (`±0.165`). It was **not** narrowed yet because that changes safety margins and needs an explicit acceptance run.

## 2. Live Evidence Summary / 真机证据摘要

| Item / 项目 | Live value / 实测 |
|---|---|
| Chassis firmware | `/chassis/version` = `1.0.3` |
| Camera | `/image_raw/compressed` ~25–30 FPS, 640x480 MJPG, no `/camera_info` topic; `camera_link` TF `(−0.20, 0, 0.35)`, pitch +3° |
| LiDAR | `/scan` ~100 Hz; `laser` TF `(0.105, 0, 0.25)` |
| Ultrasonic | `/ultrasonic/front` 19.99 Hz, `frame_id=ultrasonic_front`; TF `(0.20, 0, 0.055)` |
| Static TF owners | one owner per frame (duplicate laser publishers removed) |
| Odometry chain | `/odom_candidate` 20 Hz -> EKF `/odometry/filtered` 19.97 Hz -> `odom->base_link` TF |
| Nav2 costmap | `/local_costmap/costmap` ~1.67 Hz, 4 layers, lifecycle active |
| RKNN runtime | `rknnlite` 2.3.0 / `librknnrt` 2.3.0, NPU device present |
| Inspection capture (mock) | HTTP 200, 2 defects, 3 archive files + history |
| Gateway | `healthz` 200; `/internal/ota/state` 200; `/api/ota/status` 200 (`LOCK-1..3` green) |
| Production release | `/opt/iir/current -> releases/v1.0.1`, `previous -> 1.0.1-drill` |

## 3. Open Gaps / 未完成与现场依赖

1. **Real `.rknn` model + labels**: WP4 real defect inference and ≥15 FPS / CPU <30% acceptance cannot start. The board has the runtime and NPU; only the artifact is missing.
2. **Camera calibration + ground homography**: `iir_navigation_vision` requires `camera_calibration_file` and `ground_calibration_file` and fails closed without them. No `camera_info` topic exists. The measured `camera_link` static TF is now published; only the intrinsics/distortion file and the ground homography remain to be measured.
3. **`wp3_charging.yaml`**: all 11 docking parameters remain `.nan`; `enable_autonomous_charging` stays `false`. No ground-truth docking acceptance can be claimed.
4. **Vehicle still jacked up**: no `drive_enable`, no `cmd_vel`, no chassis motion authorization. Full WP3 patrol/obstacle/docking and WP4 mobile push acceptance require the vehicle on the ground under operator supervision.
5. **Duplicate static TF publishers**: resolved on 2026-11-26; exactly one publisher per frame remains (`laser`, `ultrasonic_front`, `imu_link`, `camera_link`).
6. **IIR full stack vs legacy `c50c-*` stack**: `iir-web`/`iir-https`/`iir-aec` are not active while the legacy `c50c-web-next`/`c50c-web-bridge` still own 8088/8443. Production `deploy/health.sh` keeps the full 13-service probe; the current `/opt/iir/current` release uses the minimal gateway+ota probe until the full IIR stack is cut over.
7. **`iir-vision-rknn.service` not installed**: it must be installed only after the real model is delivered (production default `backend=rknn`, so a missing model will fail to start, which is intended).

## 4. Next Acceptance Preconditions / 下一阶段验收前置条件

- Provide the real power-defect `.rknn` model and `labels.txt`; confirm the input/output contract matches the YOLOv5 decoder (or adapt the decoder).
- Provide camera intrinsics/distortion (`camera_info.yaml`) and the image-to-ground homography; the measured `camera` mounting TF is already applied (position `−0.20, 0, 0.35`, yaw 0, pitch +3°).
- Provide the 11 `wp3_charging.yaml` field values (pre-dock pose, IR direction, current sign/threshold, stable window, full-charge source, undock distance/speed/timeout, re-patrol behavior).
- Authorize unjacking and ground motion; then run WP3 multi-point patrol, glass/pedestrian/low-obstacle avoidance, and the full low-battery -> dock -> charge -> undock -> patrol loop.
- With the model installed, verify WP4 ≥15 FPS, CPU <30 %, and capture visibility on both management and `/student` clients within 2 s.

## 5. Rollback / 回退路径

- Nav2 config: restore `nav2_params_20261120.yaml.bak-wp3-20261126` and `c50c-nav2.service.bak-wp3-20261126`, `systemctl --user daemon-reload && systemctl --user restart c50c-nav2.service`.
- Read-only bridge: restore `iir-stage4-readonly.service.bak-odom-20261126` and restart it (this removes `/odom_candidate`; Nav2 would then lose `odom -> base_link` again).
- Camera: restart `camera_node` against the by-id path above; the legacy default `/dev/video0` is not stable across USB re-enumeration.
- Production OTA: `/opt/iir/previous` and the OTA `/api/ota/rollback` path remain available; the last verified bad-bundle drill restored `current` to `1.0.1-drill` with Gateway/OTA active.