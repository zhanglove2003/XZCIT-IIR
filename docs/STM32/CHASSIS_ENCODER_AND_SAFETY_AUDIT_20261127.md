# C50C 底盘编码器、GPIO 与回充输出核查报告（2026-11-27）

> 对象：`inspection-robot` 当前工作树（固件版本 1.0.3 / `git_sha_u32 = 0xCC69617D`）
>
> 范围：编码器遥测链路、电机方向 GPIO、`BSP_CanDock_GlobalOutputCurrent()` 正常非回充返回值、香橙派手拨测试与 `/tmp/chassis_wp3_limit04.log` 日志检查。
>
> 说明：本报告只做核查与测试记录，未修改固件代码、未修改 B/C/D 极性、未刷机。文中的“当前固件参数”均指本工作树，实际实车参数已由单圈测试和厂家客服确认。

---

## 0. 结论摘要

| 核查项 | 结论 |
| :--- | :--- |
| 1. `app_tasks.c` 遥测 / `bsp_encoder.c` | `encoder_counts[]` 不是原始计数，而是 **mm/s 轮速**；`telem_wheels` 来自 100 Hz `deltas` 的累计值，按完整遥测周期换算；`bsp_encoder.c` 只读取计数器低 16 位、每个控制周期清零，并对 C/D 取反。 |
| 2. GPIO 与厂家 `motor.h` | AIN1..DIN2 的端口/引脚 **完全一致**；GPIOA~GPIOE 时钟全部使能；推挽/2 MHz 速度一致；唯一差异是当前 `GPIO_NOPULL`，厂家为 `GPIO_PuPd_UP`。`C50C_HAL.ioc` 的电机标签与厂家 `motor.h` 冲突，禁止用于重新生成 GPIO。 |
| 3. `BSP_CanDock_GlobalOutputCurrent()` | 正常非回充模式下返回 **true**，不会造成反复 `Reset PI`；只有 `motion_revoked` 锁存或回充状态快照不一致时才返回 false。 |
| 4. 手拨测试 / 日志 | 已在停止旧桥后完成四轮手拨：物理轮位→编码器通道为 **左前=B、左后=A、右前=C、右后=D**；四轮向前手拨均为正。实车为 **MD36LP27（27:1）+ GMR 500 线 + 0.152 m 轮径**，固件运动学默认值已与实车对齐（见 §4.5 与 `AI_EXECUTION_PLAN.md` §3.1.4）。`/tmp/chassis_wp3_limit04.log` 中 `scan_blocked=0`，但也没有任何非零发送；当前日志不存在 1 秒前进段。历史真实 1 秒前进测试（`wheel_active_test_20261126.jsonl`）期间未被 `scan_blocked` 插零。 |

---

## 1. `app_tasks.c` 310-388 与 `telemetry_task` 完整逻辑、`bsp_encoder.c` 全文

### 1.1 `App/tasks/app_tasks.c:310-388`

```c
   310
   311	        uint16_t actual_ccr[4] = {0u, 0u, 0u, 0u};
   312	        BSP_Motor_ReadCcr(actual_ccr);
   313
   314	        /* Publish atomic snapshots for 20 Hz primary status & 10 Hz extended telemetry.
   315	         * 在临界区内原子更新 20 Hz 主遥测帧与 10 Hz 扩展安全/回充遥测快照。 */
   316	        taskENTER_CRITICAL();
   317	        s_motion_allowed = safety_dec.allow_motor_output;
   318	        s_telemetry_snapshot.stop_flag = safety_dec.stop_reason_mask;
   319	        for (uint32_t i = 0u; i < IIR_MOTOR_CHANNEL_COUNT; ++i) {
   320	            s_telem_enc_accum[i] += deltas[i];
   321	        }
   322	        s_telem_ticks_accum++;
   323	        for (uint32_t i = 0u; i < 3u; ++i) {
   324	            s_telemetry_snapshot.accel_lsb[i] = imu_snap.accel_lsb[i];
   325	            s_telemetry_snapshot.gyro_lsb[i] = imu_snap.gyro_lsb[i];
   326	        }
   327	        s_telemetry_snapshot.voltage_mv = bat_mv;
   328	        for (uint32_t i = 0u; i < 4u; ++i) {
   329	            s_telemetry_snapshot.pwm_counts[i] = actual_ccr[i];
   330	        }
   331	        s_telemetry_snapshot.ultrasonic_front_mm = ultrasonic_mm;
   332
   333	        s_ext_snapshot.charging_state = pack_charging_state(&dock_snap);
   334	        s_ext_snapshot.charging_current_ma = dock_snap.charging_current_ma;
   335	        s_ext_snapshot.ir_mask = dock_snap.ir_mask;
   336	        s_ext_snapshot.safety_flags = safety_dec.safety_flags_byte;
   337	        s_ext_snapshot.d50a_alarm_mask = d50a_snap.fault_mask;
   338	        s_dock_target_snapshot.generation = dock_snap.target_generation;
   339	        s_dock_target_snapshot.vx_mm_s = round_clamp_i16(dock_snap.red_vx_mps * 1000.0f);
   340	        s_dock_target_snapshot.wz_mrad_s = round_clamp_i16(dock_snap.red_vz_rad_s * 1000.0f);
   341	        s_dock_target_snapshot.active = dock_snap.allow_recharge && dock_snap.red_state != 0u &&
   342	                                        !dock_snap.charging;
   343	        taskEXIT_CRITICAL();
   344	    }
   345	}
   346
   347	/* 20 Hz telemetry task: 50-byte status frame (20 Hz), 11-byte ext status (10 Hz), and 1 Hz beacon.
   348	 * 20 Hz 遥测任务：20 Hz 主状态帧、10 Hz 扩展安全/回充帧与 1 Hz v3 会话通告帧时分复用发送。 */
   349	static void telemetry_task(void *arg)
   350	{
   351	    (void)arg;
   352	    TickType_t last_wake = xTaskGetTickCount();
   353	    uint8_t slot_tick = 0u;
   354
   355	    for (;;) {
   356	        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(IIR_TELEMETRY_PERIOD_MS));
   357
   358	        BSP_Adc_Update();
   359
   360	        IIR_StatusFrame snap;
   361	        IIR_ExtStatusFrame ext_snap;
   362	        IIR_DockTargetFrame dock_target_snap;
   363	        bool allowed;
   364	        int32_t acc_deltas[IIR_MOTOR_CHANNEL_COUNT] = {0, 0, 0, 0};
   365	        uint32_t acc_ticks = 0u;
   366	        taskENTER_CRITICAL();
   367	        snap = s_telemetry_snapshot;
   368	        ext_snap = s_ext_snapshot;
   369	        dock_target_snap = s_dock_target_snapshot;
   370	        allowed = s_motion_allowed;
   371	        for (uint32_t i = 0u; i < IIR_MOTOR_CHANNEL_COUNT; ++i) {
   372	            acc_deltas[i] = s_telem_enc_accum[i];
   373	            s_telem_enc_accum[i] = 0;
   374	        }
   375	        acc_ticks = s_telem_ticks_accum;
   376	        s_telem_ticks_accum = 0u;
   377	        taskEXIT_CRITICAL();
   378
   379	        if (acc_ticks > 0u) {
   380	            /* Reconstruct lossless twist and wheel speeds over the full telemetry interval.
   381	             * 按完整遥测间隔内的累计编码器脉冲重构车体与轮速，避免 100 Hz 覆盖丢样。 */
   382	            const float telem_dt_s = (float)(acc_ticks * IIR_CONTROL_PERIOD_MS) / 1000.0f;
   383	            const IIR_WheelSpeeds telem_wheels = {
   384	                .fl_a = IIR_Kinematics_EncoderDeltaToMps(&s_kin_cfg, acc_deltas[0], telem_dt_s),
   385	                .rl_b = IIR_Kinematics_EncoderDeltaToMps(&s_kin_cfg, acc_deltas[1], telem_dt_s),
   386	                .rr_c = IIR_Kinematics_EncoderDeltaToMps(&s_kin_cfg, acc_deltas[2], telem_dt_s),
   387	                .fr_d = IIR_Kinematics_EncoderDeltaToMps(&s_kin_cfg, acc_deltas[3], telem_dt_s),
   388	            };
```

### 1.2 `App/tasks/app_tasks.c:389-446`（`telemetry_task` 剩余部分，完整到函数结束）

```c
   389	            IIR_BodyTwist telem_twist = {0.0f, 0.0f, 0.0f};
   390	            (void)IIR_Kinematics_Forward(&s_kin_cfg, telem_wheels, &telem_twist);
   391	            snap.vx_mm_s = round_clamp_i16(telem_twist.vx_mps * 1000.0f);
   392	            snap.vy_mm_s = 0;
   393	            snap.vz_mrad_s = round_clamp_i16(telem_twist.wz_rad_s * 1000.0f);
   394	            snap.encoder_counts[0] = (int32_t)roundf(telem_wheels.fl_a * 1000.0f);
   395	            snap.encoder_counts[1] = (int32_t)roundf(telem_wheels.rl_b * 1000.0f);
   396	            snap.encoder_counts[2] = (int32_t)roundf(telem_wheels.rr_c * 1000.0f);
   397	            snap.encoder_counts[3] = (int32_t)roundf(telem_wheels.fr_d * 1000.0f);
   398	        }
   399
   400	        uint8_t status_buf[IIR_PROTO_STATUS_FRAME_LEN];
   401	        if (IIR_Proto_EncodeStatusFrame(&snap, status_buf)) {
   402	            (void)BSP_Uart3_SendAsync(status_buf, (uint16_t)sizeof(status_buf));
   403	        }
   404
   405	        /* Wait 6 ms (> 4.4 ms DMA duration at 115200 bps) before sending secondary 11-byte frame.
   406	         * 等待前序 50 字节遥测 DMA 发送完成（115200 bps 下约 4.4 ms）后再错峰发送 11 字节辅助帧。 */
   407	        vTaskDelay(pdMS_TO_TICKS(6u));
   408
   409	        if (slot_tick == (IIR_SESSION_BEACON_TICKS - 1u)) {
   410	            uint8_t sess_buf[IIR_PROTO_CMD_FRAME_LEN];
   411	            if (IIR_Proto_EncodeSessionFrame(s_session_id, sess_buf)) {
   412	                (void)BSP_Uart3_SendAsync(sess_buf, (uint16_t)sizeof(sess_buf));
   413	            }
   414	            BSP_Oled_ShowStatus(snap.voltage_mv, allowed, snap.vx_mm_s);
   415	        } else if (slot_tick == (IIR_SESSION_BEACON_TICKS - 2u)) {
   416	            /* Send version telemetry once per 20 ticks (1 s) for OTA verification.
   417	             * 每 20 个 tick（1 秒）发送一次版本遥测，供 OTA 校验。 */
   418	            IIR_FwVersionFrame version = {
   419	                .major = (uint8_t)IIR_FW_VERSION_MAJOR,
   420	                .minor = (uint8_t)IIR_FW_VERSION_MINOR,
   421	                .patch = (uint8_t)IIR_FW_VERSION_PATCH,
   422	                .chassis_type = (uint8_t)(strcmp(IIR_CHASSIS_TYPE, "DIFF") == 0 ? 0u : 1u),
   423	                .git_sha_u32 = (uint32_t)strtoul(IIR_GIT_SHA, NULL, 16),
   424	            };
   425	            uint8_t version_buf[IIR_PROTO_VERSION_FRAME_LEN];
   426	            if (IIR_Proto_EncodeVersionFrame(&version, version_buf)) {
   427	                (void)BSP_Uart3_SendAsync(version_buf, (uint16_t)sizeof(version_buf));
   428	            }
   429	        } else if ((slot_tick % 2u) == 0u) {
   430	            uint8_t ext_buf[IIR_PROTO_CMD_FRAME_LEN];
   431	            if (IIR_Proto_EncodeExtStatusFrame(&ext_snap, ext_buf)) {
   432	                (void)BSP_Uart3_SendAsync(ext_buf, (uint16_t)sizeof(ext_buf));
   433	            }
   434	        } else {
   435	            uint8_t target_buf[IIR_PROTO_DOCK_TARGET_FRAME_LEN];
   436	            if (IIR_Proto_EncodeDockTargetFrame(&dock_target_snap, target_buf)) {
   437	                (void)BSP_Uart3_SendAsync(target_buf, (uint16_t)sizeof(target_buf));
   438	            }
   439	        }
   440
   441	        slot_tick++;
   442	        if (slot_tick >= IIR_SESSION_BEACON_TICKS) {
   443	            slot_tick = 0u;
   444	        }
   445	    }
   446	}
```

### 1.3 `Drivers/BSP/encoder/bsp_encoder.c` 全文

```c
     1	/**
     2	 * @file bsp_encoder.c
     3	 * @brief Implementation of TIM2/TIM3/TIM4/TIM5 quadrature encoder reader.
     4	 *        TIM2/TIM3/TIM4/TIM5 四倍频正交编码器增量读取实现。
     5	 */
     6
     7	#include "encoder/bsp_encoder.h"
     8
     9	#include <stddef.h>
    10
    11	static TIM_HandleTypeDef *s_enc_timers[4] = {NULL, NULL, NULL, NULL};
    12
    13	bool BSP_Encoder_Init(TIM_HandleTypeDef *htim_a,
    14	                      TIM_HandleTypeDef *htim_b,
    15	                      TIM_HandleTypeDef *htim_c,
    16	                      TIM_HandleTypeDef *htim_d)
    17	{
    18	    if (htim_a == NULL || htim_b == NULL || htim_c == NULL || htim_d == NULL) {
    19	        return false;
    20	    }
    21
    22	    s_enc_timers[0] = htim_a;
    23	    s_enc_timers[1] = htim_b;
    24	    s_enc_timers[2] = htim_c;
    25	    s_enc_timers[3] = htim_d;
    26
    27	    for (uint32_t i = 0u; i < 4u; ++i) {
    28	        __HAL_TIM_SET_COUNTER(s_enc_timers[i], 0u);
    29	        if (HAL_TIM_Encoder_Start(s_enc_timers[i], TIM_CHANNEL_ALL) != HAL_OK) {
    30	            return false;
    31	        }
    32	    }
    33	    return true;
    34	}
    35
    36	void BSP_Encoder_ReadDeltas(int32_t deltas[4])
    37	{
    38	    if (deltas == NULL) {
    39	        return;
    40	    }
    41
    42	    for (uint32_t i = 0u; i < 4u; ++i) {
    43	        if (s_enc_timers[i] == NULL) {
    44	            deltas[i] = 0;
    45	            continue;
    46	        }
    47	        /* Cast low 16 bits to signed int16_t so 16-bit and 32-bit counters handle reverse wrap uniformly.
    48	         * 将计数器低 16 位转为有符号 int16_t，使 16 位与 32 位定时器反转计数均统一回绕。 */
    49	        const uint16_t raw = (uint16_t)(__HAL_TIM_GET_COUNTER(s_enc_timers[i]) & 0xFFFFu);
    50	        __HAL_TIM_SET_COUNTER(s_enc_timers[i], 0u);
    51	        int32_t signed_delta = (int32_t)(int16_t)raw;
    52
    53	        /* Right-side motors C/D are mounted mirrored on C50C; invert sign so forward motion is positive.
    54	         * C50C 底盘右侧电机 C/D 为镜像安装，对其读数取反以统一定义车体向前转动为正。 */
    55	        if (i >= 2u) {
    56	            signed_delta = -signed_delta;
    57	        }
    58	        deltas[i] = signed_delta;
    59	    }
    60	}
```

### 1.4 链路解读

1. `s_telem_enc_accum[i] += deltas[i]`（`app_tasks.c:319-321`）累计的是控制任务每次 `BSP_Encoder_ReadDeltas()` 读到的增量；`deltas` 来源在 `app_tasks.c:239`。
2. `telem_dt_s = acc_ticks * IIR_CONTROL_PERIOD_MS / 1000`（`382`），20 Hz 遥测正常为 50 ms 窗口；不是 10 ms 瞬时速度。
3. `snap.encoder_counts[0..3]` 写入的是 `telem_wheels.* * 1000`（`394-397`），单位 **mm/s 轮速**，不是 TIMx->CNT 原始计数。上位机 `frame_parser.py` 也把该字段注明为浮点轮速转 int。
4. `bsp_encoder.c` 只取计数器低 16 位并每个控制周期清零；A/B 不取反，C/D 取反。实际映射与符号见第 4 节。

---

## 2. `Core/Inc/main.h` / `MX_GPIO_Init()` 与厂家 `motor.h` 引脚、时钟、输出模式比对

### 2.1 当前 `Core/Inc/main.h:32-50`

```c
    32	#define IIR_AIN1_GPIO_Port GPIOB
    33	#define IIR_AIN1_Pin       GPIO_PIN_13
    34	#define IIR_AIN2_GPIO_Port GPIOB
    35	#define IIR_AIN2_Pin       GPIO_PIN_12
    36
    37	#define IIR_BIN1_GPIO_Port GPIOC
    38	#define IIR_BIN1_Pin       GPIO_PIN_0
    39	#define IIR_BIN2_GPIO_Port GPIOE
    40	#define IIR_BIN2_Pin       GPIO_PIN_15
    41
    42	#define IIR_CIN1_GPIO_Port GPIOD
    43	#define IIR_CIN1_Pin       GPIO_PIN_10
    44	#define IIR_CIN2_GPIO_Port GPIOD
    45	#define IIR_CIN2_Pin       GPIO_PIN_12
    46
    47	#define IIR_DIN1_GPIO_Port GPIOC
    48	#define IIR_DIN1_Pin       GPIO_PIN_12
    49	#define IIR_DIN2_GPIO_Port GPIOA
    50	#define IIR_DIN2_Pin       GPIO_PIN_8
```

### 2.2 当前 `Core/Src/main.c` 关键配置

时钟使能（`106-110`）：

```c
   106	    __HAL_RCC_GPIOA_CLK_ENABLE();
   107	    __HAL_RCC_GPIOB_CLK_ENABLE();
   108	    __HAL_RCC_GPIOC_CLK_ENABLE();
   109	    __HAL_RCC_GPIOD_CLK_ENABLE();
   110	    __HAL_RCC_GPIOE_CLK_ENABLE();
```

方向脚上电默认低（`114-120`）：

```c
   114	    HAL_GPIO_WritePin(IIR_AIN1_GPIO_Port, IIR_AIN1_Pin | IIR_AIN2_Pin, GPIO_PIN_RESET);
   115	    HAL_GPIO_WritePin(IIR_BIN1_GPIO_Port, IIR_BIN1_Pin | IIR_DIN1_Pin, GPIO_PIN_RESET);
   116	    HAL_GPIO_WritePin(IIR_BIN2_GPIO_Port, IIR_BIN2_Pin, GPIO_PIN_RESET);
   117	    HAL_GPIO_WritePin(IIR_CIN1_GPIO_Port, IIR_CIN1_Pin | IIR_CIN2_Pin | IIR_BUZZER_Pin |
   118	                      IIR_OLED_SCL_Pin | IIR_OLED_SDA_Pin, GPIO_PIN_RESET);
   119	    HAL_GPIO_WritePin(IIR_DIN2_GPIO_Port, IIR_DIN2_Pin, GPIO_PIN_RESET);
   120	    HAL_GPIO_WritePin(IIR_OLED_RST_GPIO_Port, IIR_OLED_RST_Pin | IIR_OLED_DC_Pin, GPIO_PIN_RESET);
```

输出模式（`129-155`）：

```c
   129	    gpio.Pin = IIR_DIN2_Pin;
   130	    gpio.Mode = GPIO_MODE_OUTPUT_PP;
   131	    gpio.Pull = GPIO_NOPULL;
   132	    gpio.Speed = GPIO_SPEED_FREQ_LOW;
   133	    HAL_GPIO_Init(GPIOA, &gpio);
...
   137	    gpio.Pin = IIR_AIN1_Pin | IIR_AIN2_Pin | IIR_LED_B_Pin | IIR_LED_R_Pin;
   138	    HAL_GPIO_Init(GPIOB, &gpio);
...
   142	    gpio.Pin = IIR_BIN1_Pin | IIR_DIN1_Pin;
   143	    HAL_GPIO_Init(GPIOC, &gpio);
...
   147	    gpio.Pin = IIR_OLED_SDA_Pin | IIR_OLED_SCL_Pin | IIR_CIN1_Pin | IIR_BUZZER_Pin | IIR_CIN2_Pin;
   148	    HAL_GPIO_Init(GPIOD, &gpio);
...
   152	    HAL_GPIO_WritePin(IIR_HC_TRIG_GPIO_Port, IIR_HC_TRIG_Pin, GPIO_PIN_RESET);
   153	    gpio.Pin = IIR_OLED_DC_Pin | IIR_OLED_RST_Pin | IIR_LED_G_Pin |
   154	               IIR_HC_TRIG_Pin | IIR_BIN2_Pin;
   155	    HAL_GPIO_Init(GPIOE, &gpio);
```

### 2.3 与厂家 `../robot/WHEELTEC_C50X_2026.05.29霍尔编码器/HARDWARE/Inc/motor.h` 比对

| 信号 | 当前 `main.h` | 厂家 `motor.h` 行号 / 引脚 | 结果 |
| :--- | :--- | :--- | :--- |
| AIN1 | PB13 | `AIN1_PIN GPIO_Pin_13`（34 行） | **一致** |
| AIN2 | PB12 | `AIN2_PIN GPIO_Pin_12`（38 行） | **一致** |
| BIN1 | PC0 | `BIN1_PIN GPIO_Pin_0`（57 行） | **一致** |
| BIN2 | PE15 | `BIN2_PIN GPIO_Pin_15`（61 行） | **一致** |
| CIN1 | PD10 | `CIN1_PIN GPIO_Pin_10`（80 行） | **一致** |
| CIN2 | PD12 | `CIN2_PIN GPIO_Pin_12`（84 行） | **一致** |
| DIN1 | PC12 | `DIN1_PIN GPIO_Pin_12`（103 行） | **一致** |
| DIN2 | PA8 | `DIN2_PIN GPIO_Pin_8`（107 行） | **一致** |
| PWMA | TIM8_CH4 / PC9 | `PWMA_PIN GPIO_Pin_9`、`PWMA_Channel 4`（24/26 行） | **一致** |
| PWMB | TIM8_CH3 / PC8 | `PWMB_PIN GPIO_Pin_8`、`PWMB_Channel 3`（47/49 行） | **一致** |
| PWMC | TIM8_CH2 / PC7 | `PWMC_PIN GPIO_Pin_7`、`PWMC_Channel 2`（70/72 行） | **一致** |
| PWMD | TIM8_CH1 / PC6 | `PWMD_PIN GPIO_Pin_6`、`PWMD_Channel 1`（93/95 行） | **一致** |

### 2.4 时钟与输出模式

**时钟**：

- 当前 `MX_GPIO_Init()` 一次性使能 GPIOA/B/C/D/E（`main.c:106-110`）。
- 厂家 `MiniBalance_Motor_Init()` 按 A（GPIOB）、B（GPIOC+GPIOE）、C（GPIOD）、D（GPIOC+GPIOA）分别使能；当前覆盖了全部所需端口，无缺失。

**输出模式**：

厂家 `HARDWARE/motor.c:16-19`：

```c
GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_OUT;
GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
```

当前：`GPIO_MODE_OUTPUT_PP`（推挽）、`GPIO_SPEED_FREQ_LOW`（STM32F4 上即 2 MHz）、`GPIO_NOPULL`。

结论：

- 端口/引脚：**完全一致**；
- 推挽输出：**一致**；
- 速度等级：**一致**（LOW = 2 MHz）；
- 上/下拉：厂家 **PULLUP**，当前 **NOPULL**。方向脚为推挽输出，正常工作时影响很小，但属于差异，需记录；不建议在未确认前修改。

### 2.5 `C50C_HAL.ioc` 标签警告

`C50C_HAL.ioc` 中电机标签与厂家 `motor.h` 不一致，不能作为引脚事实来源：

```text
C50C_HAL.ioc:160  PB12.GPIO_Label=DIN1
C50C_HAL.ioc:167  PB13.GPIO_Label=DIN2
C50C_HAL.ioc:208  PC0.GPIO_Label=V1_0_BIN1
C50C_HAL.ioc:227  PC12.GPIO_Label=DIN1
C50C_HAL.ioc:271  PD10.GPIO_Label=DIN1
C50C_HAL.ioc:284  PD12.GPIO_Label=DIN3
C50C_HAL.ioc:239  PC6.GPIO_Label=PWMA（厂家 motor.h 为 PWMD/CH1）
```

当前 `Core/Src/main.c` 文件头也明确说明 CubeMX 禁止覆写 `Core/`。因此应以 `Core/Inc/main.h`、`MX_GPIO_Init()`、厂家 `motor.h` 为准，**禁止用该 .ioc 重新生成 GPIO 初始化**。

---

## 3. `BSP_CanDock_GlobalOutputCurrent()` 正常非回充模式核对

### 3.1 调用点

`Drivers/BSP/can_auto_dock/bsp_can_dock.c:455-458`：

```c
   455	bool BSP_CanDock_GlobalOutputCurrent(const BSP_CanDock_State *snapshot, uint32_t now_ms)
   456	{
   457	    return BSP_CanDock_OutputCurrent(snapshot, &s_dock_state, now_ms);
   458	}
```

`App/tasks/app_tasks.c:286-297`：

```c
   286	            taskENTER_CRITICAL();
   287	            const uint32_t output_now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
   288	            const bool dock_output_current = BSP_CanDock_GlobalOutputCurrent(&dock_snap, output_now_ms);
   289	            Motor_ApplyOutput(cmd_pwm, dock_output_current);
   290	            taskEXIT_CRITICAL();
   291	            if (!dock_output_current) {
   292	                for (uint32_t i = 0u; i < IIR_MOTOR_CHANNEL_COUNT; ++i) {
   293	                    IIR_Pi_Reset(&s_pi_states[i]);
   294	                }
   295	                IIR_Smoother_Reset(&s_vx_smoother);
   296	                IIR_Smoother_Reset(&s_wz_smoother);
   297	            }
```

### 3.2 判断逻辑

`bsp_can_dock.c:188-206`：

```c
   188	bool BSP_CanDock_OutputCurrent(const BSP_CanDock_State *snapshot,
   189	                               const BSP_CanDock_State *live, uint32_t now_ms)
   190	{
   191	    if (live->motion_revoked || snapshot->motion_revoked ||
   192	        snapshot->allow_recharge != live->allow_recharge) {
   193	        return false;
   194	    }
   195	    if (snapshot->allow_recharge) {
   196	        if (snapshot->target_generation != live->target_generation ||
   197	            snapshot->charging != live->charging) {
   198	            return false;
   199	        }
   200	        if (snapshot->red_state != 0u &&
   201	            !BSP_CanDock_TargetPermitted(live, now_ms)) {
   202	            return false;
   203	        }
   204	    }
   205	    return true;
   206	}
```

`BSP_CanDock_Init()`（`292-294`）将 `s_dock_state` 清零，只设置默认对接速度：

```c
   292	    memset(&s_dock_state, 0, sizeof(s_dock_state));
   293	    s_dock_state.dock_vx_mps = DOCK_DEFAULT_VX_MPS;
   294	    s_dock_state.dock_vz_rad_s = DOCK_DEFAULT_VZ_RAD_S;
```

### 3.3 正常非回充返回值

正常非回充模式：

```text
allow_recharge = false
motion_revoked  = false
target_generation / charging 不进入回充分支判断
```

因此 `BSP_CanDock_OutputCurrent()` 直接走到 `return true`。

现场 `ros2 topic echo /chassis/dock_status --once` 当时读到：

```text
charging: false
allow_recharge: false
dock_hw_present: true
charging_current_ma: 630
ir_mask: 0
red_state: 0
```

与正常非回充分支一致：**返回 true，`Motor_ApplyOutput(cmd_pwm, true)` 正常输出，不会进入 `Reset PI` 分支。**

### 3.4 需要留意的异常锁存路径

唯一可能让正常车辆反复 `Reset PI` 的路径是 `motion_revoked` 被锁存：

- `BSP_CanDock_InvalidateTarget()`（`208-225`）在 `allow_recharge/permission_valid/red_state` 曾有效、后来目标失效时会把 `motion_revoked = true`；
- `BSP_CanDock_ExpirePermission()`（`176-186`）也会在回充许可过期时设置 `motion_revoked = true`；
- 一旦锁存，`BSP_CanDock_OutputCurrent()` 会持续返回 false，`app_tasks.c` 每个 10 ms 周期都会 Reset PI 并强制 PWM 0，直到收到 STOP / `BSP_CanDock_SetEnabled(false)`（第 149 行会清 `motion_revoked`）或看门狗超时。

本次实车 `allow_recharge=false`、`red_state=0`、`ir_mask=0`，该锁存未触发。结论：**正常非回充不会误拉低；异常回充状态残留才会。**

---

## 4. 香橙派 ttyACM1 检查、手拨测试与日志检查

### 4.1 手拨前的 ttyACM1 旧桥检查

检查时发现 `ttyACM1` 被旧桥占用：

```text
systemctl --user status c50c-chassis.service
  Active: active (running) since 2026-11-27 09:05:38
  Main PID: 264672 (c50c_uart3_node)

ps -p 264672:
  ... -p device:=/dev/serial/by-path/platform-fc800000.usb-usb-0:1.2:1.0
      -p drive_firmware_protocol:=baseline
```

```text
lsof /dev/ttyACM1
COMMAND      PID     USER   FD   TYPE DEVICE SIZE/OFF NODE NAME
c50c_uart 264672 orangepi   16u   CHR  166,1      0t0  710 /dev/ttyACM1

fuser -v /dev/ttyACM1
/dev/ttyACM1: orangepi 264672 F.... c50c_uart3_node
```

路径确认：

```text
readlink -f /dev/iir_chassis       -> /dev/ttyACM0
readlink -f /dev/iir_chassis_isp   -> /dev/ttyACM1
readlink -f /dev/serial/by-path/platform-fc800000.usb-usb-0:1.2:1.0 -> /dev/ttyACM1
```

旧桥日志 `/home/orangepi/chassis.log` 第一行：

```text
[c50c_uart3_node]: 已打开串口并设置后续打开限制 /dev/ttyACM1 @ 115200 8N1
[c50c_uart3_node]: 直行命令桥使用基线方言：无会话帧、无 ack、无序号...
```

经用户确认后停止旧桥：

```text
systemctl --user stop c50c-chassis.service
systemctl --user is-active c50c-chassis.service  -> inactive
lsof /dev/ttyACM1                                -> 无输出
ros2 node list | grep c50c                       -> 仅 1 个 /c50c_uart3_node
```

v3 桥 PID 157101（`device:=/dev/iir_chassis` → ttyACM0）保持运行。后续手拨采样均在此时进行。

### 4.2 零速态手拨方法

- 固件状态：`stop_flag=32`、`pwm_ch1..4=0`，电机不输出；
- 采样：`/diagnostics` 的 `status.name=="chassis"` 字段，约 20 Hz；
- 记录字段：`encoder_a_reported`、`encoder_b_reported`、`encoder_c_reported`、`encoder_d_reported`（单位 **mm/s**，不是原始计数）；
- 物理轮定义：左前 FL、左后 RL、右前 FR、右后 RR。

### 4.3 四轮手拨实测结果

| 物理轮（向前转） | 实际编码器通道 | 峰值（mm/s） | 单圈报告积分（m） | 与 46.036 m 理论值 |
| :--- | :--- | ---: | ---: | ---: |
| 左前 FL | **B**（`encoder_counts[1]`） | +8,082 | 45.9372 | -0.22% |
| 左后 RL | **A**（`encoder_counts[0]`） | +7,076 | 45.8992 | -0.30% |
| 右前 FR | **C**（`encoder_counts[2]`） | +7,502 | 46.568 | +1.15% |
| 右后 RR | **D**（`encoder_counts[3]`） | +6,445 | 45.536 | -1.09% |

四轮平均单圈报告积分 **45.985 m**，与 `500 线 × 4 × 27:1 = 54,000 counts/圈` 的理论报告值 `46.036 m` 相差 **0.11%**，确认四个通道均为 GMR 500 线、27:1。

**符号结论：四轮向前手拨的主响通道全部为正。** 当前 `bsp_encoder.c` 的 A/B 不取反、C/D 取反，在这台实车上产生的四路向前符号一致，因此**不应改 B/C/D 极性**。

**瞬时读数示例**（每轮峰值附近）：

```text
左前/B: [0, 5733, 102, 0]   // A,B,C,D；B 通道为正
左后/A: [5473, 0, 0, -358]  // A 通道为正；D 为小幅抖动
右前/C: [0, -597, 6309, 0]  // C 通道为正；B 为小幅抖动
右后/D: [-443, 0, 0, 4911]  // D 通道为正；A 为小幅抖动
```

### 4.4 最终轮位 ↔ 编码器映射

| 物理轮 | 实际编码器通道 | 定时器/引脚 | 当前代码命名 |
| :--- | :--- | :--- | :--- |
| 左前 FL | **B** | TIM3 / PA6+PA7 | `rl_b`（前后对调） |
| 左后 RL | **A** | TIM2 / PA15+PB3 | `fl_a`（前后对调） |
| 右前 FR | **C** | TIM4 / PB6+PB7 | `rr_c`（前后对调） |
| 右后 RR | **D** | TIM5 / PA0+PA1 | `fr_d`（前后对调） |

- 左右分组仍正确：A/B 在左侧，C/D 在右侧；
- 两侧均为“前后对调”；当前差速模型 A/B 同速、C/D 同速，因此前后对调不影响现有左右差速控制与左右平均里程；逐轮命名/未来逐轮模型需重映射；
- 若要软件重映射，必须**电机通道和编码器通道一起交换**，不能只交换编码器。

### 4.5 实车参数结论（本轮核心发现）

| 参数 | 实车确认值（已写入 `App/kinematics/diff_kinematics.c:59-63`） |
| :--- | :--- |
| 编码器线数 | **500（GMR_500）** |
| 减速比 | **27:1（MD36LP27）** |
| 轮径 | **0.152 m（152 mm）** |
| 每轮圈计数 | **54,000** |
| 转向力臂 | **0.430 m（0.230+0.200）** |

上位机 `Master/Web/opi_robot/web_node/chassis.py:32-41` 已经是正确值：

```text
HALF_WHEEL_SPACING_M = 0.230
HALF_AXLE_SPACING_M  = 0.200
WHEEL_DIAMETER_M     = 0.152
GEAR_RATIO           = 27.0
ENCODER_LINES        = 500
TURN_LEVER_M         = 0.230 + 0.200 = 0.430
```

参数已按上表修正（`AI_EXECUTION_PLAN.md` §3.1.4 P0 已关闭）；此前轮速/里程放大曾导致“轮子只嗡鸣不转”，实测单圈真实行进 **0.4775 m**。四轮单圈实测数据见 §6 证据文件。

### 4.6 `/tmp/chassis_wp3_limit04.log` 是否被 `scan_blocked` 插零

截至 2026-11-27 10:15:51 +0800 的只读统计：

```text
文件: /tmp/chassis_wp3_limit04.log
大小: 8,714,670 bytes
行数: 38,939
scan_blocked 次数: 0
sent_nonzero=[1-9] 次数: 0
sent_nonzero=0 次数: 9,711
zero_reason: STOP_REQUESTED = 6,635
             SAFETY_DENIED   = 3,076
最后 guard probe: latched=True cause=global_stop pending=False rearms=0
```

**结论：这个文件里没有任何 `scan_blocked` 插零，但也没有一次非零发送；guard 一直锁定在 `global_stop`，`rearms=0`。当前 `/tmp/chassis_wp3_limit04.log` 中不存在“1 秒前进段”，不能用来判断前进过程是否被 scan_blocked 插零。**

历史日志中的真实 1 秒前进段在 `/tmp/wheel_active_test_20261126.jsonl`：

- `20:39:19.591–20:39:20.580`，`/manual_cmd_vel` 为 `[0.4, 0, 0]`，连续约 1 s；
- PWM 活跃 1.098 s；
- 四轮 encoder 全部为正，最大 A/B/C/D = 477/512/477/443 mm/s；
- 最大 PWM A/B/C/D = 607/488/544/667；
- 窗口内 `/drive_safety` 11/11 条 `allowed=True`、`motion.blocked=False`。

`/tmp/chassis_wp3d.log` 中确有 63 次 `scan_blocked`，时间全部在 **20:27:44–20:32:58**，即这次 1 秒前进测试（20:39:19）之前。

**结论：真实 1 秒前进窗口内没有被 `scan_blocked` 插零；当前 `chassis_wp3_limit04.log` 是另一段“全零、global_stop 锁死”的记录，不含前进段。**

---

## 5. 建议的修正与后续

1. **P0：运动学参数**（2026-11-27 已修正并写入源码；P0 已关闭，详见 `AI_EXECUTION_PLAN.md` §3.1.4）：

```c
.effective_half_track_m = 0.430f,
.wheel_diameter_m = 0.152f,
.gear_ratio = 27.0f,
.encoder_lines = 500u,
.encoder_quadrature = 4u,
```

2. **P1：轮位映射**：当前差速模型下 A/B 同左、C/D 同右，前后对调不影响控制；若要严格逐轮命名，必须电机通道与编码器通道一起重映射。
3. **P2：TIM8 占空比上限**：厂家 `FULL_DUTYCYCLE=16800`。审计时为 `IIR_MOTOR_MAX_PWM=7200`（42.86%）；2026-11-27 用户后续定案当前为 **16000（约 95.24%，保留约 4.76% 裕量）**，以 `AI_EXECUTION_PLAN.md` §3.1.5 为准；实车负载/过流测试仍需复核。
4. **P3：编码器滤波**：当前工作树的 `TI12 + DIV4 + ICFilter=15` 是未提交实验改动；HEAD/厂家为 `DIV1 + ICFilter=0`。四轮单圈实测已证明计数主因不是噪声，而是 500 线参数。
5. **现场串口**：调试/采集前先停 `c50c-chassis.service`（baseline 旧桥），使用 `/dev/iir_chassis`（ttyACM0）+ protocol_v3 桥；不要使用 ISP 口 ttyACM1 做运行遥测。

---

## 6. 证据文件

| 文件 | 用途 |
| :--- | :--- |
| `/tmp/a_one_rev_20261127.jsonl` | 左前轮单圈（B 通道）原始采样，4883 帧 |
| `/tmp/leftfront_one_rev_20261127.jsonl` | 左前轮单圈（B 通道）原始采样，5975 帧 |
| `/tmp/leftrear_one_rev_20261127.jsonl` | 左后轮单圈（A 通道）原始采样，2517 帧 |
| `/tmp/cd_mapping_20261127.jsonl` | 右前/右后单圈（C/D 通道）原始采样，1878 帧 |
| `/tmp/wheel_active_test_20261126.jsonl` | 历史 1 秒前进 + `/drive_safety` 记录 |
| `/tmp/chassis_wp3_limit04.log` | 当前 v3 桥全零/global_stop 日志 |
| `/tmp/chassis_wp3d.log` | 历史 scan_blocked 记录（63 次） |

---

## 7. 关联文档

- `AI_EXECUTION_PLAN.md` §3.1（2026-11-27 实车参数、轮位与编码器映射实测确认）
- `docs/STM32/CHASSIS_ENCODER_AND_SAFETY_AUDIT_20261127.md`（本文件）
