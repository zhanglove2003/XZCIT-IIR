/**
 * @file test_safety_and_wp2.c
 * @brief Host unit tests for WP2 safety manager, HC-SR04 median/pulse conversion,
 *        ICM-20948 axis rotation, CAN1 auto-docking solver,
 *        and protocol_v3 extended commands/telemetry.
 *        WP2 安全状态机、HC-SR04 中值滤波/脉宽换算、ICM-20948 坐标映射、
 *        CAN1 自动回充逻辑及 protocol_v3 扩展帧的宿主机单元测试。
 */

#include "can_auto_dock/bsp_can_dock.h"

#include "hc_sr04/bsp_hc_sr04.h"
#include "icm20948/bsp_icm20948.h"
#include "motor_control.h"
#include "protocol_v3.h"
#include "safety_manager.h"

#include <assert.h>
#include <limits.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* Mock hardware PWM sink used to prove that a released dock gate drives all four wheels.
 * 用于验证回充门解除后四路轮 PWM 正常输出的模拟硬件写入回调。 */
static int16_t s_dock_mock_pwm[IIR_MOTOR_CHANNEL_COUNT] = {0, 0, 0, 0};

static void dock_mock_hw_driver(const int16_t pwm[IIR_MOTOR_CHANNEL_COUNT])
{
    for (uint32_t i = 0u; i < IIR_MOTOR_CHANNEL_COUNT; ++i) {
        s_dock_mock_pwm[i] = pwm[i];
    }
}

static void test_safety_state_machine(void)
{
    IIR_SafetyState st;
    IIR_Safety_Init(&st, 0u);
    assert(st.undervolt_mv == IIR_SAFETY_DEFAULT_UNDERVOLT_MV);

    IIR_SafetyInputs in = {
        .uart_timed_out = false,
        .battery_mv = 24000u,
        .docking_active = false,
        .now_ms = 0u,
    };

    /* Healthy nominal operation: motor allowed, solid green indicator.
     * 全部安全条件正常时允许电机输出，指示灯为绿色常亮。 */
    IIR_SafetyDecision dec = IIR_Safety_Evaluate(&st, &in);
    assert(dec.allow_motor_output);
    assert(dec.stop_reason_mask == (uint8_t)IIR_SAFETY_STOP_NONE);
    assert(!dec.sos_active);
    assert(dec.rgb_mode == IIR_RGB_MODE_GREEN_SOLID);
    assert(dec.rgb_green && !dec.rgb_red && !dec.rgb_blue);
    assert(!dec.buzzer_active);

    in.host_stopped = true;
    dec = IIR_Safety_Evaluate(&st, &in);
    assert(!dec.allow_motor_output);
    assert((dec.stop_reason_mask & IIR_SAFETY_STOP_HOST) != 0u);
    in.host_stopped = false;

    /* Remote SET_LED_BEEP override works only when healthy and not overridden by SOS.
     * 在安全无故障状态下响应远程声光覆盖指令，设置蓝色灯与蜂鸣器。 */
    IIR_Safety_SetLedBeepOverride(&st, 4u, true);
    dec = IIR_Safety_Evaluate(&st, &in);
    assert(dec.allow_motor_output);
    assert(dec.rgb_mode == IIR_RGB_MODE_BLUE_DOCK);
    assert(dec.rgb_blue && dec.buzzer_active);

    /* Remote SET_SOS(1) software E-stop immediately cuts PWM and overrides to SOS alarm.
     * 远程软件 SET_SOS(1) 急停立即切断电机并强制切入最高优先级声光爆闪报警。 */
    IIR_Safety_SetRemoteSos(&st, true);
    in.now_ms = 0u;
    dec = IIR_Safety_Evaluate(&st, &in);
    assert(!dec.allow_motor_output);
    assert(dec.sos_active);
    assert((dec.stop_reason_mask & IIR_SAFETY_STOP_SOS) != 0u);
    assert((dec.safety_flags_byte & (1u << 0)) != 0u);
    assert(dec.rgb_mode == IIR_RGB_MODE_SOS_ALARM);
    assert(dec.rgb_red && !dec.rgb_green && !dec.rgb_blue);
    assert(dec.buzzer_active);

    /* Verify SOS strobe toggle cadence at half-period 150 ms.
     * 验证 150 ms 半周期红灯爆闪与蜂鸣器鸣响节拍切换。 */
    in.now_ms = 150u;
    dec = IIR_Safety_Evaluate(&st, &in);
    assert(!dec.rgb_red && !dec.buzzer_active);

    /* Remote SET_SOS(0) releases the SOS alarm and restores the healthy gate.
     * 远程 SET_SOS(0) 解除 SOS 报警并恢复正常使能。 */
    IIR_Safety_SetRemoteSos(&st, false);
    IIR_Safety_SetLedBeepOverride(&st, 0u, false);
    dec = IIR_Safety_Evaluate(&st, &in);
    assert(dec.allow_motor_output);
    assert(!dec.sos_active);


    /* UART watchdog timeout and battery undervoltage Fail-Closed checks.
     * USART3 看门狗超时与电池严重欠压故障安全停机校验。 */
    in.uart_timed_out = true;
    in.battery_mv = 19800u;
    dec = IIR_Safety_Evaluate(&st, &in);
    assert(!dec.allow_motor_output);
    assert((dec.stop_reason_mask & IIR_SAFETY_STOP_UART_TIMEOUT) != 0u);
    assert((dec.stop_reason_mask & IIR_SAFETY_STOP_UNDERVOLT) != 0u);
}

static void test_hcsr04_math_and_median(void)
{
    assert(BSP_HcSr04_PulseUsToMm(0u) == BSP_HCSR04_INVALID_MM);
    assert(BSP_HcSr04_PulseUsToMm(116u) == BSP_HCSR04_INVALID_MM);
    assert(BSP_HcSr04_PulseUsToMm(117u) == 20u);
    assert(BSP_HcSr04_PulseUsToMm(5831u) == 1000u);
    assert(BSP_HcSr04_PulseUsToMm(26240u) == 4500u);
    assert(BSP_HcSr04_PulseUsToMm(26241u) == BSP_HCSR04_INVALID_MM);
    assert(BSP_HcSr04_PulseUsToMm(28000u) == BSP_HCSR04_INVALID_MM);

    const uint16_t win_valid[5] = {1200u, 300u, 1210u, 4500u, 1190u};
    assert(BSP_HcSr04_MedianFilter5(win_valid) == 1200u);

    const uint16_t win_mixed[5] = {BSP_HCSR04_INVALID_MM, 800u, 820u, 810u, BSP_HCSR04_INVALID_MM};
    assert(BSP_HcSr04_MedianFilter5(win_mixed) == 810u);

    const uint16_t win_too_few[5] = {BSP_HCSR04_INVALID_MM, 500u, BSP_HCSR04_INVALID_MM, 510u, 0xFFFFu};
    assert(BSP_HcSr04_MedianFilter5(win_too_few) == BSP_HCSR04_INVALID_MM);
}

static void test_icm20948_axis_mapping(void)
{
    const int16_t chip_a[3] = {100, -250, 16384};
    int16_t ros_a[3] = {0};
    BSP_Icm20948_RotateChipToRos(chip_a, ros_a);
    assert(ros_a[0] == -250);
    assert(ros_a[1] == -100);
    assert(ros_a[2] == 16384);

    /* Verify INT16_MIN inversion safety guard.
     * 验证 INT16_MIN（-32768）取反映射时的防溢出保护。 */
    const int16_t chip_min[3] = {INT16_MIN, 42, -99};
    int16_t ros_min[3] = {0};
    BSP_Icm20948_RotateChipToRos(chip_min, ros_min);
    assert(ros_min[0] == 42);
    assert(ros_min[1] == INT16_MAX);
    assert(ros_min[2] == -99);
}


static void test_can_auto_dock_logic(void)
{
    BSP_CanDock_State st;
    memset(&st, 0, sizeof(st));

    /* Enable auto-dock with no IR signal yet -> host pre-dock nav twist passes through.
     * 开启自动回充且未收到红外信号时，透传上位机 Nav2 预接近阶段速度指令。 */
    BSP_CanDock_SetEnabled(&st, true, -0.10f, 0.20f);
    float out_vx = 0.0f;
    float out_wz = 0.0f;
    BSP_CanDock_ComputeTwist(&st, 0.25f, -0.15f, true, &out_vx, &out_wz);
    assert(fabsf(out_vx - 0.25f) < 1e-5f && fabsf(out_wz - (-0.15f)) < 1e-5f);

    /* Receive CAN 0x182 frame with L_A + R_A active (bits 5 & 2 -> 0x24), not charging yet,
     * vx=-100 mm/s, vz=200 mrad/s, current=0 mA -> switches immediately to IR guidance.
     * 收到 CAN 0x182 红外有效报文后自动切换为 STM32 红外闭环对接速度。 */
    const uint16_t raw_vx = (uint16_t)((int16_t)-100);
    const uint16_t raw_vz = (uint16_t)((int16_t)200);
    const uint8_t can_ir[8] = {
        (uint8_t)(raw_vx >> 8u), (uint8_t)(raw_vx & 0xFFu),
        0u, 0u,
        (uint8_t)(raw_vz >> 8u), (uint8_t)(raw_vz & 0xFFu),
        0x24u, /* R_A (bit2) + L_A (bit5) */
        10u    /* 300 mA */
    };
    BSP_CanDock_ParseFrame182(can_ir, &st);
    assert(!st.charging);
    assert(st.red_state == 2u);
    assert((st.ir_mask & 0x0Fu) == 0x09u); /* bit0=R_A, bit3=L_A */
    assert(st.charging_current_ma == 300);

    BSP_CanDock_ComputeTwist(&st, 0.25f, -0.15f, true, &out_vx, &out_wz);
    assert(fabsf(out_vx - (-0.10f)) < 1e-5f && fabsf(out_wz - 0.20f) < 1e-5f);

    /* Receive charging bit set (status bit0 = 1), 1500 mA -> stops immediately.
     * 检测到充电触片接通（bit0 = 1）与充电电流后立即输出零速停稳。 */
    const uint8_t can_chg[8] = {0u, 0u, 0u, 0u, 0u, 0u, 0x25u, 50u};
    BSP_CanDock_ParseFrame182(can_chg, &st);
    assert(st.charging);
    assert(st.charging_current_ma == 1500);
    BSP_CanDock_ComputeTwist(&st, 0.25f, -0.15f, true, &out_vx, &out_wz);
    assert(fabsf(out_vx) < 1e-6f && fabsf(out_wz) < 1e-6f);
}

static void test_dock_motion_requires_permission(void)
{
    BSP_CanDock_State st = {0};
    st.allow_recharge = true;
    st.red_state = 1u;
    st.red_vx_mps = -0.1f;
    st.red_vz_rad_s = 0.2f;
    float vx = 1.0f;
    float wz = 1.0f;
    BSP_CanDock_ComputeTwist(&st, 0.0f, 0.0f, false, &vx, &wz);
    assert(vx == 0.0f && wz == 0.0f);
    BSP_CanDock_ComputeTwist(&st, 0.0f, 0.0f, true, &vx, &wz);
    assert(fabsf(vx + 0.1f) < 1e-5f && fabsf(wz - 0.2f) < 1e-5f);
}

static void test_ir_permission_tracks_target_and_expiry(void)
{
    BSP_CanDock_State st = {0};
    st.allow_recharge = true;
    const uint8_t target[8] = {0xffu, 0x9cu, 0u, 0u, 0u, 0xc8u, 0x04u, 0u};
    BSP_CanDock_ParseFrame182(target, &st);
    const uint32_t first = st.target_generation;
    BSP_CanDock_PermitTarget(&st, first, 100u);
    assert(BSP_CanDock_TargetPermitted(&st, 100u));
    BSP_CanDock_ParseFrame182(target, &st);
    assert(st.target_generation == first);
    assert(BSP_CanDock_TargetPermitted(&st, 300u));
    assert(!BSP_CanDock_TargetPermitted(&st, 401u));
    uint8_t changed[8];
    memcpy(changed, target, sizeof(changed));
    changed[5] = 0x9cu;
    BSP_CanDock_ParseFrame182(changed, &st);
    assert(st.target_generation != first);
    BSP_CanDock_PermitTarget(&st, first, 500u);
    assert(!BSP_CanDock_TargetPermitted(&st, 500u));
}

static void test_ir_alignment_reports_the_permitted_reverse_target(void)
{
    BSP_CanDock_State st = {0};
    BSP_CanDock_SetEnabled(&st, true, -0.15f, 0.20f);
    const uint8_t turn[8] = {0u, 0u, 0u, 0u, 0xffu, 0x38u, 0x04u, 0u};
    BSP_CanDock_ParseFrame182(turn, &st);
    assert(fabsf(st.red_vx_mps + 0.15f) < 1e-5f);
    assert(fabsf(st.red_vz_rad_s + 0.20f) < 1e-5f);

    float vx = 1.0f;
    float wz = 1.0f;
    BSP_CanDock_ComputeTwist(&st, 0.0f, 0.0f, false, &vx, &wz);
    assert(vx == 0.0f && wz == 0.0f);
    BSP_CanDock_PermitTarget(&st, st.target_generation, 100u);
    BSP_CanDock_ComputeTwist(&st, 0.0f, 0.0f,
                            BSP_CanDock_TargetPermitted(&st, 100u), &vx, &wz);
    assert(vx == st.red_vx_mps && wz == st.red_vz_rad_s);
}

static void test_ir_target_is_invalidated_when_can_status_expires(void)
{
    BSP_CanDock_State st = {0};
    const uint8_t target[8] = {0xffu, 0x9cu, 0u, 0u, 0u, 0xc8u, 0x04u, 0u};
    BSP_CanDock_SetEnabled(&st, true, -0.1f, 0.2f);
    BSP_CanDock_ParseFrame182(target, &st);
    BSP_CanDock_PermitTarget(&st, st.target_generation, 10u);
    BSP_CanDock_InvalidateTarget(&st);
    assert(st.red_state == 0u && !st.allow_recharge && !st.permission_valid);
    assert(st.red_vx_mps == 0.0f && st.red_vz_rad_s == 0.0f);
}

static void test_revoked_ir_target_remains_a_forced_stop(void)
{
    BSP_CanDock_State st = {0};
    const uint8_t first[8] = {0xffu, 0x9cu, 0u, 0u, 0u, 0xc8u, 0x04u, 0u};
    uint8_t changed[8];
    memcpy(changed, first, sizeof(changed));
    changed[5] = 0x9cu;
    BSP_CanDock_SetEnabled(&st, true, -0.1f, 0.2f);
    BSP_CanDock_ParseFrame182(first, &st);
    BSP_CanDock_PermitTarget(&st, st.target_generation, 10u);
    BSP_CanDock_ParseFrame182(changed, &st);
    float vx = 1.0f;
    float wz = 1.0f;
    BSP_CanDock_ComputeTwist(&st, 0.2f, 0.1f, false, &vx, &wz);
    assert(vx == 0.0f && wz == 0.0f);
    assert(st.allow_recharge);
    BSP_CanDock_PermitTarget(&st, st.target_generation, 20u);
    BSP_CanDock_ComputeTwist(&st, 0.2f, 0.1f,
                              BSP_CanDock_TargetPermitted(&st, 20u), &vx, &wz);
    assert(fabsf(vx + 0.1f) < 1e-5f && fabsf(wz - 0.156f) < 1e-5f);
}

static void test_expired_ir_permission_keeps_host_motion_stopped(void)
{
    BSP_CanDock_State st = {0};
    const uint8_t target[8] = {0xffu, 0x9cu, 0u, 0u, 0u, 0xc8u, 0x04u, 0u};
    BSP_CanDock_SetEnabled(&st, true, -0.1f, 0.2f);
    BSP_CanDock_ParseFrame182(target, &st);
    BSP_CanDock_PermitTarget(&st, st.target_generation, 10u);
    assert(BSP_CanDock_ExpirePermission(&st, 311u));

    float vx = 1.0f;
    float wz = 1.0f;
    BSP_CanDock_ComputeTwist(&st, 0.2f, 0.1f, false, &vx, &wz);
    assert(vx == 0.0f && wz == 0.0f);
    assert(!BSP_CanDock_ExpirePermission(&st, 321u));
    BSP_CanDock_ComputeTwist(&st, 0.2f, 0.1f, false, &vx, &wz);
    assert(vx == 0.0f && wz == 0.0f);
}

static void test_changed_ir_target_invalidates_pending_motor_output(void)
{
    BSP_CanDock_State live = {0};
    const uint8_t target[8] = {0xffu, 0x9cu, 0u, 0u, 0u, 0xc8u, 0x04u, 0u};
    uint8_t changed[8];
    memcpy(changed, target, sizeof(changed));
    changed[5] = 0x9cu;
    BSP_CanDock_SetEnabled(&live, true, -0.1f, 0.2f);
    BSP_CanDock_ParseFrame182(target, &live);
    BSP_CanDock_PermitTarget(&live, live.target_generation, 10u);
    const BSP_CanDock_State snapshot = live;
    assert(BSP_CanDock_OutputCurrent(&snapshot, &live, 10u));
    assert(!BSP_CanDock_OutputCurrent(&snapshot, &live, 311u));
    BSP_CanDock_ParseFrame182(changed, &live);
    assert(!BSP_CanDock_OutputCurrent(&snapshot, &live, 10u));
}

static void test_dock_debounce_keeps_target_and_refreshes_telemetry(void)
{
    const uint8_t idle[8] = {0};
    const uint8_t first[8] = {0xffu, 0x9cu, 0u, 0u, 0u, 0xc8u, 0x04u, 0u};
    const uint8_t changed[8] = {0xffu, 0x9cu, 0u, 0u, 0u, 0x64u, 0x24u, 0xffu};
    BSP_CanDock_State live;
    BSP_CanDock_State decoded = {0};

    BSP_CanDock_ApplyStatusFrame(idle, 100u);
    BSP_CanDock_ApplyStatusFrame(first, 110u);
    BSP_CanDock_GetState(&live);
    const uint32_t generation = live.target_generation;
    assert(fabsf(live.red_vz_rad_s - 0.20f) < 1e-6f);

    BSP_CanDock_ParseFrame182(changed, &decoded);
    assert(decoded.ir_mask == 0x29u && decoded.red_state == 2u);
    assert(decoded.charging_current_ma == -30 && !decoded.charging);

    BSP_CanDock_ApplyStatusFrame(changed, 120u);
    BSP_CanDock_ApplyStatusFrame(changed, 269u);
    BSP_CanDock_GetState(&live);
    assert(live.target_generation == generation);
    assert(fabsf(live.red_vz_rad_s - 0.20f) < 1e-6f);
    assert(live.ir_mask == decoded.ir_mask && live.red_state == decoded.red_state);
    assert(live.charging_current_ma == decoded.charging_current_ma);

    BSP_CanDock_ApplyStatusFrame(changed, 270u);
    BSP_CanDock_GetState(&live);
    assert(live.target_generation != generation);
    assert(fabsf(live.red_vz_rad_s - 0.10f) < 1e-6f);

    BSP_CanDock_ApplyStatusFrame(idle, 280u);
    BSP_CanDock_GetState(&live);
    assert(live.red_state == 0u && live.red_vz_rad_s == 0.0f);
}

static void test_dock_charging_current_wire_boundaries(void)
{
    const struct {
        uint8_t raw;
        int16_t milliamps;
        bool charging;
    } cases[] = {
        {33u, 990, false},
        {34u, 1020, true},
        {128u, 3840, true},
        {129u, -3810, false},
    };
    uint8_t frame[8] = {0xffu, 0x9cu, 0u, 0u, 0u, 0xc8u, 0x04u, 0u};
    for (size_t i = 0u; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        BSP_CanDock_State decoded = {0};
        frame[7] = cases[i].raw;
        BSP_CanDock_ParseFrame182(frame, &decoded);
        assert(decoded.charging_current_ma == cases[i].milliamps);
        assert(decoded.charging == cases[i].charging);
        const float expected_target = cases[i].charging ? 0.0f : 0.20f;
        assert(fabsf(decoded.red_vz_rad_s - expected_target) < 1e-6f);
    }
}

static void test_reenabling_dock_changes_target_generation(void)
{
    BSP_CanDock_State st = {0};
    const uint8_t target[8] = {0xffu, 0x9cu, 0u, 0u, 0u, 0xc8u, 0x04u, 0u};
    BSP_CanDock_ParseFrame182(target, &st);
    BSP_CanDock_SetEnabled(&st, true, -0.1f, 0.2f);
    const uint32_t first = st.target_generation;
    BSP_CanDock_PermitTarget(&st, first, 10u);
    BSP_CanDock_SetEnabled(&st, false, 0.0f, 0.0f);
    BSP_CanDock_SetEnabled(&st, true, -0.1f, 0.2f);
    assert(st.target_generation != first);
    BSP_CanDock_PermitTarget(&st, first, 20u);
    assert(!BSP_CanDock_TargetPermitted(&st, 20u));
}

static void test_dock_revocation_clears_on_disable_and_stop(void)
{
    const uint8_t target[8] = {0xffu, 0x9cu, 0u, 0u, 0u, 0xc8u, 0x04u, 0u};
    Motor_RegisterOutputDriver(dock_mock_hw_driver, (int16_t)IIR_MOTOR_MAX_PWM);
    Motor_SetPwmSlewLimit(0);

    /* Arm auto-dock, inject an IR target, and grant its 300 ms permission.
     * 开启自动回充、注入红外目标并授予 300 ms 运动许可。 */
    BSP_CanDock_ApplyHostCommand(true, -0.10f, 0.20f);
    BSP_CanDock_ApplyStatusFrame(target, 1000u);
    BSP_CanDock_State st;
    BSP_CanDock_GetState(&st);
    BSP_CanDock_ApplyTargetPermission(st.target_generation, 1000u);
    BSP_CanDock_GetState(&st);
    assert(BSP_CanDock_TargetPermitted(&st, 1000u));

    /* Expired permission latches motion_revoked and blocks the PWM gate.
     * 许可过期锁存 motion_revoked 并阻断 PWM 门禁。 */
    BSP_CanDock_ExpireGlobalPermission(1301u);
    BSP_CanDock_GetState(&st);
    assert(st.motion_revoked);
    assert(!st.allow_recharge);
    BSP_CanDock_State snapshot = st;
    assert(!BSP_CanDock_GlobalOutputCurrent(&snapshot, 1301u));

    /* Explicit SET_AUTO_DOCK(false) clears the latch.
     * 显式关闭自动回充清除锁存。 */
    BSP_CanDock_ApplyHostCommand(false, 0.0f, 0.0f);
    BSP_CanDock_GetState(&st);
    assert(!st.motion_revoked);
    snapshot = st;
    assert(BSP_CanDock_GlobalOutputCurrent(&snapshot, 1301u));

    /* Re-arm and expire again; the host STOP path uses the same ApplyHostCommand(false).
     * 重新开启后再次过期；上位机 STOP 路径调用同一个 ApplyHostCommand(false)。 */
    BSP_CanDock_ApplyHostCommand(true, -0.10f, 0.20f);
    BSP_CanDock_ApplyStatusFrame(target, 1400u);
    BSP_CanDock_GetState(&st);
    BSP_CanDock_ApplyTargetPermission(st.target_generation, 1400u);
    BSP_CanDock_GetState(&st);
    assert(BSP_CanDock_TargetPermitted(&st, 1400u));
    BSP_CanDock_ExpireGlobalPermission(1801u);
    BSP_CanDock_GetState(&st);
    assert(st.motion_revoked);
    BSP_CanDock_ApplyHostCommand(false, 0.0f, 0.0f);
    BSP_CanDock_GetState(&st);
    assert(!st.motion_revoked);

    /* Sustained 10 Hz plain CMD_VEL frames keep the gate open and drive four non-zero PWM channels.
     * 持续 10 Hz 普通 CMD_VEL 帧保持门禁放行，四路 PWM 均正常非零。 */
    const int16_t cmd_pwm[IIR_MOTOR_CHANNEL_COUNT] = {2000, -1800, 2400, -2200};
    for (uint32_t i = 0u; i < 20u; ++i) {
        const uint32_t now_ms = 1900u + i * 100u;
        BSP_CanDock_GetState(&snapshot);
        const bool gate = BSP_CanDock_GlobalOutputCurrent(&snapshot, now_ms);
        assert(gate);

        float vx = 0.0f;
        float wz = 0.0f;
        BSP_CanDock_ComputeTwist(&snapshot, 0.4f, 0.0f,
                                 BSP_CanDock_TargetPermitted(&snapshot, now_ms),
                                 &vx, &wz);
        assert(fabsf(vx - 0.4f) < 1e-5f);
        assert(fabsf(wz) < 1e-6f);

        Motor_ApplyOutput(cmd_pwm, gate);
        for (uint32_t ch = 0u; ch < IIR_MOTOR_CHANNEL_COUNT; ++ch) {
            assert(s_dock_mock_pwm[ch] == cmd_pwm[ch]);
        }
    }

    /* A later CAN silence in plain mode must not re-latch the gate.
     * 普通模式下随后的 CAN 断流不得重新锁存回充门。 */
    BSP_CanDock_ApplyStatusTimeout(4001u);
    BSP_CanDock_GetState(&st);
    assert(!st.motion_revoked);
    assert(BSP_CanDock_GlobalOutputCurrent(&st, 4001u));
}

static void test_can_silence_without_recharge_does_not_lockout_remote(void)
{
    const uint8_t target[8] = {0xffu, 0x9cu, 0u, 0u, 0u, 0xc8u, 0x04u, 0u};

    /* No SET_AUTO_DOCK: IR frames may arrive but only form a stale plain-mode target.
     * 未开启自动回充：即使收到红外帧也只构成普通模式的残留目标。 */
    BSP_CanDock_ApplyStatusFrame(target, 1000u);
    BSP_CanDock_State st;
    BSP_CanDock_GetState(&st);
    assert(!st.allow_recharge);
    assert(!st.motion_revoked);
    assert(st.red_state != 0u);

    /* More than 1 s of CAN silence invalidates the target without latching motion_revoked.
     * 超过 1 秒的 CAN 静默仅作废目标，不锁存 motion_revoked。 */
    assert(BSP_CanDock_StatusTimedOut(1000u, 2001u));
    BSP_CanDock_ApplyStatusTimeout(2001u);
    BSP_CanDock_GetState(&st);
    assert(!st.allow_recharge);
    assert(!st.motion_revoked);
    assert(st.red_state == 0u);

    /* Plain 0.4 m/s remote control still passes the dock gate.
     * 普通 0.4 m/s 遥控速度仍可通过回充门禁。 */
    assert(BSP_CanDock_GlobalOutputCurrent(&st, 2001u));
    float vx = 0.0f;
    float wz = 0.0f;
    BSP_CanDock_ComputeTwist(&st, 0.4f, 0.0f, false, &vx, &wz);
    assert(fabsf(vx - 0.4f) < 1e-5f);
    assert(fabsf(wz) < 1e-6f);
}

static void test_protocol_v3_extensions(void)
{
    const IIR_ExtStatusFrame ext_in = {
        .charging_state = 0x17u, /* bit4 = latched auto-dock motion revocation.
                                   * bit4 = 自动回充运动撤销锁存。 */
        .charging_current_ma = -1200,
        .ir_mask = 0x29u,
        .safety_flags = 0x0Au,
        .d50a_alarm_mask = 0x81u,
    };
    uint8_t raw[IIR_PROTO_CMD_FRAME_LEN] = {0};
    assert(IIR_Proto_EncodeExtStatusFrame(&ext_in, raw));
    assert(raw[0] == IIR_PROTO_EXT_HEADER && raw[1] == IIR_PROTO_CMD_EXT_STATUS);
    assert(raw[2] == IIR_PROTO_VERSION && raw[10] == IIR_PROTO_EXT_TAIL);

    IIR_ExtStatusFrame ext_out;
    assert(IIR_Proto_DecodeExtStatusFrame(raw, &ext_out));
    assert(ext_out.charging_state == ext_in.charging_state);
    assert(ext_out.charging_current_ma == ext_in.charging_current_ma);
    assert(ext_out.ir_mask == ext_in.ir_mask);
    assert(ext_out.safety_flags == ext_in.safety_flags);
    assert(ext_out.d50a_alarm_mask == ext_in.d50a_alarm_mask);

    /* Corrupt BCC byte must fail decode.
     * 破坏 BCC 校验位后必须拒绝解码扩展状态帧。 */
    raw[9] ^= 0xFFu;
    assert(!IIR_Proto_DecodeExtStatusFrame(raw, &ext_out));

    const uint32_t sid = 0x99887766u;
    IIR_Proto_RxContext ctx;
    IIR_Proto_RxInit(&ctx, sid, true);

    uint8_t frame[IIR_PROTO_CMD_FRAME_LEN];
    IIR_ProtoRxEvent ev;

    /* Reject extended service command before session handshake.
     * 完成会话握手之前必须拒绝扩展控制指令。 */
    assert(IIR_Proto_EncodeAutoDockCmd(true, -120, 250, 0u, false, frame));
    for (size_t i = 0u; i + 1u < sizeof(frame); ++i) {
        assert(IIR_Proto_RxFeedByte(&ctx, frame[i], &ev) == IIR_PROTO_RX_INCOMPLETE);
    }
    assert(IIR_Proto_RxFeedByte(&ctx, frame[10], &ev) == IIR_PROTO_RX_ERR_NO_SESSION);

    /* Establish v3 session.
     * 建立 v3 会话。 */
    assert(IIR_Proto_EncodeSessionFrame(sid, frame));
    for (size_t i = 0u; i + 1u < sizeof(frame); ++i) {
        (void)IIR_Proto_RxFeedByte(&ctx, frame[i], &ev);
    }
    assert(IIR_Proto_RxFeedByte(&ctx, frame[10], &ev) == IIR_PROTO_RX_SESSION_ACK);

    /* Unsequenced SET_AUTO_DOCK (sub=0x01) accepted after session.
     * 会话确认后允许通过固定子字节 0x01 发送无序号自动回充指令。 */
    assert(IIR_Proto_EncodeAutoDockCmd(true, -120, 250, 0u, false, frame));
    for (size_t i = 0u; i + 1u < sizeof(frame); ++i) {
        (void)IIR_Proto_RxFeedByte(&ctx, frame[i], &ev);
    }
    assert(IIR_Proto_RxFeedByte(&ctx, frame[10], &ev) == IIR_PROTO_RX_AUTO_DOCK_CMD);
    assert(ev.auto_dock_enable);
    assert(fabsf(ev.dock_vx_mps - (-0.12f)) < 1e-4f);
    assert(fabsf(ev.dock_vz_rad_s - 0.25f) < 1e-4f);

    /* Sequenced SET_SOS(true) with seq=5 accepted and advances seq anchor.
     * 带序号 seq=5 的远程 SET_SOS(1) 被接收并更新序列锚点。 */
    assert(IIR_Proto_EncodeSetSosCmd(true, 5u, true, frame));
    for (size_t i = 0u; i + 1u < sizeof(frame); ++i) {
        (void)IIR_Proto_RxFeedByte(&ctx, frame[i], &ev);
    }
    assert(IIR_Proto_RxFeedByte(&ctx, frame[10], &ev) == IIR_PROTO_RX_SOS_CMD);
    assert(ev.sos_active && ev.seq == 5u);

    /* Sequenced SET_LED_BEEP with seq=6 accepted cleanly.
     * 带序号 seq=6 的 SET_LED_BEEP 指令被正确解析接收。 */
    assert(IIR_Proto_EncodeSetLedBeepCmd(2u, true, 6u, true, frame));
    for (size_t i = 0u; i + 1u < sizeof(frame); ++i) {
        (void)IIR_Proto_RxFeedByte(&ctx, frame[i], &ev);
    }
    assert(IIR_Proto_RxFeedByte(&ctx, frame[10], &ev) == IIR_PROTO_RX_LED_BEEP_CMD);
    assert(ev.led_beep_mode == 2u && ev.beep_enable && ev.seq == 6u);

    /* Echo signature filter drops matching loopback probes.
     * 登记本地遥测签名后，回显探测器帧应触发 IIR_PROTO_RX_ERR_ECHO 拦截。 */
    const uint8_t echo_sig[6] = {0x43u, 0x44u, 0x45u, 0x46u, 0x47u, 0x48u};
    IIR_Proto_RxSetEchoSignature(&ctx, 0x00u, echo_sig);
    frame[0] = IIR_PROTO_FRAME_HEADER;
    frame[1] = 0x00u;
    frame[2] = IIR_PROTO_CAP_HOST_ACK | 7u;
    memcpy(&frame[3], echo_sig, 6u);
    frame[9] = IIR_Proto_CheckBcc(frame, 9u);
    frame[10] = IIR_PROTO_FRAME_TAIL;
    for (size_t i = 0u; i + 1u < sizeof(frame); ++i) {
        (void)IIR_Proto_RxFeedByte(&ctx, frame[i], &ev);
    }
    assert(IIR_Proto_RxFeedByte(&ctx, frame[10], &ev) == IIR_PROTO_RX_ERR_ECHO);
    assert(ctx.frames_echo == 1u);
}

static void test_enter_isp_safety_interlock(void)
{
    IIR_SafetyState st;
    IIR_Safety_Init(&st, 0u);

    IIR_IspCheckInputs in;
    memset(&in, 0, sizeof(in));

    /* Stationary, zero PWM, no SOS, not auto-docking -> safe to enter ISP.
     * 四轮目标/实测速度与 PWM 全零且无 SOS/自动回充时，允许进入 ISP。 */
    assert(IIR_Safety_CheckEnterIsp(&st, &in) == (uint8_t)IIR_ISP_REJECT_NONE);

    /* Non-zero target wheel speed must be rejected.
     * 任意轮目标速度非零时必须拒绝进入 ISP。 */
    in.target_wheel_mps[1] = 0.05f;
    assert((IIR_Safety_CheckEnterIsp(&st, &in) & IIR_ISP_REJECT_TARGET_SPEED) != 0u);
    in.target_wheel_mps[1] = 0.0f;

    /* Non-zero measured wheel speed must be rejected.
     * 任意轮实测速度非零时必须拒绝进入 ISP。 */
    in.measured_wheel_mps[2] = -0.02f;
    assert((IIR_Safety_CheckEnterIsp(&st, &in) & IIR_ISP_REJECT_MEAS_SPEED) != 0u);
    in.measured_wheel_mps[2] = 0.0f;

    /* Non-zero hardware CCR or applied PWM must be rejected.
     * 任意通道 PWM 非零时必须拒绝进入 ISP。 */
    in.pwm_counts[0] = 500u;
    assert((IIR_Safety_CheckEnterIsp(&st, &in) & IIR_ISP_REJECT_PWM_NONZERO) != 0u);
    in.pwm_counts[0] = 0u;
    in.applied_pwm[3] = -100;
    assert((IIR_Safety_CheckEnterIsp(&st, &in) & IIR_ISP_REJECT_PWM_NONZERO) != 0u);
    in.applied_pwm[3] = 0;

    /* Active remote SOS (software) must be rejected.
     * 处于远程软件 SOS 态时必须拒绝进入 ISP。 */
    IIR_Safety_SetRemoteSos(&st, true);
    assert((IIR_Safety_CheckEnterIsp(&st, &in) & IIR_ISP_REJECT_SOS_ACTIVE) != 0u);
    IIR_Safety_SetRemoteSos(&st, false);

    /* Auto-docking motion active must be rejected.
     * 处于自动回充对接运动中时必须拒绝进入 ISP。 */
    in.docking_motion_active = true;
    assert((IIR_Safety_CheckEnterIsp(&st, &in) & IIR_ISP_REJECT_DOCK_ACTIVE) != 0u);
    in.docking_motion_active = false;

    /* NaN or NULL inputs fail closed.
     * NaN 或空指针输入必须故障安全拒绝。 */
    in.measured_wheel_mps[0] = NAN;
    assert(IIR_Safety_CheckEnterIsp(&st, &in) != (uint8_t)IIR_ISP_REJECT_NONE);
    assert(IIR_Safety_CheckEnterIsp(NULL, &in) == (uint8_t)IIR_ISP_REJECT_INVALID_INPUT);
    assert(IIR_Safety_CheckEnterIsp(&st, NULL) == (uint8_t)IIR_ISP_REJECT_INVALID_INPUT);
}

static void test_hcsr04_open_space_and_fault_debounce(void)
{
    BSP_HcSr04_FaultState fs;
    BSP_HcSr04_FaultStateInit(&fs);

    /* Open-space timeout is normalized to max range and never increments fault streak.
     * 空旷无回波超时映射为最大量程 4500 mm，且不累加硬件故障计数。 */
    assert(BSP_HCSR04_TRIG_WIDTH_US >= 15u);
    assert(BSP_HCSR04_TRIG_PERIOD_MS >= 60u);
    for (uint8_t i = 0u; i < 10u; ++i) {
        assert(BSP_HcSr04_StepFaultDebounce(&fs, BSP_HCSR04_OUTCOME_OPEN_SPACE, 0u) == BSP_HCSR04_MAX_MM);
        assert(!fs.fault_active);
    }

    /* Transient hardware faults below debounce threshold must not latch fault_active.
     * 低于连续故障去抖次数的偶发超时不触发故障锁存；第 6 次起进入故障态。 */
    for (uint8_t i = 0u; i + 1u < BSP_HCSR04_FAULT_DEBOUNCE; ++i) {
        assert(BSP_HcSr04_StepFaultDebounce(&fs, BSP_HCSR04_OUTCOME_HW_FAULT, 0u) == BSP_HCSR04_INVALID_MM);
        assert(!fs.fault_active);
    }
    assert(BSP_HcSr04_StepFaultDebounce(&fs, BSP_HCSR04_OUTCOME_HW_FAULT, 0u) == BSP_HCSR04_INVALID_MM);
    assert(fs.fault_active);

    /* Recovery requires RECOVER_DEBOUNCE consecutive valid/open-space cycles.
     * 故障恢复需要连续 RECOVER_DEBOUNCE 次有效或空旷周期确认后才退出故障态。 */
    for (uint8_t i = 0u; i + 1u < BSP_HCSR04_RECOVER_DEBOUNCE; ++i) {
        assert(BSP_HcSr04_StepFaultDebounce(&fs, BSP_HCSR04_OUTCOME_VALID, 300u) == BSP_HCSR04_INVALID_MM);
        assert(fs.fault_active);
    }
    assert(BSP_HcSr04_StepFaultDebounce(&fs, BSP_HCSR04_OUTCOME_VALID, 300u) == 300u);
    assert(!fs.fault_active);
}

int main(void)
{
    test_safety_state_machine();
    test_hcsr04_math_and_median();
    test_hcsr04_open_space_and_fault_debounce();
    test_icm20948_axis_mapping();

    test_can_auto_dock_logic();
    test_dock_motion_requires_permission();
    test_ir_permission_tracks_target_and_expiry();
    test_ir_alignment_reports_the_permitted_reverse_target();
    test_ir_target_is_invalidated_when_can_status_expires();
    test_revoked_ir_target_remains_a_forced_stop();
    test_expired_ir_permission_keeps_host_motion_stopped();
    test_changed_ir_target_invalidates_pending_motor_output();
    test_dock_debounce_keeps_target_and_refreshes_telemetry();
    test_dock_charging_current_wire_boundaries();
    test_reenabling_dock_changes_target_generation();
    test_dock_revocation_clears_on_disable_and_stop();
    test_can_silence_without_recharge_does_not_lockout_remote();
    test_protocol_v3_extensions();
    test_enter_isp_safety_interlock();
    printf("test_safety_and_wp2: ALL PASSED\n");
    return 0;
}
