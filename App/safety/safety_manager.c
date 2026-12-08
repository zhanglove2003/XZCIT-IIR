/**
 * @file safety_manager.c
 * @brief Implementation of the pure-C Fail-Closed safety state machine and
 *        SOS audio/visual priority arbiter.
 *        纯 C 故障安全（Fail-Closed）底盘安全状态机与 SOS 声光优先级仲裁实现。
 */

#include "safety_manager.h"

#include <stddef.h>
#include <string.h>

#define IIR_SAFETY_DEFAULT_BLINK_MS 150u

void IIR_Safety_Init(IIR_SafetyState *state, uint16_t undervolt_mv)
{
    if (state == NULL) {
        return;
    }

    memset(state, 0, sizeof(*state));
    state->undervolt_mv = (undervolt_mv > 0u) ? undervolt_mv : IIR_SAFETY_DEFAULT_UNDERVOLT_MV;
    state->alarm_blink_period_ms = IIR_SAFETY_DEFAULT_BLINK_MS;
}

void IIR_Safety_SetRemoteSos(IIR_SafetyState *state, bool active)
{
    if (state == NULL) {
        return;
    }
    state->remote_sos_active = active;
}

void IIR_Safety_SetLedBeepOverride(IIR_SafetyState *state, uint8_t mode, bool beep_enable)
{
    if (state == NULL) {
        return;
    }
    state->remote_led_mode = mode;
    state->remote_beep_active = beep_enable;
}

IIR_SafetyDecision IIR_Safety_Evaluate(const IIR_SafetyState *state,
                                       const IIR_SafetyInputs *inputs)
{
    IIR_SafetyDecision dec;
    memset(&dec, 0, sizeof(dec));

    /* Fail-Closed if caller passes invalid context pointers.
     * 若调用方传入空指针，立即按故障安全停机策略返回禁止输出。 */
    if (state == NULL || inputs == NULL) {
        dec.allow_motor_output = false;
        dec.stop_reason_mask = (uint8_t)IIR_SAFETY_STOP_PE4_ESTOP;
        dec.rgb_mode = IIR_RGB_MODE_WARN_YELLOW;
        dec.rgb_red = true;
        dec.rgb_green = true;
        dec.rgb_blue = false;
        return dec;
    }

    const bool sos_active = state->remote_sos_active;
    const bool undervolt = (inputs->battery_mv < state->undervolt_mv);

    const bool uart_timeout = inputs->uart_timed_out;

    uint8_t stop_mask = (uint8_t)IIR_SAFETY_STOP_NONE;

    if (sos_active) {
        stop_mask |= (uint8_t)IIR_SAFETY_STOP_SOS;
    }
    if (uart_timeout) {
        stop_mask |= (uint8_t)IIR_SAFETY_STOP_UART_TIMEOUT;
    }
    if (undervolt) {
        stop_mask |= (uint8_t)IIR_SAFETY_STOP_UNDERVOLT;
    }

    if (inputs->host_stopped) {
        stop_mask |= (uint8_t)IIR_SAFETY_STOP_HOST;
    }

    dec.stop_reason_mask = stop_mask;
    dec.sos_active = sos_active;
    dec.allow_motor_output = (stop_mask == (uint8_t)IIR_SAFETY_STOP_NONE);

    /* Encode protocol_v3_ext safety_flags bitmask (bit0=SOS, bit2=UART, bit3=UV; bit1=PE4 and bit4=D50A reserved=0).
     * 按照 protocol_v3_ext 契约编码 safety_flags 字段，供 11 字节扩展遥测帧上报（bit1=PE4、bit4=D50A 保留恒 0）。 */
    uint8_t flags = 0u;
    if (sos_active) {
        flags |= (1u << 0);
    }

    if (uart_timeout) {
        flags |= (1u << 2);
    }
    if (undervolt) {
        flags |= (1u << 3);
    }

    if (inputs->host_stopped) {
        flags |= (1u << 5);
    }
    dec.safety_flags_byte = flags;

    const uint32_t period_ms =
        (state->alarm_blink_period_ms > 0u) ? state->alarm_blink_period_ms : IIR_SAFETY_DEFAULT_BLINK_MS;
    const bool strobe_high = (((inputs->now_ms / period_ms) & 1u) == 0u);

    /* Priority 1 (Highest): SOS active triggers immediate high-frequency red strobe & siren.
     * 最高优先级：SOS 报警激活时强制进入红灯高频爆闪与急促蜂鸣，覆盖一切远程灯效。 */
    if (sos_active) {
        dec.rgb_mode = IIR_RGB_MODE_SOS_ALARM;
        dec.rgb_red = strobe_high;
        dec.rgb_green = false;
        dec.rgb_blue = false;
        dec.buzzer_active = strobe_high;
        return dec;
    }

    /* Priority 2: Battery undervoltage warns yellow.
     * 次高优先级：电池严重欠压常亮/指示黄色告警。 */
    if (undervolt) {
        dec.rgb_mode = IIR_RGB_MODE_WARN_YELLOW;
        dec.rgb_red = true;
        dec.rgb_green = true;
        dec.rgb_blue = false;
        dec.buzzer_active = state->remote_beep_active || undervolt;
        return dec;
    }

    /* Priority 3: Explicit remote SET_LED_BEEP override when local hardware is safe.
     * 第三优先级：本地硬件安全无故障时，响应上位机显式下发的 SET_LED_BEEP 声光模式。 */
    if (state->remote_led_mode != 0u) {
        switch (state->remote_led_mode) {
        case 1u:
            dec.rgb_mode = IIR_RGB_MODE_SOS_ALARM;
            dec.rgb_red = strobe_high;
            dec.rgb_green = false;
            dec.rgb_blue = false;
            break;
        case 2u:
            dec.rgb_mode = IIR_RGB_MODE_WARN_YELLOW;
            dec.rgb_red = true;
            dec.rgb_green = true;
            dec.rgb_blue = false;
            break;
        case 3u:
            dec.rgb_mode = IIR_RGB_MODE_GREEN_SOLID;
            dec.rgb_red = false;
            dec.rgb_green = true;
            dec.rgb_blue = false;
            break;
        case 4u:
            dec.rgb_mode = IIR_RGB_MODE_BLUE_DOCK;
            dec.rgb_red = false;
            dec.rgb_green = false;
            dec.rgb_blue = true;
            break;
        case 5u:
        default:
            dec.rgb_mode = IIR_RGB_MODE_ALL_OFF;
            dec.rgb_red = false;
            dec.rgb_green = false;
            dec.rgb_blue = false;
            break;
        }
        dec.buzzer_active = state->remote_beep_active;
        return dec;
    }

    /* Priority 4: Auto-docking indicator (blue) -> Active ROS motion (green) -> Standby heartbeat.
     * 第四优先级：自主回充指示（蓝灯） -> 正常运行使能（绿灯） -> 串口待机心跳。 */
    if (inputs->docking_active) {
        dec.rgb_mode = IIR_RGB_MODE_BLUE_DOCK;
        dec.rgb_red = false;
        dec.rgb_green = false;
        dec.rgb_blue = true;
    } else if (dec.allow_motor_output) {
        dec.rgb_mode = IIR_RGB_MODE_GREEN_SOLID;
        dec.rgb_red = false;
        dec.rgb_green = true;
        dec.rgb_blue = false;
    } else {
        dec.rgb_mode = IIR_RGB_MODE_NORMAL_HEARTBEAT;
        const bool heartbeat_on = (((inputs->now_ms / 500u) & 1u) == 0u);
        dec.rgb_red = false;
        dec.rgb_green = heartbeat_on;
        dec.rgb_blue = false;
    }

    dec.buzzer_active = state->remote_beep_active;
    return dec;
}

uint8_t IIR_Safety_CheckEnterIsp(const IIR_SafetyState *state,
                                 const IIR_IspCheckInputs *inputs)
{
    if (state == NULL || inputs == NULL) {
        return (uint8_t)IIR_ISP_REJECT_INVALID_INPUT;
    }

    uint8_t reason = (uint8_t)IIR_ISP_REJECT_NONE;

    for (uint32_t i = 0u; i < 4u; ++i) {
        const float target_v = inputs->target_wheel_mps[i];
        /* Range test written so NaN/Inf also fails closed into rejection.
         * 使用区间闭合判定，确保 NaN/Inf 等异常浮点同样触发故障安全拒绝。 */
        if (!(target_v >= -IIR_SAFETY_ISP_TARGET_ZERO_MPS &&
              target_v <= IIR_SAFETY_ISP_TARGET_ZERO_MPS)) {
            reason |= (uint8_t)IIR_ISP_REJECT_TARGET_SPEED;
        }

        const float meas_v = inputs->measured_wheel_mps[i];
        if (!(meas_v >= -IIR_SAFETY_ISP_MEAS_ZERO_MPS &&
              meas_v <= IIR_SAFETY_ISP_MEAS_ZERO_MPS)) {
            reason |= (uint8_t)IIR_ISP_REJECT_MEAS_SPEED;
        }

        if (inputs->pwm_counts[i] != 0u || inputs->applied_pwm[i] != 0) {
            reason |= (uint8_t)IIR_ISP_REJECT_PWM_NONZERO;
        }
    }

    if (state->remote_sos_active || inputs->sos_active) {
        reason |= (uint8_t)IIR_ISP_REJECT_SOS_ACTIVE;
    }

    if (inputs->docking_motion_active) {
        reason |= (uint8_t)IIR_ISP_REJECT_DOCK_ACTIVE;
    }

    return reason;
}
