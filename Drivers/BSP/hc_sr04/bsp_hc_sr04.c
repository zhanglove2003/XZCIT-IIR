/**
 * @file bsp_hc_sr04.c
 * @brief Implementation of wide-voltage HC-SR04 ultrasonic BSP driver using
 *        TIM1_CH1 hardware input capture on PE9 and DWT-paced 20 us PE11 TRIG pulse.
 *        基于 PE9 TIM1_CH1 硬件输入捕获与 PE11 20 us 脉冲触发的宽压版 HC-SR04 驱动实现。
 */

#include "hc_sr04/bsp_hc_sr04.h"

#ifdef USE_HAL_DRIVER
#include "main.h"
#endif

#include <stddef.h>

/* Sound speed round-trip bounds for 20..4500 mm (~343 m/s at 20 C).
 * 20 C 下 20..4500 mm 有效声波往返脉宽阈值（117..26240 us）。 */
#define HCSR04_MIN_PULSE_US      117u
#define HCSR04_MAX_PULSE_US      26240u
#define HCSR04_MAX_OPEN_PULSE_US 42000u
#define HCSR04_STALE_MS          650u

uint16_t BSP_HcSr04_PulseUsToMm(uint32_t pulse_us)
{
    if (pulse_us < HCSR04_MIN_PULSE_US || pulse_us > HCSR04_MAX_PULSE_US) {
        return BSP_HCSR04_INVALID_MM;
    }

    const uint32_t dist_mm = (pulse_us * 343u + 1000u) / 2000u;
    if (dist_mm < BSP_HCSR04_MIN_MM || dist_mm > BSP_HCSR04_MAX_MM) {
        return BSP_HCSR04_INVALID_MM;
    }
    return (uint16_t)dist_mm;
}

uint16_t BSP_HcSr04_MedianFilter5(const uint16_t window[BSP_HCSR04_MEDIAN_LEN])
{
    if (window == NULL) {
        return BSP_HCSR04_INVALID_MM;
    }

    uint16_t valid[BSP_HCSR04_MEDIAN_LEN];
    uint8_t count = 0u;
    for (uint8_t i = 0u; i < BSP_HCSR04_MEDIAN_LEN; ++i) {
        const uint16_t v = window[i];
        if (v != BSP_HCSR04_INVALID_MM &&
            v >= BSP_HCSR04_MIN_MM &&
            v <= BSP_HCSR04_MAX_MM) {
            valid[count++] = v;
        }
    }

    /* Require at least 3 valid echoes inside the 5-sample window to reject spikes.
     * 在 5 点滑动窗口内要求至少包含 3 个有效回波，抑制偶发杂波干扰。 */
    if (count < 3u) {
        return BSP_HCSR04_INVALID_MM;
    }

    /* Insertion sort over small fixed buffer (<= 5 elements).
     * 对不超过 5 个元素的定长数组执行插入排序。 */
    for (uint8_t i = 1u; i < count; ++i) {
        const uint16_t key = valid[i];
        int8_t j = (int8_t)(i - 1u);
        while (j >= 0 && valid[j] > key) {
            valid[j + 1] = valid[j];
            j--;
        }
        valid[j + 1] = key;
    }

    if ((count & 1u) != 0u) {
        return valid[count / 2u];
    }
    return (uint16_t)(((uint32_t)valid[count / 2u - 1u] + (uint32_t)valid[count / 2u]) / 2u);
}

void BSP_HcSr04_FaultStateInit(BSP_HcSr04_FaultState *state)
{
    if (state == NULL) {
        return;
    }
    state->fault_active = false;
    state->fault_streak = 0u;
    state->recover_streak = 0u;
}

uint16_t BSP_HcSr04_StepFaultDebounce(BSP_HcSr04_FaultState *state,
                                      BSP_HcSr04_CycleOutcome outcome,
                                      uint16_t sample_mm)
{
    uint16_t normalized = BSP_HCSR04_INVALID_MM;
    if (outcome == BSP_HCSR04_OUTCOME_VALID) {
        if (sample_mm >= BSP_HCSR04_MIN_MM && sample_mm <= BSP_HCSR04_MAX_MM) {
            normalized = sample_mm;
        } else {
            /* Out-of-bounds positive capture treated as max open range.
             * 超出有效边界的正向脉宽按满量程空旷距离处理。 */
            outcome = BSP_HCSR04_OUTCOME_OPEN_SPACE;
            normalized = BSP_HCSR04_MAX_MM;
        }
    } else if (outcome == BSP_HCSR04_OUTCOME_OPEN_SPACE) {
        /* Open-space timeout is valid clear perception at max range, not a hardware fault.
         * 前方空旷无回波超时属于有效无障碍状态，上报最大量程而不置故障。 */
        normalized = BSP_HCSR04_MAX_MM;
    }

    if (state == NULL) {
        return normalized;
    }

    if (outcome == BSP_HCSR04_OUTCOME_HW_FAULT) {
        state->recover_streak = 0u;
        if (state->fault_streak < 255u) {
            state->fault_streak++;
        }
        if (state->fault_streak >= BSP_HCSR04_FAULT_DEBOUNCE) {
            state->fault_active = true;
        }
        return BSP_HCSR04_INVALID_MM;
    }

    state->fault_streak = 0u;
    if (state->fault_active) {
        if (state->recover_streak < 255u) {
            state->recover_streak++;
        }
        if (state->recover_streak < BSP_HCSR04_RECOVER_DEBOUNCE) {
            /* Keep fault active until consecutive recovery cycles confirm sensor health.
             * 故障恢复阶段需连续满足多周期健康条件才解除故障态，防止边界闪烁。 */
            return BSP_HCSR04_INVALID_MM;
        }
        state->fault_active = false;
        state->recover_streak = 0u;
    }
    return normalized;
}

#ifdef USE_HAL_DRIVER
static TIM_HandleTypeDef *s_htim1 = NULL;
static uint16_t s_window[BSP_HCSR04_MEDIAN_LEN];
static uint8_t s_win_idx = 0u;
static volatile uint16_t s_rising_ccr = 0u;
static volatile bool s_waiting_falling = false;
static volatile bool s_saw_rising_edge = false;
static volatile bool s_cycle_pending = false;
static volatile uint16_t s_latest_filtered_mm = BSP_HCSR04_MAX_MM;
static volatile uint32_t s_last_trig_ms = 0u;
static volatile uint32_t s_last_valid_ms = 0u;
static BSP_HcSr04_FaultState s_fault_state;

/* Fill the 5-point sliding window uniformly (used on init and fault recovery).
 * 使用统一样本填充 5 点滑动窗口（用于初始化与故障恢复清零历史无效值）。 */
static void fill_window(uint16_t fill_mm)
{
    for (uint8_t i = 0u; i < BSP_HCSR04_MEDIAN_LEN; ++i) {
        s_window[i] = fill_mm;
    }
    s_win_idx = 0u;
}

/* Classify one measurement cycle through debounce state machine and refresh median snapshot.
 * 通过去抖状态机分类处理单周期结果，并在有效或故障确认时刷新中值滤波输出。 */
static void push_cycle_outcome(BSP_HcSr04_CycleOutcome outcome, uint16_t sample_mm, uint32_t now_ms)
{
    const bool was_fault = s_fault_state.fault_active;
    const uint16_t normalized = BSP_HcSr04_StepFaultDebounce(&s_fault_state, outcome, sample_mm);

    if (s_fault_state.fault_active) {
        s_latest_filtered_mm = BSP_HCSR04_INVALID_MM;
        return;
    }
    if (normalized == BSP_HCSR04_INVALID_MM) {
        /* Transient single miss below fault debounce: preserve last valid output and freshness.
         * 未达连续故障去抖阈值的偶发单次丢波：保持上一稳定输出而不误报 0xFFFF。 */
        return;
    }

    if (was_fault) {
        fill_window(normalized);
    } else {
        s_window[s_win_idx] = normalized;
        s_win_idx = (uint8_t)((s_win_idx + 1u) % BSP_HCSR04_MEDIAN_LEN);
    }

    const uint16_t filtered = BSP_HcSr04_MedianFilter5(s_window);
    if (filtered != BSP_HCSR04_INVALID_MM) {
        s_latest_filtered_mm = filtered;
        s_last_valid_ms = now_ms;
    }
}

/* Emit a >= 20 us trigger pulse on PE11 timed via Cortex-M4 DWT cycle counter.
 * 利用 Cortex-M4 DWT 周期计数器在 PE11 上发出 >= 20 us 稳定触发脉冲。 */
static void trig_pulse_20us(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    const uint32_t cycles_trig = (SystemCoreClock / 1000000u) * BSP_HCSR04_TRIG_WIDTH_US;
    HAL_GPIO_WritePin(IIR_HC_TRIG_GPIO_Port, IIR_HC_TRIG_Pin, GPIO_PIN_SET);
    const uint32_t start = DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles_trig) {
        /* Brief trigger pulse width timing; global interrupts remain enabled.
         * 维持 20 us 触发脉冲宽度，期间保持全局中断开启。 */
    }
    HAL_GPIO_WritePin(IIR_HC_TRIG_GPIO_Port, IIR_HC_TRIG_Pin, GPIO_PIN_RESET);
}

bool BSP_HcSr04_Init(TIM_HandleTypeDef *htim_echo)
{
    if (htim_echo == NULL) {
        return false;
    }

    s_htim1 = htim_echo;
    fill_window(BSP_HCSR04_MAX_MM);
    BSP_HcSr04_FaultStateInit(&s_fault_state);
    s_rising_ccr = 0u;
    s_waiting_falling = false;
    s_saw_rising_edge = false;
    s_cycle_pending = false;
    s_latest_filtered_mm = BSP_HCSR04_MAX_MM;
    s_last_trig_ms = HAL_GetTick();
    s_last_valid_ms = s_last_trig_ms;

    HAL_GPIO_WritePin(IIR_HC_TRIG_GPIO_Port, IIR_HC_TRIG_Pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_CAPTUREPOLARITY(s_htim1, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_RISING);
    return HAL_TIM_IC_Start_IT(s_htim1, TIM_CHANNEL_1) == HAL_OK;
}

void BSP_HcSr04_PeriodicTick(uint32_t now_ms)
{
    if (s_htim1 == NULL) {
        return;
    }

    /* Resolve pending cycle after 42 ms: open-space timeout if rising edge was seen, fault otherwise.
     * 超过 42 ms 超时窗口后收敛当前周期：曾捕获上升沿则按空旷最大量程处理，否则计入漏触发异常。 */
    if (s_cycle_pending && (uint32_t)(now_ms - s_last_trig_ms) >= BSP_HCSR04_TIMEOUT_MS) {
        __disable_irq();
        const bool saw_rising = s_saw_rising_edge;
        s_waiting_falling = false;
        s_saw_rising_edge = false;
        s_cycle_pending = false;
        __HAL_TIM_SET_CAPTUREPOLARITY(s_htim1, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_RISING);
        __enable_irq();
        push_cycle_outcome(
            saw_rising ? BSP_HCSR04_OUTCOME_OPEN_SPACE : BSP_HCSR04_OUTCOME_HW_FAULT,
            BSP_HCSR04_MAX_MM,
            now_ms);
    }

    if ((uint32_t)(now_ms - s_last_trig_ms) >= BSP_HCSR04_TRIG_PERIOD_MS) {
        if (HAL_GPIO_ReadPin(IIR_HC_ECHO_GPIO_Port, IIR_HC_ECHO_Pin) == GPIO_PIN_SET) {
            /* ECHO still HIGH after full 65 ms period indicates stuck-high fault; skip retrigger.
             * 经过完整 65 ms 周期后 ECHO 仍为高电平说明信号卡高故障，计入故障并跳过本次触发。 */
            __disable_irq();
            s_last_trig_ms = now_ms;
            s_waiting_falling = false;
            s_saw_rising_edge = false;
            s_cycle_pending = false;
            __HAL_TIM_SET_CAPTUREPOLARITY(s_htim1, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_RISING);
            __enable_irq();
            push_cycle_outcome(BSP_HCSR04_OUTCOME_HW_FAULT, BSP_HCSR04_INVALID_MM, now_ms);
            return;
        }

        __disable_irq();
        s_last_trig_ms = now_ms;
        s_waiting_falling = false;
        s_saw_rising_edge = false;
        s_cycle_pending = true;
        __HAL_TIM_SET_CAPTUREPOLARITY(s_htim1, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_RISING);
        __enable_irq();

        trig_pulse_20us();
    }
}

void BSP_HcSr04_OnCaptureIrq(TIM_HandleTypeDef *htim)
{
    if (s_htim1 == NULL || htim != s_htim1 || htim->Channel != HAL_TIM_ACTIVE_CHANNEL_1) {
        return;
    }

    const uint16_t captured = (uint16_t)(HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1) & 0xFFFFu);
    if (!s_waiting_falling) {
        s_rising_ccr = captured;
        s_waiting_falling = true;
        s_saw_rising_edge = true;
        __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_FALLING);
        return;
    }

    const bool pending = s_cycle_pending;
    /* Unsigned 16-bit subtraction accurately handles single counter wrap-around (65536 us).
     * 无符号 16 位减法可精确处理 65536 us 定时器单次溢出回绕。 */
    const uint16_t pulse_us = (uint16_t)(captured - s_rising_ccr);
    s_waiting_falling = false;
    s_saw_rising_edge = false;
    s_cycle_pending = false;
    __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_RISING);

    if (!pending) {
        return;
    }

    const uint32_t now_ms = HAL_GetTick();
    if (pulse_us > HCSR04_MAX_OPEN_PULSE_US) {
        push_cycle_outcome(BSP_HCSR04_OUTCOME_HW_FAULT, BSP_HCSR04_INVALID_MM, now_ms);
        return;
    }
    if (pulse_us > HCSR04_MAX_PULSE_US) {
        push_cycle_outcome(BSP_HCSR04_OUTCOME_OPEN_SPACE, BSP_HCSR04_MAX_MM, now_ms);
        return;
    }

    const uint16_t sample_mm = BSP_HcSr04_PulseUsToMm(pulse_us);
    if (sample_mm == BSP_HCSR04_INVALID_MM) {
        /* Ignore ultra-short sub-20 mm glitch without latching fault unless sustained.
         * 小于 20 mm 下限的窄毛刺按硬件抖动计数处理，依赖连续去抖防止误触发。 */
        push_cycle_outcome(BSP_HCSR04_OUTCOME_HW_FAULT, BSP_HCSR04_INVALID_MM, now_ms);
        return;
    }
    push_cycle_outcome(BSP_HCSR04_OUTCOME_VALID, sample_mm, now_ms);
}

uint16_t BSP_HcSr04_GetDistanceMm(void)
{
    const uint32_t now_ms = HAL_GetTick();
    if (s_fault_state.fault_active || s_latest_filtered_mm == BSP_HCSR04_INVALID_MM) {
        return BSP_HCSR04_INVALID_MM;
    }
    if ((uint32_t)(now_ms - s_last_valid_ms) > HCSR04_STALE_MS) {
        return BSP_HCSR04_INVALID_MM;
    }
    return s_latest_filtered_mm;
}
#endif /* USE_HAL_DRIVER */
