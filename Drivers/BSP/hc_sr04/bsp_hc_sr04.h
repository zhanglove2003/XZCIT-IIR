/**
 * @file bsp_hc_sr04.h
 * @brief Wide-voltage HC-SR04 ultrasonic BSP driver using TIM1_CH1 (PE9 ECHO)
 *        hardware input capture and PE11 TRIG output.
 *        基于 PE9（TIM1_CH1 硬件输入捕获）与 PE11（TRIG）的宽压版 HC-SR04 超声波驱动。
 */

#ifndef IIR_BSP_HC_SR04_H
#define IIR_BSP_HC_SR04_H

#ifdef USE_HAL_DRIVER
#include "stm32f4xx_hal.h"
#endif

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Sentinel distance returned when echo times out or falls outside 20..4500 mm.
 *  当回波超时或超出 20..4500 mm 有效量程时返回的哨兵无效值（0xFFFF）。 */
#define BSP_HCSR04_INVALID_MM 0xFFFFu

/** Minimum valid ultrasonic range in millimeters (2 cm).
 *  超声波传感器最小有效测距下限，单位为毫米（20 mm）。 */
#define BSP_HCSR04_MIN_MM 20u

/** Maximum valid ultrasonic range in millimeters (4.50 m).
 *  超声波传感器最大有效测距上限，单位为毫米（4500 mm）。 */
#define BSP_HCSR04_MAX_MM 4500u

/** Hardware echo timeout window in milliseconds (covers 38 ms open-space pulse).
 *  覆盖 38 ms 空旷无回波脉宽的硬件捕获超时窗口（42 ms）。 */
#define BSP_HCSR04_TIMEOUT_MS 42u

/** Trigger pulse width in microseconds (>= 15-20 us for 5 V HC-SR04 reliability).
 *  触发脉冲宽度（20 us，满足 5 V HC-SR04 模块可靠触发要求）。 */
#define BSP_HCSR04_TRIG_WIDTH_US 20u

/** Trigger repetition period in milliseconds (>= 60 ms preventing multi-echo crosstalk).
 *  防止多次回波串扰的周期性触发间隔（65 ms，大于 60 ms 下限）。 */
#define BSP_HCSR04_TRIG_PERIOD_MS 65u

/** Window size used by the 5-point median range filter.
 *  5 点中值滤波窗口样本长度。 */
#define BSP_HCSR04_MEDIAN_LEN 5u

/** Consecutive hardware fault cycles required before declaring ultrasonic fault.
 *  判定超声波硬件故障前需连续满足的异常周期次数去抖阈值。 */
#define BSP_HCSR04_FAULT_DEBOUNCE 6u

/** Consecutive valid/open-space cycles required to clear an active ultrasonic fault.
 *  从超声波故障态自动恢复所需连续有效或空旷周期次数阈值。 */
#define BSP_HCSR04_RECOVER_DEBOUNCE 3u

/** Classified single-cycle outcome separating open-space no-echo from hardware faults.
 *  区分“前方空旷无回波”与“真实硬件故障”的单周期测量结果枚举。 */
typedef enum {
    BSP_HCSR04_OUTCOME_VALID = 0,      /**< Measured echo inside [20, 4500] mm. 有效回波测距。 */
    BSP_HCSR04_OUTCOME_OPEN_SPACE = 1, /**< Rising edge seen with >4.5 m / open-space timeout; treat as clear max range. 空旷无障碍（按最大量程处理，不判故障）。 */
    BSP_HCSR04_OUTCOME_HW_FAULT = 2    /**< Missing rising edge or ECHO stuck HIGH. 漏触发或 ECHO 卡高疑似硬件故障。 */
} BSP_HcSr04_CycleOutcome;

/** Pure-C debounce state machine tracking ultrasonic fault entry and recovery.
 *  跟踪超声波故障置位与恢复连续计数的纯 C 去抖状态机。 */
typedef struct {
    bool fault_active;
    uint8_t fault_streak;
    uint8_t recover_streak;
} BSP_HcSr04_FaultState;

/**
 * @brief Convert a 1 MHz timer echo pulse width in microseconds to millimeters.
 *        将 1 MHz 定时器测得的回波脉宽（微秒）换算为有效量程内的毫米距离。
 *
 * @param[in] pulse_us Echo HIGH pulse duration in microseconds.
 *                     回波高电平持续时间，单位为微秒（us）。
 * @return Distance clamped to [20, 4500] mm, or BSP_HCSR04_INVALID_MM if invalid/timeout.
 *         有效测量返回 20..4500 mm，超出量程或超时则返回 0xFFFF。
 */
uint16_t BSP_HcSr04_PulseUsToMm(uint32_t pulse_us);

/**
 * @brief Compute a median-filtered range over up to 5 recent ultrasonic samples.
 *        对最近 5 次超声波测距窗口执行有效值筛选与中值滤波。
 *
 * @param[in] window Array of 5 recent sample values in millimeters.
 *                   包含 5 个近期毫米级测距样本的滑动窗口数组。
 * @return Filtered distance in millimeters, or BSP_HCSR04_INVALID_MM if fewer than 3 valid samples exist.
 *         若有效样本不少于 3 个则返回中位值；否则返回无效哨兵 0xFFFF。
 */
uint16_t BSP_HcSr04_MedianFilter5(const uint16_t window[BSP_HCSR04_MEDIAN_LEN]);

/**
 * @brief Reset the ultrasonic fault-debounce state machine to healthy initial state.
 *        将超声波故障去抖状态机重置为初始健康状态。
 */
void BSP_HcSr04_FaultStateInit(BSP_HcSr04_FaultState *state);

/**
 * @brief Advance fault-debounce logic for one measurement cycle and normalize output.
 *        推进单周期超声波故障去抖状态机，并输出归一化距离值（空旷返回 4500 mm，故障返回 0xFFFF）。
 *
 * @param[in,out] state     Debounce state instance. 去抖状态机实例。
 * @param[in]     outcome   Classified cycle outcome. 本周期测量分类结果。
 * @param[in]     sample_mm Valid sample distance when outcome == VALID. 有效测量距离。
 * @return Normalized sample in [20, 4500] mm when healthy, or BSP_HCSR04_INVALID_MM when fault_active or waiting debounce.
 *         健康/空旷态返回 20..4500 mm（仅故障确认后返回 0xFFFF）；单次偶发未触发返回 BSP_HCSR04_INVALID_MM 以保留前值/防抖。
 */
uint16_t BSP_HcSr04_StepFaultDebounce(BSP_HcSr04_FaultState *state,
                                      BSP_HcSr04_CycleOutcome outcome,
                                      uint16_t sample_mm);

#ifdef USE_HAL_DRIVER
/**
 * @brief Initialize HC-SR04 TIM1_CH1 input capture (PE9) and PE11 TRIG output.
 *        初始化 HC-SR04 超声波 PE9（TIM1_CH1 输入捕获）与 PE11 触发输出。
 */
bool BSP_HcSr04_Init(TIM_HandleTypeDef *htim_echo);

/**
 * @brief Check echo timeout and emit a non-blocking 20 us trigger pulse every 65 ms.
 *        检查回波超时，并按 65 ms 周期非阻塞发出 20 us 超声波触发脉冲。
 */
void BSP_HcSr04_PeriodicTick(uint32_t now_ms);

/**
 * @brief Process TIM1_CH1 rising/falling input-capture edge events from ISR.
 *        在 TIM1 输入捕获中断回调中处理上升沿与下降沿脉宽计算。
 */
void BSP_HcSr04_OnCaptureIrq(TIM_HandleTypeDef *htim);

/**
 * @brief Return the latest median-filtered ultrasonic distance in millimeters.
 *        读取经中值滤波后的当前前置超声波距离（毫米），无效或超时返回 0xFFFF。
 */
uint16_t BSP_HcSr04_GetDistanceMm(void);
#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* IIR_BSP_HC_SR04_H */
