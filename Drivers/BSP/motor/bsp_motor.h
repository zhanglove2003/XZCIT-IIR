/**
 * @file bsp_motor.h
 * @brief STM32 HAL motor PWM and direction BSP driver for C50C-V4.3 (TIM8 CH1..CH4).
 *        适配 C50C-V4.3 的 STM32 HAL 电机 PWM 与方向板级驱动（TIM8 CH1..CH4）。
 *
 * Registers the single hardware PWM output callback with App/control/motor_control
 * so Motor_ApplyOutput remains the sole PWM write gate (Invariant 2).
 * 向 App/control/motor_control 注册唯一底层硬件输出回调，确保 Motor_ApplyOutput 为全固件唯一 PWM 出口（红线第 2 条）。
 */

#ifndef IIR_BSP_MOTOR_H
#define IIR_BSP_MOTOR_H

#include "stm32f4xx_hal.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize TIM8 CH1..CH4 PWM outputs and register the single PWM hardware sink.
 *        初始化 TIM8 CH1..CH4 PWM 输出，并向控制层注册唯一的硬件 PWM 写入回调。
 *
 * @param[in] htim_pwm Initialized HAL TIM8 handle (Period = 16799 at 10 kHz).
 *                     已初始化的 HAL TIM8 句柄（10 kHz，Period = 16799）。
 * @param[in] max_pwm  Maximum allowed absolute PWM compare value passed to Motor_RegisterOutputDriver.
 *                     允许下发至定时器的最大 PWM 绝对值上限。
 * @return true on success; false if htim_pwm is NULL or TIM_PWM_Start fails.
 *         初始化成功返回 true；句柄为空或启动 PWM 失败则返回 false。
 */
bool BSP_Motor_Init(TIM_HandleTypeDef *htim_pwm, int16_t max_pwm);



/**
 * @brief Read actual TIM8 compare registers remapped to wheel order A/B/C/D.
 *        按 A/B/C/D 轮位重映射读取 TIM8 实际比较寄存器值（用于 50 字节遥测帧）。
 *
 * @param[out] out_ccr Array of 4 uint16_t receiving A=CCR4, B=CCR3, C=CCR2, D=CCR1.
 *                     接收 A=CCR4、B=CCR3、C=CCR2、D=CCR1 数值的 4 元素数组。
 */
void BSP_Motor_ReadCcr(uint16_t out_ccr[4]);

#ifdef __cplusplus
}
#endif

#endif /* IIR_BSP_MOTOR_H */
