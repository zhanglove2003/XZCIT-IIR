/**
 * @file stm32f4xx_hal.h
 * @brief Minimal HAL register/API mock for host-side BSP motor unit tests.
 *        宿主机 BSP 电机单元测试使用的最小 HAL 寄存器/API 模拟层。
 */

#ifndef IIR_TEST_STM32F4XX_HAL_H
#define IIR_TEST_STM32F4XX_HAL_H

#include <stdint.h>

typedef struct {
    volatile uint32_t CCR1;
    volatile uint32_t CCR2;
    volatile uint32_t CCR3;
    volatile uint32_t CCR4;
    volatile uint32_t ARR;
} TIM_TypeDef;

typedef struct {
    TIM_TypeDef *Instance;
} TIM_HandleTypeDef;

typedef struct {
    uint32_t unused;
} GPIO_TypeDef;

typedef enum {
    HAL_OK = 0,
    HAL_ERROR = 1
} HAL_StatusTypeDef;

typedef enum {
    GPIO_PIN_RESET = 0,
    GPIO_PIN_SET = 1
} GPIO_PinState;

#define TIM_CHANNEL_1 0x00000000u
#define TIM_CHANNEL_2 0x00000004u
#define TIM_CHANNEL_3 0x00000008u
#define TIM_CHANNEL_4 0x0000000Cu

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);

static inline void IIR_TestTimSetCompare(TIM_HandleTypeDef *htim,
                                         uint32_t channel,
                                         uint32_t compare)
{
    if (channel == TIM_CHANNEL_1) {
        htim->Instance->CCR1 = compare;
    } else if (channel == TIM_CHANNEL_2) {
        htim->Instance->CCR2 = compare;
    } else if (channel == TIM_CHANNEL_3) {
        htim->Instance->CCR3 = compare;
    } else {
        htim->Instance->CCR4 = compare;
    }
}

#define __HAL_TIM_SET_COMPARE(htim, channel, compare) \
    IIR_TestTimSetCompare((htim), (channel), (compare))

#define __HAL_TIM_GET_AUTORELOAD(htim) ((htim)->Instance->ARR)

#endif /* IIR_TEST_STM32F4XX_HAL_H */
