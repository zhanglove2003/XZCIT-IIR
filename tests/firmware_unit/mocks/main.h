/**
 * @file main.h
 * @brief Minimal board pin map mock for host-side BSP motor unit tests.
 *        宿主机 BSP 电机单元测试使用的最小板级引脚映射模拟头文件。
 */

#ifndef IIR_TEST_MAIN_H
#define IIR_TEST_MAIN_H

#include "stm32f4xx_hal.h"

extern GPIO_TypeDef iir_test_gpio_a;
extern GPIO_TypeDef iir_test_gpio_b;
extern GPIO_TypeDef iir_test_gpio_c;
extern GPIO_TypeDef iir_test_gpio_d;
extern GPIO_TypeDef iir_test_gpio_e;

#define IIR_AIN1_GPIO_Port (&iir_test_gpio_b)
#define IIR_AIN1_Pin       13u
#define IIR_AIN2_GPIO_Port (&iir_test_gpio_b)
#define IIR_AIN2_Pin       12u

#define IIR_BIN1_GPIO_Port (&iir_test_gpio_c)
#define IIR_BIN1_Pin       0u
#define IIR_BIN2_GPIO_Port (&iir_test_gpio_e)
#define IIR_BIN2_Pin       15u

#define IIR_CIN1_GPIO_Port (&iir_test_gpio_d)
#define IIR_CIN1_Pin       10u
#define IIR_CIN2_GPIO_Port (&iir_test_gpio_d)
#define IIR_CIN2_Pin       12u

#define IIR_DIN1_GPIO_Port (&iir_test_gpio_c)
#define IIR_DIN1_Pin       12u
#define IIR_DIN2_GPIO_Port (&iir_test_gpio_a)
#define IIR_DIN2_Pin       8u

#define IIR_EN_GPIO_Port   (&iir_test_gpio_e)
#define IIR_EN_Pin         4u

#endif /* IIR_TEST_MAIN_H */
